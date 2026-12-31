"""PyQt6 대시보드 및 테스트용 FastAPI REST·WebSocket·MJPEG 엔드포인트."""

from __future__ import annotations

from pathlib import Path
from typing import Literal

from fastapi import APIRouter, HTTPException, Query, Request, WebSocket, WebSocketDisconnect, status
from fastapi.responses import StreamingResponse

from backend.comms.mqtt_client import TOPIC_RFID_SCAN, MockMqttClient
from backend.core.fsm import FactoryFSM, InvalidStateError
from backend.core.telemetry import TelemetryHub
from backend.core.video import VideoStreamManager
from backend.db.repository import AdminRecord, BaseRepository, DuplicateRfidError, InspectionLogRecord
from backend.models.schemas import (
    AdminCreate,
    AdminResponse,
    AdminUpdate,
    EstopRequest,
    FalsePositiveUpdate,
    InspectionLogResponse,
    InspectionTriggerRequest,
    InspectionTriggerResponse,
    MockRfidRequest,
    RegisterModeRequest,
    TelemetrySnapshot,
)
from backend.kinematics.ik_solver import UnreachableTargetError

router = APIRouter()


def _repo(request: Request) -> BaseRepository:
    return request.app.state.repo


def _fsm(request: Request) -> FactoryFSM:
    return request.app.state.fsm


def _video(request: Request) -> VideoStreamManager:
    return request.app.state.video


def _to_admin_response(record: AdminRecord) -> AdminResponse:
    return AdminResponse(
        id=record.id,
        rfid_uid=record.rfid_uid,
        name=record.name,
        is_active=record.is_active,
        created_at=record.created_at,
    )


def _to_log_response(record: InspectionLogRecord) -> InspectionLogResponse:
    filename = Path(record.image_path).name
    return InspectionLogResponse(
        id=record.id,
        timestamp=record.timestamp,
        pred_class=record.pred_class,
        confidence=record.confidence,
        image_path=record.image_path,
        image_url=f"/images/{filename}",
        is_false_positive=record.is_false_positive,
    )


# ------------------------------------------------------------------
# 헬스체크 및 텔레메트리 상태 조회
# ------------------------------------------------------------------
@router.get("/health")
async def health(request: Request) -> dict[str, object]:
    fsm = _fsm(request)
    return {"status": "ok", "fsm_state": fsm.state.value}


@router.get("/status", response_model=TelemetrySnapshot)
async def get_status(request: Request) -> TelemetrySnapshot:
    return TelemetrySnapshot(**_fsm(request).get_snapshot())


# ------------------------------------------------------------------
# 관리자 CRUD 및 RFID 등록 모드
# ------------------------------------------------------------------
@router.get("/admins", response_model=list[AdminResponse])
async def list_admins(request: Request) -> list[AdminResponse]:
    return [_to_admin_response(a) for a in _repo(request).list_admins()]


@router.post("/admins", response_model=AdminResponse, status_code=status.HTTP_201_CREATED)
async def create_admin(payload: AdminCreate, request: Request) -> AdminResponse:
    try:
        record = _repo(request).create_admin(
            rfid_uid=payload.rfid_uid.strip(),
            name=payload.name.strip(),
            is_active=payload.is_active,
        )
    except DuplicateRfidError as exc:
        raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=str(exc)) from exc
    return _to_admin_response(record)


@router.patch("/admins/{admin_id}", response_model=AdminResponse)
async def update_admin(admin_id: int, payload: AdminUpdate, request: Request) -> AdminResponse:
    try:
        record = _repo(request).update_admin(
            admin_id,
            rfid_uid=payload.rfid_uid.strip() if payload.rfid_uid is not None else None,
            name=payload.name.strip() if payload.name is not None else None,
            is_active=payload.is_active,
        )
    except DuplicateRfidError as exc:
        raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=str(exc)) from exc
    if record is None:
        raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail="Admin not found.")
    return _to_admin_response(record)


@router.delete("/admins/{admin_id}", status_code=status.HTTP_204_NO_CONTENT)
async def delete_admin(admin_id: int, request: Request) -> None:
    deleted = _repo(request).delete_admin(admin_id)
    if not deleted:
        raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail="Admin not found.")


@router.post("/rfid/register-mode", response_model=TelemetrySnapshot)
async def set_rfid_register_mode(
    request: Request,
    payload: RegisterModeRequest | None = None,
) -> TelemetrySnapshot:
    enabled = True if payload is None else payload.enabled
    snapshot = await _fsm(request).set_register_mode(enabled)
    return TelemetrySnapshot(**snapshot)


@router.post("/debug/mock-rfid", response_model=TelemetrySnapshot)
async def debug_mock_rfid(
    payload: MockRfidRequest,
    request: Request,
) -> TelemetrySnapshot:
    """Node 3 ESP32 MQTT 'factory/rfid/scan' 입력을 시뮬레이션(MOCK_MQTT 또는 MOCK_SERIAL=true 전용)."""
    settings = request.app.state.settings
    mqtt_client = request.app.state.mqtt_client
    if not (settings.mock_mqtt or settings.mock_serial):
        raise HTTPException(
            status_code=status.HTTP_403_FORBIDDEN,
            detail="POST /debug/mock-rfid is only available when MOCK_MQTT=true or MOCK_SERIAL=true.",
        )

    if isinstance(mqtt_client, MockMqttClient):
        await mqtt_client.simulate_incoming(TOPIC_RFID_SCAN, {"uid": payload.uid})
    else:
        await _fsm(request).handle_rfid_scan(payload.uid)
    return TelemetrySnapshot(**_fsm(request).get_snapshot())


# ------------------------------------------------------------------
# 분류 로그, 오탐 신고 플래그, 비전 검사 트리거
# ------------------------------------------------------------------
@router.get("/logs", response_model=list[InspectionLogResponse])
async def list_logs(
    request: Request,
    limit: int = Query(default=100, ge=1, le=500),
    offset: int = Query(default=0, ge=0),
    pred_class: Literal["good", "defect"] | None = Query(default=None),
) -> list[InspectionLogResponse]:
    records = _repo(request).list_logs(limit=limit, offset=offset, pred_class=pred_class)
    return [_to_log_response(r) for r in records]


@router.patch("/logs/{log_id}/false-positive", response_model=InspectionLogResponse)
async def mark_false_positive(
    log_id: int,
    request: Request,
    payload: FalsePositiveUpdate | None = None,
) -> InspectionLogResponse:
    flag = True if payload is None else payload.is_false_positive
    record = _repo(request).set_log_false_positive(log_id, flag)
    if record is None:
        raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail="Inspection log not found.")
    return _to_log_response(record)


@router.post("/inspection/trigger", response_model=InspectionTriggerResponse)
async def trigger_inspection(
    request: Request,
    payload: InspectionTriggerRequest | None = None,
) -> InspectionTriggerResponse:
    forced_class = payload.forced_class if payload else None
    forced_uv = (
        (payload.pixel_u, payload.pixel_v)
        if payload and payload.pixel_u is not None and payload.pixel_v is not None
        else None
    )
    try:
        result = await _fsm(request).trigger_inspection(
            forced_class=forced_class,
            forced_uv=forced_uv,
        )
    except InvalidStateError as exc:
        raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=str(exc)) from exc
    except UnreachableTargetError as exc:
        raise HTTPException(status_code=status.HTTP_422_UNPROCESSABLE_ENTITY, detail=str(exc)) from exc

    return InspectionTriggerResponse(
        log=_to_log_response(result["log"]),
        pixel_uv=result["pixel_uv"],
        robot_xy_mm=result["robot_xy_mm"],
        executed_steps=result["executed_steps"],
        fsm_state=result["fsm_state"],
        defect_count=result["defect_count"],
        defect_threshold=result["defect_threshold"],
    )


# ------------------------------------------------------------------
# 안전 제어 (선택 하드웨어 확장 훅)
# ------------------------------------------------------------------
@router.post("/safety/estop", response_model=TelemetrySnapshot)
async def safety_estop(
    request: Request,
    payload: EstopRequest | None = None,
) -> TelemetrySnapshot:
    reason = payload.reason if payload else "DASHBOARD_ESTOP"
    snapshot = await _fsm(request).trigger_estop(reason=reason)
    return TelemetrySnapshot(**snapshot)


@router.post("/safety/reset", response_model=TelemetrySnapshot)
async def safety_reset(request: Request) -> TelemetrySnapshot:
    snapshot = await _fsm(request).reset_estop()
    return TelemetrySnapshot(**snapshot)


# ------------------------------------------------------------------
# 실시간 WebSocket 텔레메트리 및 MJPEG 영상 스트림
# ------------------------------------------------------------------
@router.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket) -> None:
    hub: TelemetryHub = websocket.app.state.telemetry_hub
    fsm: FactoryFSM = websocket.app.state.fsm
    await hub.connect(websocket)
    try:
        await websocket.send_json(fsm.get_snapshot())
        while True:
            # 연결 유지 및 선택적 클라이언트 ping 응답
            msg = await websocket.receive_text()
            if msg.strip().lower() == "ping":
                await websocket.send_json(fsm.get_snapshot())
    except WebSocketDisconnect:
        hub.disconnect(websocket)


@router.get("/video_feed")
async def video_feed(
    request: Request,
    frames: int | None = Query(default=None, ge=1, le=300),
) -> StreamingResponse:
    video = _video(request)
    fsm = _fsm(request)
    return StreamingResponse(
        video.mjpeg_generator(status_provider=fsm.status_banner_text, fps=10.0, max_frames=frames),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )
