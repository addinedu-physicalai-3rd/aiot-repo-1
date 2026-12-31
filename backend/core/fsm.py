"""공장 유한 상태 머신(FSM) 오케스트레이터.

상태 정의:
    LOCKED      -> RFID 관리자 인증 대기
    IDLE        -> 인증 완료, 비전 검사 및 분류 작업 대기
    SORTING     -> Arduino Uno에서 IK 픽앤플레이스 시퀀스 실행 중
    WAITING_AGV -> 불량 트레이 가득 참, AGV DUMP 및 RETURNED 보고 대기
    ESTOP       -> 비상정지 래치 상태(관리자 명시적 RESET 전까지 유지)
"""

from __future__ import annotations

import asyncio
import logging
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
from typing import Any

import cv2

from backend.comms.mqtt_client import BaseMqttClient
from backend.comms.serial_client import BaseArmSerialClient
from backend.core.telemetry import TelemetryHub
from backend.core.video import VideoStreamManager
from backend.db.repository import BaseRepository, InspectionLogRecord
from backend.kinematics.ik_solver import ParallelogramIKSolver, UnreachableTargetError
from backend.vision.detector import BaseDetector, PredClass
from backend.vision.homography import HomographyMapper

logger = logging.getLogger(__name__)


class FactoryState(str, Enum):
    LOCKED = "LOCKED"
    IDLE = "IDLE"
    SORTING = "SORTING"
    WAITING_AGV = "WAITING_AGV"
    ESTOP = "ESTOP"


class InvalidStateError(RuntimeError):
    """현재 FSM 상태에서 허용되지 않는 작업 요청 시 발생하는 예외."""


class FactoryFSM:
    """RFID, 비전/IK, Arduino Uno, AGV, DB, WebSocket을 통합 제어하는 중앙 오케스트레이터."""

    def __init__(
        self,
        *,
        repo: BaseRepository,
        serial_client: BaseArmSerialClient,
        mqtt_client: BaseMqttClient,
        detector: BaseDetector,
        homography: HomographyMapper,
        ik_solver: ParallelogramIKSolver,
        video_manager: VideoStreamManager,
        telemetry_hub: TelemetryHub,
        image_storage_dir: Path,
        defect_threshold: int = 3,
    ) -> None:
        self._repo = repo
        self._serial = serial_client
        self._mqtt = mqtt_client
        self._detector = detector
        self._homography = homography
        self._ik = ik_solver
        self._video = video_manager
        self._hub = telemetry_hub
        self._image_dir = Path(image_storage_dir)
        self._image_dir.mkdir(parents=True, exist_ok=True)
        self._defect_threshold = max(1, defect_threshold)

        self._lock = asyncio.Lock()

        # 런타임 상태
        self.state: FactoryState = FactoryState.LOCKED
        self.defect_count: int = 0
        self.agv_state: str = "DOCKED"
        self.agv_online: str = "OFFLINE"
        self.mission_id: int = 0
        self.register_mode: bool = False
        self.current_admin: dict[str, Any] | None = None
        self.arm_state: str = "LOCKED"
        self.arm_temp: float = 25.0
        self.last_estop_reason: str | None = None

        # Node 1 시리얼(로봇팔)과 MQTT(Node 2 AGV + Node 3 RFID) 콜백 연결
        self._serial.set_callbacks(
            on_stat=self.handle_serial_stat,
            on_estop=self.handle_serial_estop,
            on_reset_ok=self.handle_serial_reset_ok,
        )
        self._mqtt.set_handlers(
            on_agv_status=self.handle_agv_status,
            on_agv_online=self.handle_agv_online,
            on_rfid_scan=self.handle_rfid_scan,
        )

    def get_snapshot(self) -> dict[str, Any]:
        return {
            "type": "telemetry",
            "fsm_state": self.state.value,
            "defect_count": self.defect_count,
            "defect_threshold": self._defect_threshold,
            "agv_state": self.agv_state,
            "agv_online": self.agv_online,
            "mission_id": self.mission_id,
            "register_mode": self.register_mode,
            "current_admin": self.current_admin,
            "arm_state": self.arm_state,
            "arm_temp": self.arm_temp,
            "last_estop_reason": self.last_estop_reason,
            "timestamp": datetime.now(timezone.utc).isoformat(),
        }

    def status_banner_text(self) -> str:
        return (
            f"FSM: {self.state.value} | DEFECT: {self.defect_count}/{self._defect_threshold} "
            f"| AGV: {self.agv_state} ({self.agv_online})"
        )

    async def _broadcast_snapshot(self) -> None:
        await self._hub.broadcast(self.get_snapshot())

    # ------------------------------------------------------------------
    # RFID 인증 및 신규 등록 모드 (Node 3 ESP32 MQTT 경유)
    # ------------------------------------------------------------------
    async def set_register_mode(self, enabled: bool) -> dict[str, Any]:
        self.register_mode = enabled
        if enabled:
            await self._mqtt.publish_rfid_feedback("REG_WAIT")
        await self._broadcast_snapshot()
        return self.get_snapshot()

    async def handle_rfid_scan(self, uid: str) -> None:
        cleaned_uid = uid.strip()
        if not cleaned_uid:
            return

        # 등록 모드에서는 인증 대신 신규 UID를 PyQt6 대시보드로 전달
        if self.register_mode:
            self.register_mode = False
            await self._mqtt.publish_rfid_feedback("REG_OK")
            await self._hub.broadcast(
                {
                    "type": "rfid_register_uid",
                    "uid": cleaned_uid,
                    "timestamp": datetime.now(timezone.utc).isoformat(),
                }
            )
            await self._broadcast_snapshot()
            logger.info("Captured RFID UID '%s' in REGISTER_MODE", cleaned_uid)
            return

        admin = await asyncio.to_thread(self._repo.get_admin_by_uid, cleaned_uid)
        if admin is None or not admin.is_active:
            await self._mqtt.publish_rfid_feedback("DENIED")
            await self._hub.broadcast(
                {
                    "type": "rfid_denied",
                    "uid": cleaned_uid,
                    "timestamp": datetime.now(timezone.utc).isoformat(),
                }
            )
            logger.warning("RFID authentication DENIED for UID '%s'", cleaned_uid)
            return

        self.current_admin = {
            "id": admin.id,
            "rfid_uid": admin.rfid_uid,
            "name": admin.name,
        }
        await self._mqtt.publish_rfid_feedback("AUTH_OK")

        if self.state == FactoryState.LOCKED:
            self.state = FactoryState.IDLE
            await self._serial.send_unlock()
            logger.info("RFID AUTH_OK (%s): LOCKED -> IDLE (UNLOCK sent)", admin.name)
        else:
            logger.info("RFID AUTH_OK (%s) while already in state %s", admin.name, self.state.value)

        await self._broadcast_snapshot()

    # ------------------------------------------------------------------
    # 비전 분류 + IK 정렬 사이클
    # ------------------------------------------------------------------
    async def trigger_inspection(
        self,
        *,
        forced_class: PredClass | None = None,
        forced_uv: tuple[float, float] | None = None,
    ) -> dict[str, Any]:
        """검사 -> 호모그래피 -> IK -> 시리얼 MOVE -> 이미지/DB 저장 -> AGV 확인 전체 사이클 실행."""
        async with self._lock:
            if self.state != FactoryState.IDLE:
                raise InvalidStateError(
                    f"Cannot trigger inspection in state '{self.state.value}'. Must be IDLE."
                )

            self.state = FactoryState.SORTING
            await self._broadcast_snapshot()

            try:
                frame = self._video.get_frame(status_text=self.status_banner_text())
                detections = self._detector.detect(
                    frame,
                    forced_class=forced_class,
                    forced_uv=forced_uv,
                )
                if not detections:
                    raise RuntimeError("Detector returned no objects.")

                det = detections[0]
                robot_x, robot_y = self._homography.pixel_to_robot(det.pixel_u, det.pixel_v)

                plan = self._ik.plan_pick_and_place(
                    pick_xy=(robot_x, robot_y),
                    pred_class=det.pred_class,
                    clamp_interference=False,
                )

                executed_steps = 0
                for step in plan:
                    if self.state == FactoryState.ESTOP:
                        raise InvalidStateError("Sorting aborted due to ESTOP.")
                    b, s, e, g = step.joints.to_serial_ints()
                    ok = await self._serial.send_move(b, s, e, g)
                    if not ok:
                        if self.state == FactoryState.ESTOP:
                            raise InvalidStateError("Sorting aborted due to ESTOP.")
                        raise RuntimeError(f"Robot arm MOVE failed at step '{step.name}'.")
                    executed_steps += 1

                # 어노테이션 이미지 로컬 저장
                annotated = self._detector.annotate(frame, [det], robot_xy=(robot_x, robot_y))
                self._video.set_last_annotated_frame(annotated)

                filename = f"{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}_{det.pred_class}.jpg"
                file_path = self._image_dir / filename
                saved = cv2.imwrite(str(file_path), annotated)
                if not saved:
                    raise RuntimeError(f"Failed to save inspection image to {file_path}")

                rel_image_path = f"storage/images/{filename}"
                log_record: InspectionLogRecord = await asyncio.to_thread(
                    self._repo.create_log,
                    det.pred_class,
                    float(det.confidence),
                    rel_image_path,
                )

                # 불량 누적 카운트 갱신 및 임계치 도달 시 AGV 출동 명령 발행
                if det.pred_class == "defect":
                    self.defect_count += 1
                    if self.defect_count >= self._defect_threshold:
                        self.state = FactoryState.WAITING_AGV
                        self.mission_id += 1
                        self.agv_state = "TO_DUMP"
                        await self._mqtt.publish_agv_cmd(self.mission_id, "DUMP")
                        logger.info(
                            "Defect threshold reached (%d/%d): SORTING -> WAITING_AGV (mission_id=%d)",
                            self.defect_count,
                            self._defect_threshold,
                            self.mission_id,
                        )
                    else:
                        self.state = FactoryState.IDLE
                else:
                    self.state = FactoryState.IDLE

                await self._broadcast_snapshot()
                return {
                    "log": log_record,
                    "image_url": f"/images/{filename}",
                    "pixel_uv": (det.pixel_u, det.pixel_v),
                    "robot_xy_mm": (round(robot_x, 2), round(robot_y, 2)),
                    "executed_steps": executed_steps,
                    "fsm_state": self.state.value,
                    "defect_count": self.defect_count,
                    "defect_threshold": self._defect_threshold,
                }
            except UnreachableTargetError:
                if self.state == FactoryState.SORTING:
                    self.state = FactoryState.IDLE
                    await self._broadcast_snapshot()
                raise
            except Exception:
                if self.state == FactoryState.SORTING:
                    self.state = FactoryState.IDLE
                    await self._broadcast_snapshot()
                raise

    # ------------------------------------------------------------------
    # AGV 상태 및 LWT 온라인 콜백
    # ------------------------------------------------------------------
    async def handle_agv_status(self, mission_id: int, agv_state: str) -> None:
        self.agv_state = agv_state
        if agv_state == "RETURNED" and self.state == FactoryState.WAITING_AGV:
            self.defect_count = 0
            self.state = FactoryState.IDLE
            logger.info(
                "AGV RETURNED (mission_id=%d): defect_count reset to 0, WAITING_AGV -> IDLE",
                mission_id,
            )
        await self._broadcast_snapshot()

    async def handle_agv_online(self, status: str) -> None:
        self.agv_online = status
        await self._broadcast_snapshot()

    # ------------------------------------------------------------------
    # 안전 비상정지(E-STOP)·복구 및 Arduino 시리얼 콜백
    # ------------------------------------------------------------------
    async def trigger_estop(self, reason: str = "DASHBOARD_ESTOP") -> dict[str, Any]:
        self.state = FactoryState.ESTOP
        self.last_estop_reason = reason
        await self._serial.send_estop()
        if self.agv_state in {"TO_DUMP", "DUMPING", "RETURNING"}:
            await self._mqtt.publish_agv_cmd(self.mission_id, "STOP")

        await self._hub.broadcast(
            {
                "type": "estop",
                "reason": reason,
                "timestamp": datetime.now(timezone.utc).isoformat(),
            }
        )
        await self._broadcast_snapshot()
        return self.get_snapshot()

    async def reset_estop(self) -> dict[str, Any]:
        await self._serial.send_reset()
        self.last_estop_reason = None
        if self.current_admin is not None:
            self.state = FactoryState.IDLE
            await self._serial.send_unlock()
        else:
            self.state = FactoryState.LOCKED
        await self._broadcast_snapshot()
        return self.get_snapshot()

    async def handle_serial_stat(self, arm_state: str, temp: float) -> None:
        changed = (arm_state != self.arm_state) or (abs(temp - self.arm_temp) >= 0.5)
        self.arm_state = arm_state
        self.arm_temp = temp
        if changed:
            await self._broadcast_snapshot()

    async def handle_serial_estop(self, reason: str) -> None:
        logger.error("Hardware E-STOP received from Arduino Uno: %s", reason)
        self.state = FactoryState.ESTOP
        self.arm_state = "ESTOP"
        self.last_estop_reason = reason
        await self._hub.broadcast(
            {
                "type": "estop",
                "reason": reason,
                "timestamp": datetime.now(timezone.utc).isoformat(),
            }
        )
        await self._broadcast_snapshot()

    async def handle_serial_reset_ok(self) -> None:
        logger.info("Arduino Uno confirmed EVT,RESET_OK")
        await self._broadcast_snapshot()
