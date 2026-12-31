"""FastAPI 엔드포인트, FSM, Node 1 로봇팔 시리얼, Node 2 AGV·Node 3 RFID MQTT, WebSocket 테스트."""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from backend.comms.mqtt_client import (
    TOPIC_AGV_CMD,
    TOPIC_AGV_ONLINE,
    TOPIC_AGV_STATUS,
    TOPIC_RFID_FEEDBACK,
    TOPIC_RFID_SCAN,
    MockMqttClient,
)
from backend.comms.serial_client import MockArmSerialClient
from backend.config import Settings
from backend.db.repository import InMemoryRepository
from backend.main import create_app
from backend.vision.detector import MockDetector


@pytest.fixture()
def test_context(tmp_path: Path):
    image_dir = tmp_path / "images"
    settings = Settings(
        use_memory_db=True,
        mock_mqtt=True,
        mock_serial=True,
        mock_move_delay_sec=0.01,
        serial_heartbeat_interval_sec=5.0,
        use_mock_camera=True,
        homography_path=tmp_path / "nonexistent_H.npy",
        image_storage_dir=image_dir,
        defect_threshold=3,
    )
    repo = InMemoryRepository(seed_default_admin=True)
    serial_client = MockArmSerialClient(heartbeat_interval_sec=5.0, move_delay_sec=0.01)
    mqtt_client = MockMqttClient()
    detector = MockDetector(seed=42)

    app = create_app(
        settings=settings,
        repo=repo,
        serial_client=serial_client,
        mqtt_client=mqtt_client,
        detector=detector,
    )
    with TestClient(app) as client:
        yield client, app, mqtt_client, serial_client, image_dir


def test_health_and_admin_crud(test_context) -> None:
    client, _app, _mqtt, _serial, _img_dir = test_context

    resp = client.get("/health")
    assert resp.status_code == 200
    assert resp.json() == {"status": "ok", "fsm_state": "LOCKED"}

    admins = client.get("/admins").json()
    assert len(admins) == 1
    assert admins[0]["rfid_uid"] == "TEST0001"

    created = client.post("/admins", json={"rfid_uid": "A1B2C3D4", "name": "Operator Kim"})
    assert created.status_code == 201
    admin_id = created.json()["id"]

    dup = client.post("/admins", json={"rfid_uid": "A1B2C3D4", "name": "Duplicate"})
    assert dup.status_code == 409

    patched = client.patch(f"/admins/{admin_id}", json={"name": "Senior Operator", "is_active": False})
    assert patched.status_code == 200
    assert patched.json()["name"] == "Senior Operator"
    assert patched.json()["is_active"] is False

    deleted = client.delete(f"/admins/{admin_id}")
    assert deleted.status_code == 204
    assert len(client.get("/admins").json()) == 1


@pytest.mark.asyncio
async def test_full_fsm_cycle_mqtt_rfid_sorting_agv_mqtt_and_false_positive(test_context) -> None:
    client, app, mqtt_client, serial_client, image_dir = test_context

    # LOCKED 상태에서는 검사 트리거가 거부되어야 함
    rejected = client.post("/inspection/trigger", json={"forced_class": "defect"})
    assert rejected.status_code == 409

    # 미등록 RFID(Node 3 MQTT)는 LOCKED 유지 및 factory/rfid/feedback DENIED 발행
    await mqtt_client.simulate_incoming(TOPIC_RFID_SCAN, {"uid": "UNKNOWN99"})
    assert client.get("/status").json()["fsm_state"] == "LOCKED"
    assert (TOPIC_RFID_FEEDBACK, "DENIED") in mqtt_client.published

    # 유효한 RFID TEST0001(순수 문자열 페이로드 포함) 수신 시 잠금 해제 및 시리얼 UNLOCK 전송
    await mqtt_client.simulate_incoming(TOPIC_RFID_SCAN, "TEST0001")
    unlocked = client.get("/status").json()
    assert unlocked["fsm_state"] == "IDLE"
    assert unlocked["current_admin"]["rfid_uid"] == "TEST0001"
    assert (TOPIC_RFID_FEEDBACK, "AUTH_OK") in mqtt_client.published
    assert "UNLOCK" in serial_client.sent_commands

    # MQTT로 Node 2 AGV 온라인 LWT 갱신
    await mqtt_client.simulate_incoming(TOPIC_AGV_ONLINE, "ONLINE")
    assert client.get("/status").json()["agv_online"] == "ONLINE"

    # 불량 3회 트리거 -> 임계치(3) 도달 -> WAITING_AGV 전환 및 MQTT DUMP 발행
    last_log_id = 0
    for idx in range(3):
        resp = client.post(
            "/inspection/trigger",
            json={"forced_class": "defect", "pixel_u": 300.0 + idx * 10, "pixel_v": 240.0},
        )
        assert resp.status_code == 200
        body = resp.json()
        assert body["executed_steps"] == 9
        last_log_id = body["log"]["id"]

        filename = Path(body["log"]["image_path"]).name
        assert (image_dir / filename).exists()
        img_resp = client.get(body["log"]["image_url"])
        assert img_resp.status_code == 200

    status = client.get("/status").json()
    assert status["fsm_state"] == "WAITING_AGV"
    assert status["defect_count"] == 3
    assert (TOPIC_AGV_CMD, {"mission_id": 1, "action": "DUMP"}) in mqtt_client.published

    # 로그 항목에 오탐 플래그 표시
    fp_resp = client.patch(f"/logs/{last_log_id}/false-positive", json={"is_false_positive": True})
    assert fp_resp.status_code == 200
    assert fp_resp.json()["is_false_positive"] is True

    # MQTT로 AGV 복귀 수신 -> defect_count 초기화 및 IDLE 복귀
    await mqtt_client.simulate_incoming(TOPIC_AGV_STATUS, {"mission_id": 1, "state": "RETURNED"})
    status = client.get("/status").json()
    assert status["fsm_state"] == "IDLE"
    assert status["defect_count"] == 0


def test_websocket_register_mode_over_mqtt_and_safety_estop_reset(test_context) -> None:
    client, _app, mqtt_client, serial_client, _img_dir = test_context

    with client.websocket_connect("/ws/telemetry") as ws:
        initial = ws.receive_json()
        assert initial["type"] == "telemetry"
        assert initial["fsm_state"] == "LOCKED"

        # RFID 등록 모드 활성화 -> MQTT로 REG_WAIT 발행
        reg_resp = client.post("/rfid/register-mode", json={"enabled": True})
        assert reg_resp.status_code == 200
        assert reg_resp.json()["register_mode"] is True
        assert (TOPIC_RFID_FEEDBACK, "REG_WAIT") in mqtt_client.published

        # register_mode=True 텔레메트리 브로드캐스트 수신
        msg = ws.receive_json()
        assert msg["register_mode"] is True

        # REGISTER_MODE 중 POST /debug/mock-rfid 스캔 시 WebSocket으로 UID 전달
        scan_resp = client.post("/debug/mock-rfid", json={"uid": "NEWCARD99"})
        assert scan_resp.status_code == 200
        assert (TOPIC_RFID_FEEDBACK, "REG_OK") in mqtt_client.published

        reg_evt = ws.receive_json()
        assert reg_evt["type"] == "rfid_register_uid"
        assert reg_evt["uid"] == "NEWCARD99"

        post_reg = ws.receive_json()
        assert post_reg["fsm_state"] == "LOCKED"
        assert post_reg["register_mode"] is False

        # REST로 E-STOP 및 RESET 트리거
        estop_resp = client.post("/safety/estop", json={"reason": "UNIT_TEST_ESTOP"})
        assert estop_resp.status_code == 200
        assert estop_resp.json()["fsm_state"] == "ESTOP"
        assert "ESTOP" in serial_client.sent_commands

        reset_resp = client.post("/safety/reset")
        assert reset_resp.status_code == 200
        assert reset_resp.json()["fsm_state"] == "LOCKED"
        assert "RESET" in serial_client.sent_commands


def test_debug_mock_rfid_forbidden_when_all_mocks_disabled(tmp_path: Path) -> None:
    settings = Settings(
        use_memory_db=True,
        mock_mqtt=False,
        mock_serial=False,
        use_mock_camera=True,
        homography_path=tmp_path / "nonexistent_H.npy",
        image_storage_dir=tmp_path / "images",
    )
    app = create_app(
        settings=settings,
        repo=InMemoryRepository(),
        serial_client=MockArmSerialClient(heartbeat_interval_sec=5.0),
        mqtt_client=MockMqttClient(),
        detector=MockDetector(seed=1),
    )
    with TestClient(app) as client:
        resp = client.post("/debug/mock-rfid", json={"uid": "TEST0001"})
        assert resp.status_code == 403


def test_video_feed_dummy_stream(test_context) -> None:
    client, _app, _mqtt, _serial, _img_dir = test_context

    resp = client.get("/video_feed", params={"frames": 1})
    assert resp.status_code == 200
    assert "multipart/x-mixed-replace" in resp.headers["content-type"]
    assert b"--frame" in resp.content
    assert b"image/jpeg" in resp.content
