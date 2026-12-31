#!/usr/bin/env python3
"""AIoT 스마트 팩토리 Mock E2E 통합 테스트 스크립트 (v3: 우노 로봇팔 시리얼 + AGV·RFID MQTT).

사전 조건:
  1. Docker Compose 인프라 실행: `docker compose up -d` (Mosquitto :1883 + MySQL :3306)
  2. Ubuntu 호스트에서 FastAPI 서버 실행 (MOCK_SERIAL=true, MOCK_MQTT=false):
     `uvicorn backend.main:app --host 0.0.0.0 --port 8000`

검증 흐름:
  1. MQTT `factory/rfid/scan`으로 가짜 RFID 태그 발행 -> `factory/rfid/feedback` AUTH_OK 수신 및 FSM IDLE 전환(시리얼 UNLOCK)
  2. REST API로 가짜 비전 분류 3회(불량 3회) 트리거
  3. DB 검사 로그 + 로컬 이미지 파일 + HTTP /images 정적 서빙 확인
  4. FSM WAITING_AGV 전환 및 MQTT `factory/agv/cmd` DUMP 발행 확인 (Node 2 AGV)
  5. MQTT로 가짜 AGV RETURNED 발행 -> defect_count=0 및 IDLE 복귀 확인
  6. MJPEG /video_feed 더미 프레임 스트림 확인
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from typing import Any

import httpx
import paho.mqtt.client as mqtt

TOPIC_AGV_CMD = "factory/agv/cmd"
TOPIC_AGV_STATUS = "factory/agv/status"
TOPIC_AGV_ONLINE = "factory/agv/online"
TOPIC_RFID_SCAN = "factory/rfid/scan"
TOPIC_RFID_FEEDBACK = "factory/rfid/feedback"


class EdgeMqttCollector:
    """Node 2(AGV)와 Node 3(RFID) ESP32 노드를 시뮬레이션하는 스레드 안전 MQTT 헬퍼."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self._lock = threading.Lock()
        self._connected = threading.Event()
        self.messages: list[tuple[str, Any]] = []

        self._client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"e2e-mock-edge-{int(time.time())}",
        )
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message

    def _on_connect(
        self,
        client: mqtt.Client,
        _userdata: Any,
        _flags: Any,
        reason_code: Any,
        _properties: Any = None,
    ) -> None:
        if reason_code == 0:
            client.subscribe([(TOPIC_AGV_CMD, 1), (TOPIC_RFID_FEEDBACK, 1)])
            self._connected.set()

    def _on_message(self, _client: mqtt.Client, _userdata: Any, msg: mqtt.MQTTMessage) -> None:
        raw = msg.payload.decode("utf-8", errors="replace").strip()
        try:
            data: Any = json.loads(raw)
        except json.JSONDecodeError:
            data = raw
        with self._lock:
            self.messages.append((msg.topic, data))

    def start(self, timeout: float = 5.0) -> None:
        self._client.connect(self.host, self.port, keepalive=30)
        self._client.loop_start()
        if not self._connected.wait(timeout):
            raise RuntimeError(f"Failed to connect to MQTT broker at {self.host}:{self.port}")

    def stop(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def publish_payload(self, topic: str, payload: dict[str, Any] | str) -> None:
        body = payload if isinstance(payload, str) else json.dumps(payload)
        self._client.publish(topic, body, qos=1)

    def wait_for(
        self,
        topic: str,
        predicate: Any = None,
        timeout: float = 5.0,
    ) -> Any:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                for idx, (t, data) in enumerate(self.messages):
                    if t == topic and (predicate is None or predicate(data)):
                        self.messages.pop(idx)
                        return data
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for MQTT message on topic '{topic}'")


def wait_for_fsm_state(
    client: httpx.Client,
    expected_state: str,
    timeout: float = 5.0,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    last_status: dict[str, Any] = {}
    while time.monotonic() < deadline:
        resp = client.get("/status")
        resp.raise_for_status()
        last_status = resp.json()
        if last_status.get("fsm_state") == expected_state:
            return last_status
        time.sleep(0.1)
    raise AssertionError(
        f"Expected FSM state '{expected_state}', last observed: {last_status}"
    )


def run_e2e(base_url: str, mqtt_host: str, mqtt_port: int, rfid_uid: str) -> None:
    print("=== AIoT Smart Factory Mock E2E Test (v3: Uno Arm Serial + AGV & RFID MQTT) ===")
    print(f"Backend: {base_url} | MQTT: {mqtt_host}:{mqtt_port} | RFID UID: {rfid_uid}\n")

    mq = EdgeMqttCollector(mqtt_host, mqtt_port)
    mq.start()

    try:
        with httpx.Client(base_url=base_url, timeout=20.0) as http:
            # 0. 헬스체크
            health = http.get("/health")
            health.raise_for_status()
            print(f"[PASS 0/6] Backend health check OK: {health.json()}")

            # LWT 토픽으로 Node 2 AGV 온라인 알림
            mq.publish_payload(TOPIC_AGV_ONLINE, "ONLINE")

            # 1. Node 3 MQTT 가짜 RFID 태그 -> AUTH_OK -> UNLOCK -> IDLE
            mq.publish_payload(TOPIC_RFID_SCAN, {"uid": rfid_uid})
            fb = mq.wait_for(TOPIC_RFID_FEEDBACK, predicate=lambda d: d == "AUTH_OK", timeout=5.0)
            status = wait_for_fsm_state(http, "IDLE", timeout=5.0)
            assert status["current_admin"]["rfid_uid"] == rfid_uid
            print(
                f"[PASS 1/6] MQTT {TOPIC_RFID_SCAN} ({rfid_uid}) -> "
                f"{TOPIC_RFID_FEEDBACK}={fb}, FSM -> IDLE (admin={status['current_admin']['name']})"
            )

            # 2. 가짜 불량 비전 검사 3회 트리거
            threshold = int(status.get("defect_threshold", 3))
            created_log_ids: list[int] = []

            for i in range(1, threshold + 1):
                res = http.post(
                    "/inspection/trigger",
                    json={"forced_class": "defect", "pixel_u": 280.0 + i * 20.0, "pixel_v": 240.0},
                )
                res.raise_for_status()
                body = res.json()
                log_entry = body["log"]
                created_log_ids.append(log_entry["id"])

                img_path = Path(log_entry["image_path"])
                assert img_path.exists(), f"Expected saved image file not found: {img_path}"

                img_http = http.get(log_entry["image_url"])
                assert img_http.status_code == 200 and len(img_http.content) > 100
                print(
                    f"  - Defect {i}/{threshold}: log_id={log_entry['id']}, "
                    f"robot_xy={body['robot_xy_mm']}, steps={body['executed_steps']}, "
                    f"image={img_path} (HTTP 200)"
                )

            print(
                f"[PASS 2/6] Triggered {threshold} defect inspections & verified local images + /images URL"
            )

            # 3. GET /logs로 DB 저장 확인
            logs_resp = http.get("/logs", params={"limit": 10})
            logs_resp.raise_for_status()
            fetched_ids = {row["id"] for row in logs_resp.json()}
            for lid in created_log_ids:
                assert lid in fetched_ids, f"Log ID {lid} missing from GET /logs"
            print(f"[PASS 3/6] Verified DB inspection_logs persistence for IDs {created_log_ids}")

            # 4. WAITING_AGV 전환 및 MQTT factory/agv/cmd DUMP 확인
            status = wait_for_fsm_state(http, "WAITING_AGV", timeout=5.0)
            agv_cmd = mq.wait_for(
                TOPIC_AGV_CMD,
                predicate=lambda d: isinstance(d, dict) and d.get("action") == "DUMP",
                timeout=5.0,
            )
            mission_id = int(agv_cmd["mission_id"])
            assert status["defect_count"] == threshold
            print(f"[PASS 4/6] FSM entered WAITING_AGV & AGV MQTT DUMP received: {agv_cmd}")

            # 5. MQTT로 가짜 AGV RETURNED 상태 발행
            mq.publish_payload(
                TOPIC_AGV_STATUS,
                {"mission_id": mission_id, "state": "RETURNED"},
            )
            status = wait_for_fsm_state(http, "IDLE", timeout=5.0)
            assert status["defect_count"] == 0, f"Expected defect_count=0, got {status['defect_count']}"
            assert status["agv_state"] == "RETURNED"
            print("[PASS 5/6] Fake AGV RETURNED processed -> FSM returned to IDLE, defect_count=0")

            # 6. /video_feed 유효한 MJPEG 프레임 확인
            with http.stream("GET", "/video_feed", params={"frames": 1}) as stream:
                assert stream.status_code == 200
                chunk = b"".join(stream.iter_bytes())
                assert b"--frame" in chunk and b"image/jpeg" in chunk
            print("[PASS 6/6] MJPEG /video_feed dummy frame stream verified")

    finally:
        mq.stop()

    print("\nALL E2E MOCK CHECKS PASSED!")


def main() -> None:
    parser = argparse.ArgumentParser(description="AIoT Smart Factory Mock E2E Test (v3)")
    parser.add_argument("--base-url", default="http://127.0.0.1:8000", help="FastAPI base URL")
    parser.add_argument("--mqtt-host", default="127.0.0.1", help="Mosquitto broker host")
    parser.add_argument("--mqtt-port", type=int, default=1883, help="Mosquitto broker port")
    parser.add_argument("--rfid-uid", default="TEST0001", help="Seeded admin RFID UID")
    args = parser.parse_args()

    try:
        run_e2e(args.base_url, args.mqtt_host, args.mqtt_port, args.rfid_uid)
    except Exception as exc:
        print(f"\n[E2E FAILED] {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
