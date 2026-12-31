"""Node 2(AGV ESP32) 및 Node 3(RFID ESP32)용 MQTT 클라이언트 추상화 모듈.

토픽 규격 (Mosquitto 0.0.0.0:1883):
  Node 2 — AGV:
    - factory/agv/cmd       (Pub): {"mission_id": 1, "action": "DUMP|STOP"}
    - factory/agv/status    (Sub): {"mission_id": 1, "state": "DOCKED|TO_DUMP|DUMPING|RETURNING|RETURNED|ERROR"}
    - factory/agv/online    (Sub): "ONLINE" | "OFFLINE"  (LWT)

  Node 3 — RFID 단말:
    - factory/rfid/scan     (Sub): {"uid": "TEST0001"}  (단순 문자열 "TEST0001"도 허용)
    - factory/rfid/feedback (Pub): "AUTH_OK" | "DENIED" | "REG_WAIT" | "REG_OK"
"""

from __future__ import annotations

import asyncio
import json
import logging
from abc import ABC, abstractmethod
from collections.abc import Awaitable, Callable
from typing import Any

import paho.mqtt.client as mqtt

logger = logging.getLogger(__name__)

TOPIC_AGV_CMD = "factory/agv/cmd"
TOPIC_AGV_STATUS = "factory/agv/status"
TOPIC_AGV_ONLINE = "factory/agv/online"

TOPIC_RFID_SCAN = "factory/rfid/scan"
TOPIC_RFID_FEEDBACK = "factory/rfid/feedback"

AgvStatusHandler = Callable[[int, str], Awaitable[None]]
AgvOnlineHandler = Callable[[str], Awaitable[None]]
RfidScanHandler = Callable[[str], Awaitable[None]]


class BaseMqttClient(ABC):
    """Node 2(AGV)와 Node 3(RFID) ESP32를 연동하는 추상 MQTT 클라이언트."""

    def __init__(self) -> None:
        self._on_agv_status: AgvStatusHandler | None = None
        self._on_agv_online: AgvOnlineHandler | None = None
        self._on_rfid_scan: RfidScanHandler | None = None

    def set_handlers(
        self,
        *,
        on_agv_status: AgvStatusHandler | None = None,
        on_agv_online: AgvOnlineHandler | None = None,
        on_rfid_scan: RfidScanHandler | None = None,
    ) -> None:
        self._on_agv_status = on_agv_status
        self._on_agv_online = on_agv_online
        self._on_rfid_scan = on_rfid_scan

    async def _dispatch_message(self, topic: str, payload_text: str) -> None:
        text = payload_text.strip()
        if topic == TOPIC_AGV_STATUS:
            try:
                data = json.loads(text)
                mission_id = int(data.get("mission_id", 0))
                state = str(data.get("state", "UNKNOWN")).strip().upper()
            except (json.JSONDecodeError, ValueError, TypeError):
                logger.warning("Invalid JSON on %s: %s", topic, text)
                return
            if self._on_agv_status is not None:
                await self._on_agv_status(mission_id, state)
        elif topic == TOPIC_AGV_ONLINE:
            status = text.strip('"').upper()
            if status in {"ONLINE", "OFFLINE"} and self._on_agv_online is not None:
                await self._on_agv_online(status)
        elif topic == TOPIC_RFID_SCAN:
            uid = ""
            try:
                parsed = json.loads(text)
                if isinstance(parsed, dict) and "uid" in parsed:
                    uid = str(parsed["uid"]).strip()
                elif isinstance(parsed, str):
                    uid = parsed.strip()
            except json.JSONDecodeError:
                uid = text.strip('"').strip()
            if uid and self._on_rfid_scan is not None:
                await self._on_rfid_scan(uid)

    @abstractmethod
    async def start(self) -> None:
        ...

    @abstractmethod
    async def stop(self) -> None:
        ...

    @abstractmethod
    async def publish_agv_cmd(self, mission_id: int, action: str) -> None:
        ...

    @abstractmethod
    async def publish_rfid_feedback(self, status: str) -> None:
        ...


class PahoMqttClient(BaseMqttClient):
    """Mosquitto의 AGV·RFID 토픽을 FastAPI asyncio 루프와 연결하는 Paho MQTT v2 클라이언트."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 1883,
        client_id: str = "smartfactory-backend",
    ) -> None:
        super().__init__()
        self._host = host
        self._port = port
        self._client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
        )
        self._client.on_connect = self._handle_connect
        self._client.on_message = self._handle_message
        self._loop: asyncio.AbstractEventLoop | None = None
        self._connected: bool = False

    def _handle_connect(
        self,
        client: mqtt.Client,
        _userdata: Any,
        _flags: Any,
        reason_code: Any,
        _properties: Any = None,
    ) -> None:
        if reason_code == 0:
            self._connected = True
            client.subscribe(
                [
                    (TOPIC_AGV_STATUS, 1),
                    (TOPIC_AGV_ONLINE, 1),
                    (TOPIC_RFID_SCAN, 1),
                ]
            )
            logger.info(
                "Connected to MQTT broker %s:%d and subscribed to AGV + RFID topics",
                self._host,
                self._port,
            )
        else:
            logger.warning("MQTT connection returned reason_code=%s", reason_code)

    def _handle_message(
        self,
        _client: mqtt.Client,
        _userdata: Any,
        msg: mqtt.MQTTMessage,
    ) -> None:
        payload = msg.payload.decode("utf-8", errors="replace")
        logger.info("[MQTT IN] %s -> %s", msg.topic, payload)
        if self._loop is not None:
            asyncio.run_coroutine_threadsafe(
                self._dispatch_message(msg.topic, payload),
                self._loop,
            )

    async def start(self) -> None:
        self._loop = asyncio.get_running_loop()
        try:
            self._client.connect_async(self._host, self._port, keepalive=30)
            self._client.loop_start()
        except Exception as exc:
            logger.warning("Initial MQTT connect_async warning (%s:%d): %s", self._host, self._port, exc)

    async def stop(self) -> None:
        self._client.loop_stop()
        if self._connected:
            self._client.disconnect()
            self._connected = False

    async def publish_agv_cmd(self, mission_id: int, action: str) -> None:
        payload = json.dumps({"mission_id": mission_id, "action": action})
        logger.info("[MQTT OUT] %s -> %s", TOPIC_AGV_CMD, payload)
        self._client.publish(TOPIC_AGV_CMD, payload, qos=1)

    async def publish_rfid_feedback(self, status: str) -> None:
        payload = status.strip().upper()
        logger.info("[MQTT OUT] %s -> %s", TOPIC_RFID_FEEDBACK, payload)
        self._client.publish(TOPIC_RFID_FEEDBACK, payload, qos=1)


class MockMqttClient(BaseMqttClient):
    """Mosquitto 브로커 없이 AGV·RFID 유닛 테스트에 사용하는 인메모리 목업 MQTT 클라이언트."""

    def __init__(self) -> None:
        super().__init__()
        self.published: list[tuple[str, Any]] = []

    async def start(self) -> None:
        logger.info("MockMqttClient started (AGV + RFID)")

    async def stop(self) -> None:
        logger.info("MockMqttClient stopped")

    async def publish_agv_cmd(self, mission_id: int, action: str) -> None:
        payload = {"mission_id": mission_id, "action": action}
        self.published.append((TOPIC_AGV_CMD, payload))

    async def publish_rfid_feedback(self, status: str) -> None:
        payload = status.strip().upper()
        self.published.append((TOPIC_RFID_FEEDBACK, payload))

    async def simulate_incoming(self, topic: str, payload: str | dict[str, Any]) -> None:
        text = json.dumps(payload) if isinstance(payload, dict) else payload
        await self._dispatch_message(topic, text)
