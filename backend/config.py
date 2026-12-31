"""환경변수 / .env 파일에서 애플리케이션 설정을 불러오는 모듈."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from dotenv import load_dotenv


def _as_bool(value: str | None, default: bool) -> bool:
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "on"}


@dataclass(frozen=True)
class Settings:
    app_host: str = "0.0.0.0"
    app_port: int = 8000

    # MySQL 8 (Docker 로컬호스트:3306)
    mysql_host: str = "127.0.0.1"
    mysql_port: int = 3306
    mysql_database: str = "smart_factory"
    mysql_user: str = "factory_user"
    mysql_password: str = "factory_pass123"
    use_memory_db: bool = False

    # Mosquitto MQTT (Docker 0.0.0.0:1883 — Node 2 AGV + Node 3 RFID ESP32)
    mqtt_host: str = "127.0.0.1"
    mqtt_port: int = 1883
    mqtt_client_id: str = "smartfactory-backend"
    mock_mqtt: bool = False

    # Node 1: Arduino Uno USB 시리얼 (4축 로봇팔 전용)
    mock_serial: bool = True
    arm_serial_port: str = "/dev/ttyACM0"
    serial_baudrate: int = 115200
    serial_heartbeat_interval_sec: float = 0.5
    mock_move_delay_sec: float = 0.15

    # 비전 및 이미지 스토리지
    camera_index: int = 0
    use_mock_camera: bool = True
    homography_path: Path = Path("backend/vision/H.npy")
    image_storage_dir: Path = Path("storage/images")

    # 공장 FSM 설정
    defect_threshold: int = 3

    @classmethod
    def from_env(cls) -> Settings:
        load_dotenv()
        return cls(
            app_host=os.getenv("APP_HOST", "0.0.0.0"),
            app_port=int(os.getenv("APP_PORT", "8000")),
            mysql_host=os.getenv("MYSQL_HOST", "127.0.0.1"),
            mysql_port=int(os.getenv("MYSQL_PORT", "3306")),
            mysql_database=os.getenv("MYSQL_DATABASE", "smart_factory"),
            mysql_user=os.getenv("MYSQL_USER", "factory_user"),
            mysql_password=os.getenv("MYSQL_PASSWORD", "factory_pass123"),
            use_memory_db=_as_bool(os.getenv("USE_MEMORY_DB"), False),
            mqtt_host=os.getenv("MQTT_HOST", "127.0.0.1"),
            mqtt_port=int(os.getenv("MQTT_PORT", "1883")),
            mqtt_client_id=os.getenv("MQTT_CLIENT_ID", "smartfactory-backend"),
            mock_mqtt=_as_bool(os.getenv("MOCK_MQTT"), False),
            mock_serial=_as_bool(os.getenv("MOCK_SERIAL"), True),
            arm_serial_port=os.getenv("ARM_SERIAL_PORT") or os.getenv("SERIAL_PORT", "/dev/ttyACM0"),
            serial_baudrate=int(os.getenv("SERIAL_BAUDRATE", "115200")),
            serial_heartbeat_interval_sec=float(os.getenv("SERIAL_HEARTBEAT_INTERVAL_SEC", "0.5")),
            mock_move_delay_sec=float(os.getenv("MOCK_MOVE_DELAY_SEC", "0.15")),
            camera_index=int(os.getenv("CAMERA_INDEX", "0")),
            use_mock_camera=_as_bool(os.getenv("USE_MOCK_CAMERA"), True),
            homography_path=Path(os.getenv("HOMOGRAPHY_PATH", "backend/vision/H.npy")),
            image_storage_dir=Path(os.getenv("IMAGE_STORAGE_DIR", "storage/images")),
            defect_threshold=int(os.getenv("DEFECT_THRESHOLD", "3")),
        )
