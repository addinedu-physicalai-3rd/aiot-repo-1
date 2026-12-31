"""Ubuntu 호스트 OS에서 네이티브로 실행되는 FastAPI 애플리케이션 진입점."""

from __future__ import annotations

import logging
from contextlib import asynccontextmanager
from typing import AsyncIterator

import uvicorn
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

from backend.api.routes import router
from backend.comms.mqtt_client import BaseMqttClient, MockMqttClient, PahoMqttClient
from backend.comms.serial_client import BaseArmSerialClient, MockArmSerialClient, PySerialArmClient
from backend.config import Settings
from backend.core.fsm import FactoryFSM
from backend.core.telemetry import TelemetryHub
from backend.core.video import VideoStreamManager
from backend.db.repository import BaseRepository, InMemoryRepository, MySQLRepository
from backend.kinematics.arm_config import DEFAULT_ARM_CONFIG
from backend.kinematics.ik_solver import ParallelogramIKSolver
from backend.vision.detector import BaseDetector, MockDetector
from backend.vision.homography import HomographyMapper

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger(__name__)


def create_app(
    settings: Settings | None = None,
    *,
    repo: BaseRepository | None = None,
    serial_client: BaseArmSerialClient | None = None,
    mqtt_client: BaseMqttClient | None = None,
    detector: BaseDetector | None = None,
) -> FastAPI:
    """테스트 시 의존성 주입이 가능하도록 FastAPI 애플리케이션을 생성하고 구성합니다."""
    cfg = settings or Settings.from_env()
    cfg.image_storage_dir.mkdir(parents=True, exist_ok=True)

    resolved_repo: BaseRepository = repo or (
        InMemoryRepository()
        if cfg.use_memory_db
        else MySQLRepository(
            host=cfg.mysql_host,
            port=cfg.mysql_port,
            database=cfg.mysql_database,
            user=cfg.mysql_user,
            password=cfg.mysql_password,
        )
    )

    resolved_serial: BaseArmSerialClient = serial_client or (
        MockArmSerialClient(
            heartbeat_interval_sec=cfg.serial_heartbeat_interval_sec,
            move_delay_sec=cfg.mock_move_delay_sec,
        )
        if cfg.mock_serial
        else PySerialArmClient(
            port=cfg.arm_serial_port,
            baudrate=cfg.serial_baudrate,
            heartbeat_interval_sec=cfg.serial_heartbeat_interval_sec,
        )
    )

    resolved_mqtt: BaseMqttClient = mqtt_client or (
        MockMqttClient()
        if cfg.mock_mqtt
        else PahoMqttClient(
            host=cfg.mqtt_host,
            port=cfg.mqtt_port,
            client_id=cfg.mqtt_client_id,
        )
    )

    resolved_detector: BaseDetector = detector or MockDetector()
    homography = HomographyMapper(cfg.homography_path)
    ik_solver = ParallelogramIKSolver(DEFAULT_ARM_CONFIG)
    video_manager = VideoStreamManager(
        camera_index=cfg.camera_index,
        use_mock_camera=cfg.use_mock_camera,
    )
    telemetry_hub = TelemetryHub()

    fsm = FactoryFSM(
        repo=resolved_repo,
        serial_client=resolved_serial,
        mqtt_client=resolved_mqtt,
        detector=resolved_detector,
        homography=homography,
        ik_solver=ik_solver,
        video_manager=video_manager,
        telemetry_hub=telemetry_hub,
        image_storage_dir=cfg.image_storage_dir,
        defect_threshold=cfg.defect_threshold,
    )

    @asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        logger.info("Starting AIoT Smart Factory Backend (MOCK_SERIAL=%s, MOCK_MQTT=%s)", cfg.mock_serial, cfg.mock_mqtt)
        video_manager.start()
        await resolved_serial.start()
        await resolved_mqtt.start()
        try:
            yield
        finally:
            await resolved_mqtt.stop()
            await resolved_serial.stop()
            video_manager.stop()
            logger.info("AIoT Smart Factory Backend stopped cleanly.")

    app = FastAPI(
        title="AIoT Smart Factory Backend",
        version="0.1.0",
        description="Ubuntu Host FastAPI Orchestrator for 4-DOF Robot Arm, Vision/IK, RFID, and AGV.",
        lifespan=lifespan,
    )

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    app.state.settings = cfg
    app.state.repo = resolved_repo
    app.state.serial_client = resolved_serial
    app.state.mqtt_client = resolved_mqtt
    app.state.detector = resolved_detector
    app.state.homography = homography
    app.state.ik_solver = ik_solver
    app.state.video = video_manager
    app.state.telemetry_hub = telemetry_hub
    app.state.fsm = fsm

    app.include_router(router)
    app.mount("/images", StaticFiles(directory=str(cfg.image_storage_dir), check_dir=False), name="images")

    return app


app = create_app()


if __name__ == "__main__":
    cfg = Settings.from_env()
    uvicorn.run("backend.main:app", host=cfg.app_host, port=cfg.app_port, reload=False)
