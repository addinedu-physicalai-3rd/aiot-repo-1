"""FastAPI 엔드포인트와 WebSocket 텔레메트리에서 공용으로 사용하는 Pydantic 요청/응답 모델."""

from __future__ import annotations

from datetime import datetime
from typing import Literal

from pydantic import BaseModel, Field


class AdminCreate(BaseModel):
    rfid_uid: str = Field(..., min_length=2, max_length=64, examples=["A1B2C3D4"])
    name: str = Field(..., min_length=1, max_length=100, examples=["Factory Manager"])
    is_active: bool = True


class AdminUpdate(BaseModel):
    rfid_uid: str | None = Field(default=None, min_length=2, max_length=64)
    name: str | None = Field(default=None, min_length=1, max_length=100)
    is_active: bool | None = None


class AdminResponse(BaseModel):
    id: int
    rfid_uid: str
    name: str
    is_active: bool
    created_at: datetime


class RegisterModeRequest(BaseModel):
    enabled: bool = True


class MockRfidRequest(BaseModel):
    uid: str = Field(..., min_length=1, max_length=64, examples=["TEST0001"])


class InspectionLogResponse(BaseModel):
    id: int
    timestamp: datetime
    pred_class: Literal["good", "defect"]
    confidence: float
    image_path: str
    image_url: str
    is_false_positive: bool


class FalsePositiveUpdate(BaseModel):
    is_false_positive: bool = True


class InspectionTriggerRequest(BaseModel):
    forced_class: Literal["good", "defect"] | None = None
    pixel_u: float | None = None
    pixel_v: float | None = None


class InspectionTriggerResponse(BaseModel):
    log: InspectionLogResponse
    pixel_uv: tuple[float, float]
    robot_xy_mm: tuple[float, float]
    executed_steps: int
    fsm_state: str
    defect_count: int
    defect_threshold: int


class EstopRequest(BaseModel):
    reason: str = Field(default="DASHBOARD_ESTOP", max_length=120)


class TelemetrySnapshot(BaseModel):
    type: str = "telemetry"
    fsm_state: str
    defect_count: int
    defect_threshold: int
    agv_state: str
    agv_online: str
    mission_id: int
    register_mode: bool
    current_admin: dict[str, str | int] | None = None
    arm_state: str
    arm_temp: float
    last_estop_reason: str | None = None
    timestamp: str
