"""MeArm 4축 로봇팔의 기구 치수, 서보 보정값, 작업 영역 상수 정의.

실물 아크릴 프레임 도착 후 아래 링크 길이(mm)와 서보 영점 오프셋/방향 부호만 실측값으로 수정하면
IK/FK 솔버와 FSM 정렬 시퀀스에 즉시 반영됩니다.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmConfig:
    """MeArm 방식 평행사변형 4축 로봇팔 설정."""

    # --- 링크 길이 (mm) ---
    L1: float = 80.0           # 상완 (어깨 축 -> 팔꿈치 축)
    L2: float = 80.0           # 전완 (팔꿈치 축 -> 손목 축)
    L_gripper: float = 65.0    # 손목 축 -> 그리퍼 끝 수평 오프셋
    base_height: float = 55.0  # 작업대(Z=0) 기준 어깨 축 높이

    # --- 서보 영점 오프셋 (도) 및 회전 방향 부호 (+1 또는 -1) ---
    # 서보 각도 = 오프셋 + 방향 * 기구학 각도
    base_offset_deg: float = 90.0
    base_dir: int = 1
    base_limits: tuple[float, float] = (0.0, 180.0)

    shoulder_offset_deg: float = 0.0
    shoulder_dir: int = 1
    shoulder_limits: tuple[float, float] = (5.0, 175.0)

    # 평행사변형 팔꿈치 서보는 전완의 수평선 기준 절대 각도 alpha = theta1 + theta2를 제어
    elbow_offset_deg: float = 100.0
    elbow_dir: int = 1
    elbow_limits: tuple[float, float] = (5.0, 175.0)

    gripper_open_deg: float = 35.0
    gripper_closed_deg: float = 95.0
    gripper_limits: tuple[float, float] = (20.0, 130.0)

    # --- 기구 링크 간섭 방지 한계 ---
    # 내부 굽힘각(theta1 - alpha = -theta2)이 안전한 범위 안에 있도록 제한
    min_shoulder_elbow_diff_deg: float = 25.0
    max_shoulder_elbow_diff_deg: float = 155.0
    min_wrist_radius_mm: float = 10.0

    # --- 분류 작업 영역 좌표 (mm, 로봇 베이스 좌표계) ---
    safe_z_mm: float = 85.0
    pick_z_mm: float = 20.0
    place_z_mm: float = 35.0
    good_zone_xy: tuple[float, float] = (120.0, 110.0)
    defect_agv_xy: tuple[float, float] = (120.0, -110.0)
    home_xyz: tuple[float, float, float] = (155.0, 0.0, 95.0)


DEFAULT_ARM_CONFIG = ArmConfig()
