"""MeArm 방식 평행사변형 4축 로봇팔의 해석적 역기구학(IK) 및 정기구학(FK) 솔버.

좌표계 규약:
- 로봇 베이스 원점 (0, 0, 0)은 회전축 바로 아래 작업대 평면에 위치합니다.
- +X는 정면, +Y는 왼쪽, +Z는 위쪽 방향입니다.
- 베이스 회전각: phi = atan2(y, x).
- 베이스 축에서 그리퍼 끝까지의 수평 거리: r = hypot(x, y).
- 평행사변형 링크 구조상 그리퍼가 항상 수평을 유지하므로:
    r_wrist = r - L_gripper
    z_wrist = z - base_height
- 2링크 평면 IK(elbow-up)로 어깨 각도 theta1(수평 기준)과 상대 팔꿈치 각도 theta2 <= 0을 계산합니다.
- 팔꿈치 서보는 후방 평행사변형 링크를 구동하므로 수평선 기준 절대 각도 alpha = theta1 + theta2에 매핑됩니다.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Literal

from backend.kinematics.arm_config import DEFAULT_ARM_CONFIG, ArmConfig

logger = logging.getLogger(__name__)


class UnreachableTargetError(ValueError):
    """목표 직교 좌표가 로봇팔 도달 범위를 벗어날 때 발생하는 예외."""


class LinkageInterferenceError(UnreachableTargetError):
    """어깨-팔꿈치 각도 차이가 평행사변형 링크 한계를 벗어날 때 발생하는 예외."""


class JointLimitError(UnreachableTargetError):
    """계산된 서보 명령 각도가 물리적 구동 한계를 벗어날 때 발생하는 예외."""


@dataclass(frozen=True)
class Point3D:
    """로봇 베이스 좌표계 기준 3차원 직교 좌표 (mm)."""

    x: float
    y: float
    z: float


@dataclass(frozen=True)
class JointAngles:
    """서보 명령 각도(도) 및 선택적 기구학 메타데이터."""

    base: float
    shoulder: float
    elbow: float
    gripper: float
    phi_deg: float = 0.0
    theta1_deg: float = 0.0
    theta2_deg: float = 0.0
    alpha_deg: float = 0.0

    def to_serial_ints(self) -> tuple[int, int, int, int]:
        """아두이노 Servo.write()용 정수 도 단위로 반올림하여 반환합니다."""
        return (
            int(round(self.base)),
            int(round(self.shoulder)),
            int(round(self.elbow)),
            int(round(self.gripper)),
        )


@dataclass(frozen=True)
class WaypointStep:
    """픽앤플레이스 모션 시퀀스의 이름 있는 경유지 단계."""

    name: str
    target: Point3D
    joints: JointAngles


class ParallelogramIKSolver:
    """MeArm 로봇팔용 해석적 IK/FK 솔버 및 픽앤플레이스 모션 플래너."""

    def __init__(self, config: ArmConfig = DEFAULT_ARM_CONFIG) -> None:
        self.config = config

    def clamp_shoulder_elbow_angles(
        self,
        theta1_deg: float,
        alpha_deg: float,
    ) -> tuple[float, float]:
        """평행사변형 링크 간섭을 막기 위해 전완 절대 각도 alpha를 클램핑합니다.

        유지 조건:
            min_shoulder_elbow_diff_deg <= (theta1_deg - alpha_deg) <= max_shoulder_elbow_diff_deg
        """
        diff = theta1_deg - alpha_deg
        clamped_diff = max(
            self.config.min_shoulder_elbow_diff_deg,
            min(self.config.max_shoulder_elbow_diff_deg, diff),
        )
        clamped_alpha = theta1_deg - clamped_diff
        return theta1_deg, clamped_alpha

    def clamp_servo_angles(self, joints: JointAngles) -> JointAngles:
        """링크 간섭 한계와 물리적 서보 범위 모두에 맞춰 서보 각도를 클램핑합니다."""
        phi_deg = (joints.base - self.config.base_offset_deg) * self.config.base_dir
        theta1_deg = (joints.shoulder - self.config.shoulder_offset_deg) * self.config.shoulder_dir
        alpha_deg = (joints.elbow - self.config.elbow_offset_deg) * self.config.elbow_dir

        theta1_deg, alpha_deg = self.clamp_shoulder_elbow_angles(theta1_deg, alpha_deg)

        base = self._clamp(
            self.config.base_offset_deg + self.config.base_dir * phi_deg,
            self.config.base_limits,
        )
        shoulder = self._clamp(
            self.config.shoulder_offset_deg + self.config.shoulder_dir * theta1_deg,
            self.config.shoulder_limits,
        )
        elbow = self._clamp(
            self.config.elbow_offset_deg + self.config.elbow_dir * alpha_deg,
            self.config.elbow_limits,
        )
        gripper = self._clamp(joints.gripper, self.config.gripper_limits)

        return JointAngles(
            base=base,
            shoulder=shoulder,
            elbow=elbow,
            gripper=gripper,
            phi_deg=phi_deg,
            theta1_deg=theta1_deg,
            theta2_deg=alpha_deg - theta1_deg,
            alpha_deg=alpha_deg,
        )

    def solve_ik(
        self,
        x: float,
        y: float,
        z: float,
        gripper_deg: float | None = None,
        clamp_interference: bool = False,
    ) -> JointAngles:
        """목표 좌표 (x, y, z)[mm]에 대한 서보 각도 (base, shoulder, elbow, gripper)를 계산합니다.

        인자:
            x, y, z: 목표 그리퍼 끝 위치 (mm, 로봇 베이스 좌표계).
            gripper_deg: 원하는 그리퍼 서보 각도 (기본값: 열림).
            clamp_interference: True이면 예외 대신 링크 간섭 및 서보 범위를 클램핑합니다.

        예외:
            UnreachableTargetError: 도달 가능 범위 밖의 목표 좌표인 경우.
            LinkageInterferenceError: 어깨-팔꿈치 각도 차이로 기구 간섭 위험이 있는 경우.
            JointLimitError: 계산된 서보 각도가 물리적 서보 한계를 벗어난 경우.
        """
        cfg = self.config
        grip = cfg.gripper_open_deg if gripper_deg is None else gripper_deg

        r_tip = math.hypot(x, y)
        if r_tip <= 1e-6:
            raise UnreachableTargetError(
                f"Target ({x:.1f}, {y:.1f}, {z:.1f}) lies on base rotation axis (r_tip=0)."
            )

        phi_rad = math.atan2(y, x)
        r_w = r_tip - cfg.L_gripper
        z_w = z - cfg.base_height

        if r_w < cfg.min_wrist_radius_mm:
            raise UnreachableTargetError(
                f"Target ({x:.1f}, {y:.1f}, {z:.1f}) is too close to base "
                f"(r_wrist={r_w:.2f} mm < min {cfg.min_wrist_radius_mm:.2f} mm)."
            )

        dist = math.hypot(r_w, z_w)
        max_reach = cfg.L1 + cfg.L2
        min_reach = abs(cfg.L1 - cfg.L2)
        eps = 1e-6

        if dist > max_reach + eps or dist < max(min_reach - eps, 1e-6):
            raise UnreachableTargetError(
                f"Target ({x:.1f}, {y:.1f}, {z:.1f}) out of 2-link reach: "
                f"dist={dist:.2f} mm not in [{min_reach:.2f}, {max_reach:.2f}] mm."
            )

        cos_theta2 = (r_w * r_w + z_w * z_w - cfg.L1 * cfg.L1 - cfg.L2 * cfg.L2) / (
            2.0 * cfg.L1 * cfg.L2
        )
        if cos_theta2 < -1.0 - eps or cos_theta2 > 1.0 + eps:
            raise UnreachableTargetError(
                f"Law of cosines domain error (cos_theta2={cos_theta2:.4f}) "
                f"for target ({x:.1f}, {y:.1f}, {z:.1f})."
            )
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))

        # Elbow-up 해 선택: 전완이 상완 기준으로 아래로 꺾임 (theta2 <= 0)
        theta2_rad = -math.acos(cos_theta2)
        k1 = cfg.L1 + cfg.L2 * math.cos(theta2_rad)
        k2 = cfg.L2 * math.sin(theta2_rad)
        theta1_rad = math.atan2(z_w, r_w) - math.atan2(k2, k1)

        # 평행사변형 팔꿈치 서보는 수평선 기준 절대 각도 alpha를 제어
        alpha_rad = theta1_rad + theta2_rad

        phi_deg = math.degrees(phi_rad)
        theta1_deg = math.degrees(theta1_rad)
        theta2_deg = math.degrees(theta2_rad)
        alpha_deg = math.degrees(alpha_rad)

        diff = theta1_deg - alpha_deg
        if diff < cfg.min_shoulder_elbow_diff_deg or diff > cfg.max_shoulder_elbow_diff_deg:
            if clamp_interference:
                logger.warning(
                    "Clamping shoulder-elbow diff %.2f deg into [%.1f, %.1f]",
                    diff,
                    cfg.min_shoulder_elbow_diff_deg,
                    cfg.max_shoulder_elbow_diff_deg,
                )
                theta1_deg, alpha_deg = self.clamp_shoulder_elbow_angles(theta1_deg, alpha_deg)
                theta2_deg = alpha_deg - theta1_deg
            else:
                raise LinkageInterferenceError(
                    f"Linkage interference at ({x:.1f}, {y:.1f}, {z:.1f}): "
                    f"theta1-alpha={diff:.2f} deg outside "
                    f"[{cfg.min_shoulder_elbow_diff_deg:.1f}, {cfg.max_shoulder_elbow_diff_deg:.1f}] deg."
                )

        base_servo = cfg.base_offset_deg + cfg.base_dir * phi_deg
        shoulder_servo = cfg.shoulder_offset_deg + cfg.shoulder_dir * theta1_deg
        elbow_servo = cfg.elbow_offset_deg + cfg.elbow_dir * alpha_deg

        raw_joints = JointAngles(
            base=base_servo,
            shoulder=shoulder_servo,
            elbow=elbow_servo,
            gripper=grip,
            phi_deg=phi_deg,
            theta1_deg=theta1_deg,
            theta2_deg=theta2_deg,
            alpha_deg=alpha_deg,
        )

        if clamp_interference:
            return self.clamp_servo_angles(raw_joints)

        self._validate_servo_limit("base", base_servo, cfg.base_limits)
        self._validate_servo_limit("shoulder", shoulder_servo, cfg.shoulder_limits)
        self._validate_servo_limit("elbow", elbow_servo, cfg.elbow_limits)
        self._validate_servo_limit("gripper", grip, cfg.gripper_limits)
        return raw_joints

    def forward_kinematics(self, joints: JointAngles) -> Point3D:
        """서보 각도로부터 그리퍼 끝의 직교 좌표 (x, y, z)를 계산합니다."""
        cfg = self.config

        phi_deg = (joints.base - cfg.base_offset_deg) * cfg.base_dir
        theta1_deg = (joints.shoulder - cfg.shoulder_offset_deg) * cfg.shoulder_dir
        alpha_deg = (joints.elbow - cfg.elbow_offset_deg) * cfg.elbow_dir

        phi_rad = math.radians(phi_deg)
        theta1_rad = math.radians(theta1_deg)
        alpha_rad = math.radians(alpha_deg)

        r_wrist = cfg.L1 * math.cos(theta1_rad) + cfg.L2 * math.cos(alpha_rad)
        z_wrist = cfg.base_height + cfg.L1 * math.sin(theta1_rad) + cfg.L2 * math.sin(alpha_rad)

        r_tip = r_wrist + cfg.L_gripper
        x = r_tip * math.cos(phi_rad)
        y = r_tip * math.sin(phi_rad)
        z = z_wrist
        return Point3D(x=x, y=y, z=z)

    def plan_pick_and_place(
        self,
        pick_xy: tuple[float, float],
        pred_class: Literal["good", "defect"],
        clamp_interference: bool = False,
    ) -> list[WaypointStep]:
        """분류 대상 객체의 전체 픽앤플레이스 관절 각도 시퀀스를 생성합니다."""
        cfg = self.config
        px, py = pick_xy
        dx, dy = cfg.good_zone_xy if pred_class == "good" else cfg.defect_agv_xy
        hx, hy, hz = cfg.home_xyz

        waypoints: list[tuple[str, Point3D, float]] = [
            ("approach_pick", Point3D(px, py, cfg.safe_z_mm), cfg.gripper_open_deg),
            ("descend_pick", Point3D(px, py, cfg.pick_z_mm), cfg.gripper_open_deg),
            ("grasp", Point3D(px, py, cfg.pick_z_mm), cfg.gripper_closed_deg),
            ("lift_pick", Point3D(px, py, cfg.safe_z_mm), cfg.gripper_closed_deg),
            ("move_place", Point3D(dx, dy, cfg.safe_z_mm), cfg.gripper_closed_deg),
            ("descend_place", Point3D(dx, dy, cfg.place_z_mm), cfg.gripper_closed_deg),
            ("release", Point3D(dx, dy, cfg.place_z_mm), cfg.gripper_open_deg),
            ("retreat", Point3D(dx, dy, cfg.safe_z_mm), cfg.gripper_open_deg),
            ("home", Point3D(hx, hy, hz), cfg.gripper_open_deg),
        ]

        plan: list[WaypointStep] = []
        for name, target, grip in waypoints:
            joints = self.solve_ik(
                target.x,
                target.y,
                target.z,
                gripper_deg=grip,
                clamp_interference=clamp_interference,
            )
            plan.append(WaypointStep(name=name, target=target, joints=joints))
        return plan

    @staticmethod
    def _clamp(value: float, bounds: tuple[float, float]) -> float:
        return max(bounds[0], min(bounds[1], value))

    @staticmethod
    def _validate_servo_limit(name: str, value: float, bounds: tuple[float, float]) -> None:
        if value < bounds[0] - 1e-6 or value > bounds[1] + 1e-6:
            raise JointLimitError(
                f"Servo '{name}' angle {value:.2f} deg outside limits [{bounds[0]}, {bounds[1]}]."
            )
