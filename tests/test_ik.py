"""평행사변형 4축 IK 솔버와 정기구학(FK)을 자가 검증하는 유닛 테스트."""

from __future__ import annotations

import math

import pytest

from backend.kinematics.arm_config import ArmConfig
from backend.kinematics.ik_solver import (
    JointAngles,
    LinkageInterferenceError,
    ParallelogramIKSolver,
    UnreachableTargetError,
)


@pytest.fixture()
def solver() -> ParallelogramIKSolver:
    return ParallelogramIKSolver(ArmConfig())


@pytest.mark.parametrize(
    ("x", "y", "z"),
    [
        (155.0, 0.0, 95.0),
        (165.0, 0.0, 20.0),
        (140.0, 50.0, 45.0),
        (140.0, -50.0, 45.0),
        (190.0, 20.0, 60.0),
        (120.0, 110.0, 35.0),
        (120.0, -110.0, 35.0),
        (120.0, 110.0, 85.0),
        (120.0, -110.0, 85.0),
        (175.0, -40.0, 25.0),
    ],
)
def test_ik_fk_roundtrip_accuracy(solver: ParallelogramIKSolver, x: float, y: float, z: float) -> None:
    """작업 영역 전역에서 FK(IK(x, y, z)) 오차가 0.5mm 이내인지 검증."""
    joints = solver.solve_ik(x, y, z)
    fk_pt = solver.forward_kinematics(joints)

    error_mm = math.sqrt((fk_pt.x - x) ** 2 + (fk_pt.y - y) ** 2 + (fk_pt.z - z) ** 2)
    assert error_mm < 0.5, f"FK error {error_mm:.4f} mm exceeded 0.5 mm for ({x}, {y}, {z})"
    # 평행사변형 절대 전완 각도 매핑 검증: alpha = theta1 + theta2
    assert math.isclose(joints.alpha_deg, joints.theta1_deg + joints.theta2_deg, abs_tol=1e-6)


def test_custom_servo_directions_and_offsets_roundtrip() -> None:
    """서보 오프셋과 반전 방향 부호를 변경해도 FK(IK)가 일치하는지 검증."""
    custom_cfg = ArmConfig(
        L1=85.0,
        L2=78.0,
        L_gripper=60.0,
        base_height=50.0,
        base_offset_deg=92.0,
        base_dir=-1,
        shoulder_offset_deg=175.0,
        shoulder_dir=-1,
        elbow_offset_deg=85.0,
        elbow_dir=-1,
    )
    custom_solver = ParallelogramIKSolver(custom_cfg)
    target = (160.0, 35.0, 50.0)
    joints = custom_solver.solve_ik(*target)
    fk_pt = custom_solver.forward_kinematics(joints)

    error_mm = math.dist((fk_pt.x, fk_pt.y, fk_pt.z), target)
    assert error_mm < 0.5


@pytest.mark.parametrize(
    ("x", "y", "z"),
    [
        (350.0, 0.0, 50.0),    # L1 + L2 + L_gripper 최대 도달 범위 초과
        (20.0, 0.0, 50.0),     # 베이스 축에 너무 가까움 (r_w < min_wrist_radius)
        (0.0, 0.0, 80.0),      # 베이스 특이점 축 위
        (160.0, 0.0, 260.0),   # 최대 높이 초과
    ],
)
def test_unreachable_targets_raise(solver: ParallelogramIKSolver, x: float, y: float, z: float) -> None:
    with pytest.raises(UnreachableTargetError):
        solver.solve_ik(x, y, z)


def test_linkage_interference_detection_and_clamping(solver: ParallelogramIKSolver) -> None:
    """엄격 모드에서 링크 간섭 예외가 발생하고, 클램핑 모드에서 안전하게 제한되는지 검증."""
    # 거의 일직선에 가까운 팔 자세 (r_w ~ 159mm -> theta1 - alpha ~ 12도 < 최소 25도)
    near_straight = (224.0, 0.0, 55.0)
    with pytest.raises(LinkageInterferenceError):
        solver.solve_ik(*near_straight, clamp_interference=False)

    clamped = solver.solve_ik(*near_straight, clamp_interference=True)
    diff = clamped.theta1_deg - clamped.alpha_deg
    assert solver.config.min_shoulder_elbow_diff_deg - 1e-6 <= diff <= solver.config.max_shoulder_elbow_diff_deg + 1e-6

    # 위험한 관절 명령에 대한 clamp_servo_angles 직접 검증
    unsafe = JointAngles(base=90.0, shoulder=140.0, elbow=20.0, gripper=50.0)
    safe = solver.clamp_servo_angles(unsafe)
    assert solver.config.elbow_limits[0] <= safe.elbow <= solver.config.elbow_limits[1]
    assert (safe.theta1_deg - safe.alpha_deg) <= solver.config.max_shoulder_elbow_diff_deg + 1e-6


@pytest.mark.parametrize("pred_class", ["good", "defect"])
def test_pick_and_place_plan_all_waypoints_valid(
    solver: ParallelogramIKSolver,
    pred_class: str,
) -> None:
    steps = solver.plan_pick_and_place((165.0, 15.0), pred_class)  # type: ignore[arg-type]
    assert len(steps) == 9
    assert steps[0].name == "approach_pick"
    assert steps[-1].name == "home"

    for step in steps:
        fk = solver.forward_kinematics(step.joints)
        err = math.dist((fk.x, fk.y, fk.z), (step.target.x, step.target.y, step.target.z))
        assert err < 0.5, f"Waypoint {step.name} FK error {err:.4f} mm"
