"""Measure arrival at the R5 command target after native execution."""

from collections.abc import Mapping, Sequence
from math import isfinite

from robot_tasks.robots.control import ARM_JOINT_TRACKING_TOLERANCE_RAD
from robot_tasks.robots.transforms import finite_vector, pose_errors
from robot_tasks.types import ArmCommand, ArmState, Feedback


# R5Adapter uses this threshold together with its configured TCP position
# tolerance. Upstream PyRUA-Lean adapters define their own (e.g. 5° in RoboDojo).
R5_ORIENTATION_TOLERANCE_RAD = 0.02
ERROR_FIELDS = ('position_error_m', 'orientation_error_rad', 'joint_error_rad')


def _errors(
    command: ArmCommand, state: ArmState | None,
) -> tuple[float | None, float | None, float | None]:
    if state is None:
        return None, None, None

    try:
        if command.kind == 'cartesian_pose' and command.frame == 'world':
            position, orientation = pose_errors(state.tcp_pose_world_wxyz, command.values)
            return (
                position if isfinite(position) else None,
                orientation if isfinite(orientation) else None,
                None,
            )
        if command.kind == 'joint_position':
            actual = finite_vector(state.joint_positions_rad, 6, 'Measured joints')
            target = finite_vector(command.values, 6, 'Target joints')
            error = max(abs(float(a) - float(t)) for a, t in zip(actual, target))
            return None, None, error if isfinite(error) else None
    except (TypeError, ValueError):
        # Measurements can be unavailable. Preserve that distinction from a miss.
        pass
    return None, None, None


def assess_motion_arrival(
    commands: Sequence[ArmCommand],
    measured_state: Mapping[str, ArmState],
    feedback: Feedback,
    *,
    cartesian_tolerance_m: float,
) -> dict:
    """Report measured endpoint error and reach separately from action status.

    Both commanded arms must reach for a synchronized move. A native rejection,
    collision, or timeout cannot count as reaching, even if the arm is close.
    A still-executing motion interrupted by the episode can report geometric
    arrival. Native action completion and episode success are unchanged.
    """
    accepted = feedback.status in {'completed', 'executing'}
    by_arm = {}
    for command in commands:
        if command.kind not in {'cartesian_pose', 'joint_position'}:
            continue

        position, orientation, joint = _errors(command, measured_state.get(command.arm))
        within_tolerance = None
        if position is not None and orientation is not None:
            within_tolerance = (
                position < cartesian_tolerance_m and orientation < R5_ORIENTATION_TOLERANCE_RAD
            )
        elif joint is not None:
            within_tolerance = joint < ARM_JOINT_TRACKING_TOLERANCE_RAD

        by_arm[command.arm] = {
            'position_error_m': position,
            'orientation_error_rad': orientation,
            'joint_error_rad': joint,
            'within_tolerance': within_tolerance,
            'reached': accepted and within_tolerance is True,
        }

    max_errors = {
        field: max((row[field] for row in by_arm.values() if row[field] is not None), default=None)
        for field in ERROR_FIELDS
    }
    return {
        'reached': bool(by_arm) and all(row['reached'] for row in by_arm.values()),
        **max_errors,
        'arrival_by_arm': by_arm,
    }
