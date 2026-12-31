"""Validate paired feedback before constructing a V5 observation."""
import math
from pathlib import Path

from aspire_review import CAMERAS, vector
from workbench_arms import ARM_CHANNELS

PROFILE = "r5_bench_aligned_v2"


def readback(measured, cmd, bounds):
    """Model input only. Keep the original telemetry and outgoing limits intact."""
    lo, hi = vector(bounds, 2)
    measured, cmd = vector([measured, cmd], 2)
    if not 0 <= lo <= hi <= 1:
        raise ValueError("Invalid next opening bounds")
    if 0 <= measured <= 1:
        if not 0 <= cmd <= 1:
            raise ValueError("Inconsistent command readback")
        return measured, cmd
    endpoint = 0. if measured < 0 else 1.
    if not (lo <= endpoint <= hi and endpoint-.02 <= measured <= endpoint+.02
            and endpoint-.02 <= cmd <= endpoint+.02):
        raise ValueError("Inconsistent endpoint readback")
    return endpoint, min(1., max(0., cmd))


def check_observation(obs, previous, seen):
    if not isinstance(obs, dict) or not isinstance(obs.get("images"), dict):
        raise ValueError("Missing observation")
    token = obs["observation_id"]
    stamp = vector([obs["timestamp_s"]], 1)[0]
    if (not isinstance(token, str) or not token.strip() or token in seen or stamp <= 0
            or (previous and stamp <= previous.timestamp_s)):
        raise ValueError("Replayed or out-of-order observation")
    if set(obs["images"]) != set(CAMERAS):
        raise ValueError("Expected exactly three cameras")
    files = [Path(path).stat() for path in obs["images"].values()]
    if len({(s.st_dev, s.st_ino) for s in files}) != 3:
        raise ValueError("Duplicate camera files")
    for side in ARM_CHANNELS:
        row = obs["state"][side]
        q = vector(row["tcp_quaternion_wxyz"], 4)
        if abs(math.hypot(*q)-1) > 1e-4:
            raise ValueError("Invalid orientation")
        readback(row["gripper_measured_normalized"], row["gripper_command_normalized"],
                 row["gripper_next_opening_bounds"])
