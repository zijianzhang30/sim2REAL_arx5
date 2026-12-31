"""Host-side dispatch for isolated Cells. Use the physical arm base for every pose."""
from __future__ import annotations

from copy import deepcopy
from io import BytesIO
from math import isfinite, radians
from time import monotonic

import numpy as np
from PIL import Image

from aspire_review import CAMERAS
from harnesses.review_client import ReviewClient


def numbers(value, size):
    array = np.asarray(value)
    if array.shape != (size,) or array.dtype.kind not in "iuf" or not np.isfinite(array).all():
        raise ValueError(f"Expected {size} finite values")
    return array.astype(float).tolist()


class PhysicalCells:
    """One trusted host-side endpoint per episode, separate from the model's Cell process."""

    def __init__(self, client: ReviewClient, *, review=None, confirmed_frame=None):
        if client.motion and confirmed_frame != client.frame:
            raise ValueError("Explicitly confirm the physical working-arm base frame")
        if client.motion and (not callable(review) or client.deadline is None
                              or not isfinite(client.deadline) or client.deadline <= monotonic()):
            raise ValueError("Attended motion requires a review callback and a future deadline")
        self.client = client
        self.review = review

    def state(self):
        return self.public_state(self.client.observe())

    @staticmethod
    def public_state(obs):
        arms = {name: getattr(obs, name) for name in ("left", "right")}
        return {
            "observation_id": obs.observation_id,
            "time_s": obs.timestamp_s,
            "motion_arm": obs.motion_arm,
            "tcp": {name: {"xyz": a.tcp_position_m, "quat_wxyz": a.tcp_quaternion_wxyz,
                           "frame": a.frame} for name, a in arms.items()},
            "joints_rad": {name: [radians(q) for q in a.joints_deg] for name, a in arms.items()},
            "opening": {name: a.gripper_measured_normalized for name, a in arms.items()},
            "next_opening_bounds": {name: a.gripper_next_opening_bounds for name, a in arms.items()},
            "cameras": list(CAMERAS),
            "camera_mode": "rgb",
            "sync_available": False,
        }

    def image(self, camera="overview"):
        """Return the RGB belonging to the latest confirmed state."""
        with Image.open(BytesIO(self.client.artifact(camera))) as image:
            return np.asarray(image.convert("RGB")).copy()

    def _submit(self, arm, tool, arguments):
        if arm != self.client.arm:
            raise ValueError("Only the physical working arm is eligible")
        if not self.client.motion or self.review is None:
            raise PermissionError("Observation only")
        if self.client.deadline is None or not isfinite(self.client.deadline):
            raise RuntimeError("A finite episode deadline is required")
        if monotonic() >= self.client.deadline:
            self.client.stop("timeout")
        before = self.client.current
        if before is None or self.client.stopped.is_set():
            raise RuntimeError("A current observation and active session are required")
        if self.client.attempts >= self.client.max_actions:
            return {"status": "action_budget", "reached": False}
        # A human-supplied note is scoped to one request and the snapshot just shown.
        # Pass an independent copy so a UI cannot silently edit the reviewed target.
        note = self.review(before, tool, deepcopy(arguments))
        if self.client.current is not before or not isinstance(note, str) or not note.strip():
            raise PermissionError("Fresh observation and operator review required")
        envelope = self.client.execute_tool(tool, dict(arguments, note=note))
        result = envelope["log"]["result"] if "state" in envelope else envelope
        return dict(result, reached=result.get("settled") is True)

    def move(self, arm, xyz, quat=None):
        if self.client.current is None:
            raise RuntimeError("Call state() first")
        q = self.client.current.working.tcp_quaternion_wxyz if quat is None else quat
        q = numbers(q, 4)
        if abs(sum(v*v for v in q)**0.5 - 1) > 1e-3:
            raise ValueError("Expected a unit WXYZ quaternion")
        target = {"position": numbers(xyz, 3), "quaternion_wxyz": q, "frame": self.client.frame}
        return self._submit(arm, "cap_move_to_pose", {"target_pose": target})

    def gripper(self, arm, opening):
        position = numbers([opening], 1)[0]
        if not 0 <= position <= 1:
            raise ValueError("Expected a normalized opening in [0, 1]")
        return self._submit(arm, "cap_set_gripper", {"position": position})
