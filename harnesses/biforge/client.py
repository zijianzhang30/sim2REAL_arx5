"""Physical task instructions and the trusted, operator-only arm transition."""
import json
from pathlib import Path

from aspire_review import ARM_FRAMES, BIFORGE_PHASES
from tools.aspire_system2_mcp import TASK_INSTRUCTIONS, host_call
from ..review_client import ReviewClient


_PROTOCOL = Path(__file__).resolve().parents[2] / "simulation/llm4robot-continual-20261206/protocol.json"
DECEMBER = {item["task"]: item["instruction"].strip()
            for item in json.loads(_PROTOCOL.read_bytes())["tasks"]}


class BiForgeClient(ReviewClient):
    tasks = {
        **TASK_INSTRUCTIONS, **DECEMBER,
        "L1-04": "Use the left arm to place the left cup upright at the center. Release and withdraw. "
                 "Use the right arm to nest the right cup inside it. Check stability after release.",
    }
    attended_handoffs = BIFORGE_PHASES

    def __init__(self, socket, *, task, arm, motion=False, max_actions=0):
        if motion and task == "L3-03":
            raise ValueError("L3-03 requires native overlapping bimanual control. Preflight only.")
        if motion and task in ("L1-03", "L2-05", "L3-04") and arm != "left":
            raise ValueError(f"{task} requires physical left")
        super().__init__(socket, task=task, arm=arm, motion=motion, max_actions=max_actions)
        if motion and self.capabilities.get("l2_01_handoff"):
            raise RuntimeError("The host is reserved for an ASPIRE phase")
        self.task = task

    def accept_handoff(self, confirmed_frame):
        """Acknowledge an already completed host-side switch. Never command one."""
        first, second = self.attended_handoffs[self.task]
        frame = ARM_FRAMES[second]
        if (not self.motion or self.arm != first or self.stopped.is_set()
                or self.in_flight.is_set() or confirmed_frame != frame):
            raise PermissionError("Handoff not confirmed for this frame")
        host = host_call(self.socket, "capabilities", {})
        if not (host.get("ok") is True and host.get("protocol") == 2
                and host.get("biforge_handoff") == self.task
                and host.get("biforge_switched") is True and host.get("motion_enabled") is True
                and host.get("motion_arm") == second and host.get("motion_frame") == frame):
            raise PermissionError("Missing operator-confirmed phase change on host")
        self.current = None
        self.arm, self.frame = second, frame
        self.capabilities = host
