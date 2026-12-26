"""Persistent PyRUA-Lean Cells for the attended ARX5 station."""
from __future__ import annotations

from dataclasses import asdict
from pyrualean._backend import EpisodeFinished, ToolError
from pyrualean._robot import RobotBase
from pyrualean.arms import ArmResult, ArmToolkit
from aspire_review import CAMERAS, vector
from harnesses.review_client import Action, ArmState, ReviewClient, State


class ReviewBackend(ReviewClient):
    tool_error = ToolError
    episode_finished = EpisodeFinished


class ARXRobot(RobotBase):
    """One physical working arm with synchronized public RGB and proprioception."""

    CAMERAS = tuple(CAMERAS)
    IMAGE_ARTIFACTS = {(camera, "high"): camera for camera in CAMERAS}
    ABSENT_MEMBERS = frozenset({"done", "world_map", "artifact"})
    RESULT_TYPES = (State, ArmState, Action)
    SUMMARY_KEYS = ("status", "observation_id", "settled", "message")

    def __init__(self, backend: ReviewBackend, *, instruction: str):
        super().__init__(backend)
        self._backend = backend
        self._instruction = instruction

    @property
    def task(self) -> str:
        """The registered task instruction."""
        return self._instruction

    @property
    def done(self):
        raise AttributeError("This station has independent post-run scoring.")

    def world_map(self, *args, **kwargs):
        raise AttributeError("The review host supplies RGB without depth.")

    def _state_from_envelope(self, envelope: dict) -> State:
        return envelope["state"]

    def _summary_dict(self) -> dict:
        state = self._backend.current
        return asdict(state) if state is not None else {"observation_required": True}

    def state(self) -> State:
        """Capture fresh RGB and measured state. A rejected motion requires a new capture."""
        return super().state()

    def image(self, camera: str):
        """Read RGB pixels for overview, left_wrist, or right_wrist from the latest snapshot."""
        return super().image(camera)

    def move_to(self, position, *, quaternion_wxyz=None, note: str) -> Action:
        """Request a TCP position in metres in the working arm's base frame.

        Omitting quaternion_wxyz holds the measured orientation. Describe observed clearance
        or intended contact in note. This host performs its native checks before execution.
        """
        target = {"position": vector([float(x) for x in position], 3), "frame": self._backend.frame}
        if quaternion_wxyz is not None:
            target["quaternion_wxyz"] = vector([float(x) for x in quaternion_wxyz], 4)
        elif self._backend.current is not None:
            target["quaternion_wxyz"] = list(self._backend.current.working.tcp_quaternion_wxyz)
        return self._stateful("cap_move_to_pose", {"target_pose": target, "note": note}, _as_action)

    def set_gripper(self, opening: float, *, note: str) -> Action:
        """Request normalized opening (0 closed, 1 open) within the observed next-opening bounds."""
        return self._stateful("cap_set_gripper", {
            "position": vector([float(opening)], 1)[0], "note": note,
        }, _as_action)


def _as_action(payload: dict) -> Action:
    return Action(payload["status"], payload.get("message"), payload.get("settled"),
                  payload.get("observation_id"), payload.get("receipt"))


class RealCellToolkit(ArmToolkit):
    def get_tools_spec(self):
        python, finish = super().get_tools_spec()
        python["description"] = (
            "Execute a persistent Python Cell with robo, np, math and time. "
            "Returns measured feedback and images requested by robo.show or display."
        )
        finish["description"] = (
            "End the episode with the model's assessment after checking the observed physical result "
            "or determining that progress has stopped."
        )
        return [python, finish]

    def _finish(self, args):
        if self.finish is not None:
            return ArmResult({"ok": True, **self.finish})
        result = super()._finish(args)
        self.robo._backend.stop("agent_finish")
        return result
