"""Shared client for the attended ARX R5 review socket."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from io import BytesIO
import json
import math
from pathlib import Path
from threading import Event
from time import monotonic

from PIL import Image

from aspire_review import ARM_FRAMES, CAMERAS, MOTION_WIRE_PREFIX, vector
from tools.aspire_system2_mcp import TASK_INSTRUCTIONS, TASK_REQUIRED_ARM, host_call, valid_observation
from workbench_arms import ARM_CHANNELS


@dataclass(frozen=True)
class ArmState:
    channel: str
    frame: str
    tcp_position_m: tuple[float, ...]
    tcp_quaternion_wxyz: tuple[float, ...]
    joints_deg: tuple[float, ...]
    gripper_measured_normalized: float
    gripper_command_normalized: float
    gripper_next_opening_bounds: tuple[float, ...]


@dataclass(frozen=True)
class State:
    """Public robot feedback captured with the RGB frames."""

    observation_id: str
    timestamp_s: float
    motion_arm: str
    left: ArmState
    right: ArmState

    @property
    def working(self) -> ArmState:
        """Measured state of the one arm selected by the review host."""
        return self.left if self.motion_arm == "left" else self.right


@dataclass(frozen=True)
class Action:
    """Native review status. Check the images separately for object motion."""

    status: str
    message: str | None
    settled: bool | None
    observation_id: str | None
    receipt: dict | None


def _arm_state(data: dict) -> ArmState:
    return ArmState(
        channel=data["channel"],
        frame=data["frame"],
        tcp_position_m=tuple(vector(data["tcp_position_m"], 3)),
        tcp_quaternion_wxyz=tuple(vector(data["tcp_quaternion_wxyz"], 4)),
        joints_deg=tuple(vector(data["joints_deg"], 6)),
        gripper_measured_normalized=vector([data["gripper_measured_normalized"]], 1)[0],
        gripper_command_normalized=vector([data["gripper_command_normalized"]], 1)[0],
        gripper_next_opening_bounds=tuple(vector(data["gripper_next_opening_bounds"], 2)),
    )


class ObservationError(RuntimeError):
    def __init__(self, tool, message):
        super().__init__(message)


class ReviewClient:
    """Send the existing host's reviewed requests and retain a matched RGB snapshot."""

    tool_error = ObservationError
    episode_finished = RuntimeError
    tasks = TASK_INSTRUCTIONS
    attended_handoffs = ()

    def __init__(self, socket: Path, *, task: str, arm: str, motion: bool = False, max_actions: int = 0):
        if task not in self.tasks or arm not in ARM_CHANNELS:
            raise ValueError("Unknown station task or physical arm.")
        if type(motion) is not bool or type(max_actions) is not int or max_actions < 0:
            raise ValueError("Expected explicit motion mode and an integer action budget.")
        if motion and task == "L2-01" and task not in self.attended_handoffs:
            raise ValueError("L2-01 requires the attended ASPIRE handoff workflow.")
        if motion and max_actions == 0:
            raise ValueError("An enabled session needs a positive action budget.")
        self.socket = socket
        self.arm = arm
        self.frame = ARM_FRAMES[arm]
        self.motion = motion
        self.max_actions = max_actions
        self.deadline: float | None = None
        self.attempts = 0
        self.stopped = Event()
        self.in_flight = Event()
        self.stop_reason: str | None = None
        self.current: State | None = None
        self.last_confirmed: State | None = None
        self.frames: dict[str, bytes] = {}
        capabilities = host_call(self.socket, "capabilities", {})
        if (not isinstance(capabilities, dict) or capabilities.get("ok") is not True
                or capabilities.get("protocol") != 2):
            raise RuntimeError("Connect an active protocol-v2 ARX review socket.")
        if (capabilities.get("motion_arm") != arm or capabilities.get("motion_frame") != self.frame
                or TASK_REQUIRED_ARM.get(task, arm) != arm):
            raise RuntimeError(f"Host and task must select physical {arm} in {self.frame}.")
        if motion and capabilities.get("motion_enabled") is not True:
            raise RuntimeError("The existing review host has not enabled motion.")
        if motion and task in self.attended_handoffs:
            if (capabilities.get("biforge_handoff") != task
                    or capabilities.get("biforge_switched") is not False
                    or self.attended_handoffs[task][0] != arm):
                raise RuntimeError("Start the matching attended BiForge phase on the host.")
        elif motion and capabilities.get("biforge_handoff"):
            raise RuntimeError("Host is reserved for a different BiForge phase.")
        self.capabilities = capabilities
        self.motion_enabled_on_host = capabilities.get("motion_enabled") is True

    def _capture(self, observation: dict) -> State:
        if not valid_observation(observation) or observation.get("camera_mode") != "rgb":
            raise ValueError("Expected public RGB feedback with both native arm identities.")
        observation_id = observation["observation_id"]
        if not isinstance(observation_id, str) or not observation_id:
            raise ValueError("Missing native observation ID.")
        if self.last_confirmed is not None and observation_id == self.last_confirmed.observation_id:
            raise ValueError("The host reused a confirmed observation ID.")
        state = State(
            observation_id=observation_id,
            timestamp_s=vector([observation["timestamp_s"]], 1)[0],
            motion_arm=self.arm,
            left=_arm_state(observation["state"]["left"]),
            right=_arm_state(observation["state"]["right"]),
        )
        frames = {}
        for camera in CAMERAS:
            with Image.open(observation["images"][camera]) as jpeg:
                if jpeg.format != "JPEG":
                    raise ValueError(f"Expected a JPEG from {camera}.")
                buffer = BytesIO()
                jpeg.convert("RGB").save(buffer, format="PNG")
                frames[camera] = buffer.getvalue()
        self.current = self.last_confirmed = state
        self.frames = frames
        return state

    def observe(self) -> State:
        self.current = None
        data = host_call(self.socket, "observe", {})
        if not isinstance(data, dict) or data.get("ok") is not True:
            raise self.tool_error("state", "The review host did not return a fresh observation.")
        try:
            return self._capture(data["observation"])
        except (KeyError, TypeError, ValueError, OSError) as exc:
            raise self.tool_error("state", f"Incomplete public observation ({type(exc).__name__}).") from None

    def stop(self, reason: str) -> None:
        if not self.stopped.is_set():
            self.stop_reason = reason
            self.stopped.set()

    def _action(self, tool: str, arguments: dict) -> tuple[State | None, dict]:
        if self.motion and (self.deadline is None or not math.isfinite(self.deadline)):
            self.stop("deadline_required")
        if self.deadline is not None and monotonic() >= self.deadline:
            self.stop("timeout")
        if self.stopped.is_set():
            raise self.episode_finished(self.stop_reason or "cancelled")
        if not self.motion:
            return None, {"status": "motion_disabled"}
        if self.attempts >= self.max_actions:
            return None, {"status": "action_budget"}
        if self.current is None:
            return None, {"status": "observation_required", "message": "Call robo.state() first."}
        note = arguments.get("note")
        if not isinstance(note, str) or not note.strip():
            raise ValueError("Describe observed clearance or intended contact in the motion note.")
        before = self.current
        self.current = None
        self.attempts += 1
        self.in_flight.set()
        try:
            data = host_call(self.socket, MOTION_WIRE_PREFIX + tool, {
                **arguments, "arm": self.arm, "observation_id": before.observation_id,
            })
        except Exception:
            self.stop("outcome_unknown")
            raise
        finally:
            self.in_flight.clear()
        if isinstance(data, dict):
            status = data.get("status")
            if data.get("ok") is False and status in ("rejected", "not_dispatched"):
                return None, {"status": status, "message": data.get("message")}
            if data.get("ok") is False and status == "fault_hold":
                self.stop(status)
                return None, {"status": status, "message": data.get("message")}
            if data.get("ok") is True and status in ("review_completed", "correction_required"):
                try:
                    receipt = data["receipt"]
                    settled = receipt["settle"]["settled"]
                    observation = data["observation"]
                    if (receipt["arm"] != self.arm or receipt["frame"] != self.frame
                            or receipt["channel"] != ARM_CHANNELS[self.arm]
                            or settled is not (status == "review_completed")):
                        raise ValueError("Inconsistent review receipt.")
                    state = self._capture(observation)
                    return state, {"status": status, "receipt": receipt, "settled": settled,
                                   "observation_id": state.observation_id}
                except (KeyError, TypeError, ValueError, OSError):
                    pass
        self.stop("outcome_unknown")
        return None, {"status": "outcome_unknown", "message": "Inspect the review host before moving again."}

    def execute_tool(self, name: str, arguments: dict):
        if name == "view_env_state":
            if arguments != {"step": -1}:
                raise ValueError("Only the current live observation is available.")
            return {"state": self.observe(), "log": {"result": {}}}
        if name not in ("cap_move_to_pose", "cap_set_gripper"):
            raise ValueError(f"Unsupported real-robot tool {name!r}.")
        state, result = self._action(name, arguments)
        return {"state": state, "log": {"result": result}} if state is not None else result

    def artifact(self, name: str, step: int = -1) -> bytes:
        if step != -1 or self.current is None or name not in self.frames:
            raise self.tool_error("artifact", "Call robo.state() for a current RGB snapshot.")
        return self.frames[name]

    def save_snapshot(self, path: Path, *, confirmed: bool = False) -> list[Path]:
        state = self.last_confirmed if confirmed else self.current
        if state is None:
            return []
        path.mkdir()
        (path / "state.json").write_text(json.dumps(asdict(state), indent=2) + "\n")
        paths = []
        for camera, frame in self.frames.items():
            image = path / f"{camera}.png"
            image.write_bytes(frame)
            paths.append(image)
        return paths

    def solved(self) -> bool:
        return False  # The independent observer scores the episode after execution.

    def env_steps(self) -> None:
        return None

    def cancel(self) -> None:
        self.stop("cancelled")  # The review host still owns any in-flight motion and the hold.
