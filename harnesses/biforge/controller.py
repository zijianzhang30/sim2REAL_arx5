"""ARX5 implementation of the shared-v1 episode controller interface."""
import json
from time import monotonic, perf_counter

import numpy as np
from aspire_review import CAMERAS

from simpleharness.adapters.llm4robot import policy, r5
from simpleharness.adapters.llm4robot.r5_kinematics import matrix, quaternion
from simpleharness.feedback import Feedback
from simpleharness.manipulation import Hand
from simpleharness.perception.inspection import CropQueue
from ..cells import numbers
from . import BiForge

GOAL_CHECK = (
    'Check every clause of the original instruction before FINISH. Track cumulative '
    'object motion separately from wrist motion using fresh measurements. Preserve '
    'direction across resets. Treat missing evidence as unknown. Verify that the '
    'workpiece is supported before releasing a contact. Plan both hands together '
    'before committing to a grasp. Budget actions and use short guarded loops.'
)


class World:
    """Optional measured pose of each base in the same metric frame."""
    def __init__(self, data):
        if data.get("r5_geometry_verified") is not True:
            raise ValueError("Verify R5 joint, TCP and gripper geometry before using Stage I")
        self.transforms = {}
        for side in ("left", "right"):
            t = np.asarray(data["world_from_base"][side])
            if (t.shape != (4, 4) or t.dtype.kind not in "fiu" or not np.isfinite(t).all()
                    or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8)
                    or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
                    or abs(np.linalg.det(t[:3, :3]) - 1) > 1e-6):
                raise ValueError(f"Invalid world_from_base transform for {side}")
            self.transforms[side] = t.astype(float)

    def convert(self, arm, xyz, quat, *, to_base=False):
        t = self.transforms[arm]
        r, p = t[:3, :3], t[:3, 3]
        if to_base:
            r, p = r.T, -r.T @ p
        position = r @ numbers(xyz, 3) + p
        orientation = None if quat is None else quaternion(r @ matrix(numbers(quat, 4))).tolist()
        return position.tolist(), orientation


class Controller(BiForge):
    append_crops = policy.R5.append_crops

    def __init__(self, client, output, *, world=None, **kwargs):
        super().__init__(client, **kwargs)
        self.source = self
        self.world = world
        self.cameras = list(CAMERAS)
        self.crops = CropQueue()
        self.feedback = Feedback()
        self.output = output
        self.snapshots = 0
        self.snapshot = None
        self.needs_observation = True
        self.body = json.loads((r5.R5_DIR / "r5_body.json").read_bytes()) if world else None

    @property
    def step(self):
        return self.client.attempts

    @property
    def over(self):
        if monotonic() >= self.client.deadline:
            self.client.stop("timeout")
        return self.client.stopped.is_set() or self.step >= self.client.max_actions

    def save(self):
        self.snapshots += 1
        self.snapshot = f"obs-{self.snapshots:04}"
        self.client.save_snapshot(self.output / self.snapshot)

    def state(self):
        self.client.observe()
        self.save()
        self.needs_observation = False
        return self.view()

    def view(self):
        obs = self.client.current
        if obs is None:
            raise ValueError("Wait for a new turn to get fresh observations")
        state = self.public_state(obs)
        hands = {}
        for arm, tcp in state["tcp"].items():
            if self.world:
                tcp["xyz"], tcp["quat_wxyz"] = self.world.convert(arm, tcp["xyz"], tcp["quat_wxyz"])
                tcp["frame"] = "world"
            command = getattr(obs, arm).gripper_command_normalized
            hands[arm] = Hand(tcp["xyz"], None, command <= .05, measured=False)
            state[arm] = dict(tcp, q=state["joints_rad"][arm], gap=None, command=command,
                              R=matrix(tcp["quat_wxyz"]).tolist())
        return dict(state, step=self.step, decisions=self.step, max_decisions=self.client.max_actions,
                    remaining=self.client.max_actions-self.step, **self.feedback.state(hands))

    def capture(self):
        self.sizes, images = r5.pictures(self, self.cameras)
        return images

    def enrich(self, packet, deadline):
        packet.update(native_hw=self.sizes, camera_order=self.cameras, sync_available=False,
                      seconds_left=packet["remaining_s"], goal_check=GOAL_CHECK,
                      active_arm=self.client.arm, tracking=None)
        if self.world:
            packet["robot_geometry"] = policy.describe_links(self.body, packet["state"])
            packet["shared_workspace"] = policy.shared_summary(packet["state"])

    def dispatch(self, op, args):
        if self.over:
            raise RuntimeError("Session ended")
        if op == "state":
            return self.view()
        if op == "look":
            def resolve(name):
                return self.image(name), dict(camera=name, step=self.step)
            return self.crops.request(resolve, *args)
        if op == "image":
            return self.image(*args)
        if op == "constraint_event" and self.world:
            return True
        if op not in ("move", "gripper"):
            raise ValueError(f"Unavailable ARX5 operation: {op}")
        before = self.client.current
        if before is None or self.needs_observation:
            raise ValueError("Reobserve on the next turn before moving")
        if not isinstance(args, list) or not args or args[0] != self.client.arm:
            raise ValueError("Only the current physical working arm may move")
        if op == "move" and self.world:
            arm, xyz, quat = args
            args = [arm, *self.world.convert(arm, xyz, quat, to_base=True)]
        start, count = perf_counter(), self.step
        result = super().dispatch(op, args)
        if self.client.current is not None:
            self.save()
        if not result["ok"]:
            self.needs_observation = True
            self.feedback.last_event = dict(step=self.step, signals={"motion": result["status"]})
        # The complete native receipt stays on the trusted side.
        self.log(dict(before=before.observation_id, physical_request=args, op=op,
                      frame=self.client.frame, result=result), "receipts")
        return dict(ok=result["ok"], reached=result["reached"], status=result["status"],
                    message=result.get("message") or "", steps_used=self.step-count,
                    command_s=perf_counter()-start, remaining_s=max(0, self.client.deadline-monotonic()),
                    grip={"left": "unknown", "right": "unknown"}, stopped=self.client.stop_reason,
                    observation_id=result.get("observation_id"))

    def log(self, row, stream="cells"):
        with (self.output / f"{stream}.jsonl").open("a") as f:
            print(json.dumps(policy.plain(row), ensure_ascii=False), file=f)
