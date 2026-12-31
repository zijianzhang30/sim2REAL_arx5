"""V5 coordinate and observation bridge. No controller, SDK, enable or motion RPC."""
from hashlib import sha256
import json
import os
from pathlib import Path

import numpy as np
from aspire_review import ARM_FRAMES, public_observation
from workbench_arms import ARM_CHANNELS
from tools.aspire_system2_mcp import host_call
from simpleharness.adapters.llm4robot.r5_kinematics import matrix, quaternion
from ..cells import numbers
from ..review_client import ReviewClient
from .paired import check_observation, PROFILE

# The video-delivery task role, not the legacy profile or the overview side.
OVERVIEW = {"left": "right", "right": "left"}
BASE_ORIGIN = [-.06645039154237076, 1.5628988169384406, .89]
ROT = [[0, 1, 0], [-1, 0, 0], [0, 0, 1]]


def pose(xyz, wxyz):
    out = np.eye(4)
    out[:3, :3] = matrix(numbers(wxyz, 4))
    out[:3, 3] = numbers(xyz, 3)
    return out


def rigid(value):
    t = np.asarray(value)
    if (t.shape != (4, 4) or t.dtype.kind not in "fiu" or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-7, rtol=0)
            or abs(np.linalg.det(t[:3,:3])-1) > 1e-7):
        raise ValueError("Invalid station transform")
    return t.astype(float)


class StationWorld:
    """Virtual simulation control point. Frame convention does not certify finger geometry."""
    def __init__(self, root):
        self.files = {}
        def read(name):
            data = (root/name).read_bytes()
            self.files[name] = sha256(data).hexdigest()
            return json.loads(data)

        cal = read("calibration/arx_r5_real_station_20261208.json")
        conv = cal["conventions"]
        if (conv["workbench_api_arm_by_overview_side"] != OVERVIEW or conv["translation_unit"] != "m"
                or conv["can_channel_by_overview_side"] != {"left": "can0", "right": "can1"}
                or ARM_CHANNELS != {"left": "can1", "right": "can0"}):
            raise ValueError("Station role or channel mismatch")
        delta = rigid(cal["inter_base_transform"]["left_base_from_right_base"])
        expected = np.eye(4)
        expected[1, 3] = .47
        if not np.allclose(delta, expected, atol=1e-6, rtol=0):
            raise ValueError("This V5 setup expects the 470 mm parallel R5 pair")
        origin = np.eye(4)
        origin[:3, :3], origin[:3, 3] = ROT, BASE_ORIGIN
        self.transforms = {"right": origin, "left": origin @ delta}
        self.tool = {}
        virtual = np.eye(4)
        virtual[0, 3] = .14
        for profile, arm in OVERVIEW.items():
            cfg = read(f"r5_{profile}_image_grasp_20260927_profile.json")
            native = rigid(cfg["calibration"]["link6_from_tcp"])
            if not np.allclose(native, [[0,0,1,.08],[0,1,0,0],[-1,0,0,0],[0,0,0,1]], rtol=0, atol=1e-7):
                raise ValueError("Host TCP profile changed. Recheck both tool offsets.")
            self.tool[arm] = np.linalg.inv(native) @ virtual
        self.evidence = dict(files=self.files, world_from_base={k:v.tolist() for k,v in self.transforms.items()},
                             native_from_virtual={k:v.tolist() for k,v in self.tool.items()},
                             physical_geometry_verified=False, frame="video_20261015")

    def convert(self, arm, xyz, quat, *, to_base=False):
        t = pose(xyz, quat)
        base, tool = self.transforms[arm], self.tool[arm]
        out = np.linalg.inv(base) @ t @ np.linalg.inv(tool) if to_base else base @ t @ tool
        return out[:3, 3].tolist(), quaternion(out[:3, :3]).tolist()

    def target(self, state, arm, xyz, quat):
        # With a tool offset, even the XYZ conversion needs the desired orientation.
        if quat is None:
            quat = state["tcp"][arm]["quat_wxyz"]
        pos, q = self.convert(arm, xyz, quat, to_base=True)
        return dict(arm=arm, target_pose=dict(position=pos, quaternion_wxyz=q, frame=ARM_FRAMES[arm]))


class Snapshot(ReviewClient):
    """One immutable paired observation. Never inherit a motion-capable transport."""
    def __init__(self, *, packet=None, socket=None):
        if (packet is None) == (socket is None):
            raise ValueError("Choose one historical packet or live review socket")
        # Paired v3 snapshots have no active arm, including in the saved raw state.
        self.arm, self.frame, self.motion = None, None, False
        self.last_confirmed = self.current = None
        self.source = "archive" if packet else "live_v3"
        self.attempts = 0
        if packet:
            raw = json.loads(packet.read_bytes())
            if any(Path(v).name != f"{raw['observation']}_{k}.jpg" for k,v in raw["images"].items()):
                raise ValueError("Historical state and images do not share a capture ID")
            raw["images"] = {k:str(packet.parent/Path(v).name) for k,v in raw["images"].items()}
            obs = public_observation(raw)
        else:
            if (socket.parent.stat().st_mode & 0o077 or socket.parent.stat().st_uid != os.getuid()
                    or not socket.is_socket() or socket.is_symlink() or socket.stat().st_uid != os.getuid()):
                raise ValueError("Use a private local station socket")
            info = host_call(socket, "capabilities", {})
            if (info.get("ok") is not True or info.get("protocol") != 3 or info.get("motion_frames") != ARM_FRAMES
                    or info.get("motion_profile") != PROFILE):
                raise RuntimeError("Expected paired r5_bench_aligned_v2 host")
            reply = host_call(socket, "observe", {})
            if reply.get("ok") is not True or reply.get("observation_error"):
                raise RuntimeError("Fresh observation unavailable")
            obs = reply["observation"]
        check_observation(obs, None, set())
        self._capture(obs)

    def observe(self):
        return self.current

    def execute_tool(self, *args, **kwargs):
        raise PermissionError("V5 preview cannot execute a motion")


def proposal(world, state, task, op, args):
    if op == "sync":
        if task != "L3-03" or len(args) != 2 or any(not isinstance(a,list) or len(a) != 2 for a in args):
            raise ValueError("Only L3-03 can submit two poses as one synchronized request")
        rows = [world.target(state, arm, *goal) for arm,goal in zip(("left","right"), args, strict=True)]
    elif op == "move" and len(args) == 3:
        rows = [world.target(state, *args)]
    elif op == "gripper" and len(args) == 2:
        arm, opening = args
        lo, hi = state["next_opening_bounds"][arm]
        if not lo <= numbers([opening], 1)[0] <= hi:
            raise ValueError("Gripper proposal exceeds observed limits")
        rows = [dict(arm=arm, position=opening)]
    else:
        raise ValueError("Invalid V5 proposal")
    return dict(tool="v3.cap_set_gripper" if op == "gripper" else "v3.cap_move_to_pose",
                observation_id=state["observation_id"], targets=rows, dispatched=False)
