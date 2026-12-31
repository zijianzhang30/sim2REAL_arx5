"""Validate v3 request/feedback pairs offline. No connection to hardware."""
from pathlib import Path
import argparse
import json
from types import SimpleNamespace
import numpy as np

from aspire_review import ARM_FRAMES, CAMERAS
from workbench_arms import ARM_CHANNELS
from .paired import check_observation
from .v5_station import StationWorld, pose, proposal


# Structured rules from the paired Bench planning_rules.BY_TOOL contract.
# Do not infer non-dispatch from free text or accept legacy ambiguous failures.
_COMMON = {"invalid_action", "stale_observation"}
_RULES = {
    "v3.cap_move_to_pose": _COMMON | {
        "ik", "duration", "joint_step", "joint_margin", "joint_speed",
        "session_excursion", "joint_travel", "tracking_reserve", "sample_capacity",
        "sample_step", "minimum_step", "planning_drift", "path_timing",
    },
    "v3.cap_set_gripper": _COMMON | {"gripper_bounds", "gripper_travel"},
}


def planning_refusal(reply, tool):
    if (not isinstance(reply, dict)
            or set(reply) != {"ok", "status", "message", "dispatched", "planning_error"}
            or reply["ok"] is not False or reply["status"] != "rejected"
            or reply["dispatched"] is not False or not isinstance(reply["message"], str)):
        return None
    rule = reply["planning_error"]
    return rule if isinstance(rule, str) and rule in _RULES.get(tool, ()) else None


def require_images(obs):
    for camera, tag in CAMERAS.items():
        if Path(obs["images"][camera]).name != f'{obs["observation_id"]}_{tag}.jpg':
            raise ValueError("Wrong camera or stale image for v3 observation")


def validate_receipt(before, request, reply):
    """A hold at a target is not evidence of gripping or task success."""
    check_observation(before, None, set())
    require_images(before)
    if (not before["observation_id"].isdecimal() or request["observation_id"] != before["observation_id"]
            or not isinstance(request["note"], str) or not request["note"].strip()):
        raise ValueError("Unreviewed request or wrong observation")
    target, = request["targets"]
    arm = target["arm"]
    grip = "position" in target
    if arm not in ARM_CHANNELS or set(target) != {"arm", "position" if grip else "target_pose"}:
        raise ValueError("Expected one known arm and one target")
    if grip:
        lo, hi = before["state"][arm]["gripper_next_opening_bounds"]
        if type(target["position"]) not in (int,float) or not lo <= target["position"] <= hi:
            raise ValueError("Opening outside current bounds")
    else:
        t = target["target_pose"]
        if t["frame"] != ARM_FRAMES[arm] or abs(np.linalg.norm(t["quaternion_wxyz"])-1) > 1e-4:
            raise ValueError("Wrong target frame or orientation")
        pose(t["position"], t["quaternion_wxyz"])
    if (reply.get("ok") is not True or reply.get("observation_error")
            or reply.get("status") not in ("review_completed","grasp_pending_verification","correction_required")):
        raise ValueError("Unknown outcome, do not retry")
    post = reply["observation"]
    check_observation(post, SimpleNamespace(timestamp_s=before["timestamp_s"]), {before["observation_id"]})
    require_images(post)
    for obs in (before, post):
        for side, channel in ARM_CHANNELS.items():
            if obs["state"][side]["channel"] != channel or obs["state"][side]["frame"] != ARM_FRAMES[side]:
                raise ValueError("Unexpected feedback channel or frame")
    arms = reply["receipt"]["arms"]
    if set(arms) != {arm}:
        raise ValueError("Receipt arm mismatch")
    receipt = arms[arm]
    settle = receipt["settle"]
    pending = reply["status"] == "grasp_pending_verification"
    if (receipt["frame"] != ARM_FRAMES[arm] or receipt["channel"] != ARM_CHANNELS[arm]
            or receipt["control_state"] != "holding"
            or settle["settled"] is not (reply["status"] == "review_completed")
            or pending != (settle.get("status") == "grasp_pending_verification")
            or pending and (not grip or settle.get("grasp_verified") is not False)):
        raise ValueError("Inconsistent v3 receipt")
    return dict(arm=arm, channel=receipt["channel"], operation="gripper" if grip else "move",
                status=reply["status"], settled=settle["settled"], grasp_verified=None,
                observation_id=post["observation_id"])


def replay(root, world):
    rows = []
    for path in sorted(root.rglob("*-reply.json")):
        stem = path.name.removesuffix("-reply.json")
        before = json.loads(path.with_name(stem+".json").read_bytes())["observation"]
        req = json.loads(path.with_name(stem+"-request.json").read_bytes())
        row = validate_receipt(before, req, json.loads(path.read_bytes()))
        arm = row["arm"]
        state = dict(observation_id=before["observation_id"], next_opening_bounds={
            arm:before["state"][arm]["gripper_next_opening_bounds"]})
        target, = req["targets"]
        if row["operation"] == "move":
            t = target["target_pose"]
            xyz, q = t["position"], t["quaternion_wxyz"]
            args = [arm, *world.convert(arm, xyz, q)]
            converted = proposal(world, state, "L1-04", "move", args)["targets"][0]["target_pose"]
            if not np.allclose(pose(xyz,q), pose(converted["position"],converted["quaternion_wxyz"]),
                               atol=1e-8, rtol=0):
                raise ValueError("Inconsistent TCP conversion")
        elif proposal(world, state, "L1-04", "gripper", [arm,target["position"]])["targets"] != req["targets"]:
            raise ValueError("Inconsistent opening")
        rows.append(dict(source=path.relative_to(root).as_posix(), **row))
    if not rows:
        raise ValueError("No receipt pairs found")
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--station", type=Path, required=True)
    p.add_argument("archives", type=Path, nargs="+")
    args = p.parse_args()
    world = StationWorld(args.station)
    print(json.dumps(dict(phase="archived_feedback_only", dispatched_actions=0,
                          archives={d.name:replay(d,world) for d in args.archives}), indent=2))
