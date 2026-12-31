"""One attended BiForge episode. No hardware initialization or direct SDK access."""
import argparse
from base64 import b64decode
from functools import partial
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import select
import sys
from time import monotonic, perf_counter

from PIL import Image
from aspire_review import ARM_FRAMES
from simpleharness.adapters.llm4robot import (r5_constraint, r5_links, r5_pinch, r5_posture,
                                             r5_regrasp, r5_turn, r5_workspace)
from simpleharness.core.codex_stream import CodexPlanner
from simpleharness.core.episode import loop
from simpleharness.core.skills import MODES, digest, load_skill
from simpleharness.core.worker import cell_source
from simpleharness.perception.inspection import LOOK_GUIDE

from .client import BiForgeClient
from .controller import Controller, World
from .verify import FAST, verify
from .worker import program, spawn

PROFILE = json.loads((FAST / "config.json").read_bytes())
SERVICE = PROFILE["service"]
SETTINGS = PROFILE["common"]
TURNS = int(SETTINGS["R5_POLICY_TURNS"])
BUDGET = int(SETTINGS["R5_POLICY_SECONDS"])
ACTIONS = int(SETTINGS["R5_MAX_DECISIONS"])


def guide(task, calibrated):
    text = f"""
Control an attended physical ARX5. Reply ONLY with one plain Python Cell per turn.
End each Cell with # END_CELL on its own line. Reply FINISH alone to stop.
Variables persist. np, math, robo and memory (transitions) are available. Print useful results.
Up to {TURNS} Cells, {ACTIONS} submitted actions, {BUDGET} wall seconds including review.
Use one reviewed action at a time. Check t.ok and reobserve actual object movement.
robo.state() returns the latest confirmed observation. tcp[arm] contains xyz, quat_wxyz and
frame. joints_rad, opening, next_opening_bounds are keyed by arm. Only active_arm may move.
robo.move(arm,xyz,quat=None) takes an absolute TCP pose in metres and WXYZ orientation
(omit to keep orientation). robo.gripper(arm,opening) takes 0 closed to 1 open within bounds.
Both return t with .ok, .status, .steps_used, .message, .command_s and .remaining_s.
Settling does not establish contact. No measured jaw gap in metres. Verify support visually.
robo.observe(camera).rgb is native uint8 HxWx3 for this observation ID. Images arrive in
camera_order each turn. Use native_hw for pixel bounds. No depth, pixel_to_3d, locate,
tracking, sync, simultaneous dual, carry or release API. Never infer depth calibration.
Use robo.axes(q) and robo.orient(forward,closing) for orientation math. Stop if uncertain.
""" + LOOK_GUIDE
    if calibrated:
        text += ("Use the measured common world frame. R5 geometry tools give estimates only. "
                 "Check real limits, clearance and support independently.\n")
        text += r5_links.GUIDE + r5_workspace.GUIDE.partition("robo.dual(")[0]
        text += r5_constraint.GUIDE + r5_turn.GUIDE + r5_posture.GUIDE + r5_pinch.GUIDE + r5_regrasp.GUIDE
    else:
        text += ("Each TCP pose is in its OWN arm base. Do not combine the two frames or assume "
                 "simulation geometry. Paired geometry previews and constrained turns unavailable.\n")
    if task in BiForgeClient.attended_handoffs:
        first, second = BiForgeClient.attended_handoffs[task]
        text += (f"Once {first} has completed its phase and is stationary with stable support, reply "
                 f"HANDOFF alone to request an operator switch to {second}. This is one-way. "
                 "Check the new observation and active_arm before continuing. No object assistance.\n")
    return text


def png(payload):
    buf = BytesIO()
    with Image.open(BytesIO(b64decode(payload))) as image:
        image.save(buf, "PNG", compress_level=1)
    return buf.getvalue()


class Planner(CodexPlanner):
    usage = None

    def _receive(self):
        msg = super()._receive()
        if msg.get("method") == "thread/tokenUsage/updated":
            params = msg.get("params") or {}
            if params.get("threadId") == getattr(self, "tid", None):
                total = (params.get("tokenUsage") or {}).get("total") or {}
                self.usage = {k: v for k, v in total.items() if type(v) is int}
        return msg


def ask(client, prompt):
    print(prompt, flush=True)
    if not select.select([sys.stdin], [], [], max(0, client.deadline-monotonic()))[0]:
        client.stop("timeout")
        raise TimeoutError("Review timed out")
    line = sys.stdin.readline().strip()
    if not line or line.lower() in ("no", "stop", "reject"):
        client.stop("operator_declined")
        raise PermissionError("Operator declined")
    return line


def run(args):
    baseline = verify()
    skill = load_skill(args.task, args.skill_mode)
    calibration = args.world_calibration.read_bytes() if args.world_calibration else None
    world = World(json.loads(calibration)) if calibration is not None else None
    script = program(world is not None, skill)
    client = BiForgeClient(args.socket, task=args.task, arm=args.arm, motion=args.enable_motion,
                           max_actions=ACTIONS)
    out = args.output.resolve()
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    started = perf_counter()
    client.deadline = monotonic()+BUDGET

    def review(obs, tool, arguments):
        request = dict(arm=client.arm, frame=client.frame, observation_id=obs.observation_id,
                       tool=tool, arguments=arguments, snapshot=str(out / ctrl.snapshot))
        ctrl.log(request, "reviews")
        note = ask(client, json.dumps(request) + "\nInspect live scene and target. Enter clearance/"
                   "contact note to approve this action only. Blank or STOP cancels.")
        ctrl.log(dict(observation_id=obs.observation_id, operator_note=note), "reviews")
        return note

    ctrl = Controller(client, out, world=world, review=review, confirmed_frame=args.confirm_frame)
    caps = dict(arms=["left", "right"], depth=False, sync=False, look=True, grip_measured=False,
                feedback_resolution="reviewed_command", stage_i_geometry=world is not None,
                frame="world" if world else "per_arm_base", attended=True)
    instruction = client.tasks[args.task]
    base = guide(client.task, world is not None)
    if calibration is not None:
        (out / "world-calibration.json").write_bytes(calibration)
    metadata = dict(runtime="biforge", platform="arx5-review-v2", task=args.task,
                    instruction=instruction, initial_arm=args.arm, skill=skill is not None,
                    skill_mode=args.skill_mode, task_skill=skill.receipt() if skill else None,
                    requested_service=SERVICE, reference=baseline, policy_turns=TURNS,
                    policy_budget_s=BUDGET, max_decisions=ACTIONS, worker_image=args.worker_image,
                    worker_sha256=digest(script), capabilities=caps, zero_shot=skill is None,
                    real_adapter_sha256=sha256(b"\0".join(
                        p.read_bytes() for p in sorted(Path(__file__).parent.glob("*.py")))).hexdigest())
    (out / "settings.json").write_text(json.dumps(metadata, indent=2)+"\n")
    planner = None
    turns = 0
    effective = None

    def reply(packet, frames, end):
        nonlocal planner, turns, effective
        api = packet.pop("api", "")
        if api:
            effective = skill.prompt(api) if skill else api
            (out / "prompt.txt").write_text(effective)
            planner = Planner(effective, out / "workspace", SERVICE["model"], os.environ.copy(),
                              binary=args.codex_bin, effort=SERVICE["reasoning_effort"], fast=True)
        turns = packet["turn"]
        ctrl.log(dict(observation=packet, snapshot=ctrl.snapshot))
        images = [png(data) for data in frames]
        for i, data in enumerate(images):
            (out / ctrl.snapshot / f"planner-{i}.png").write_bytes(data)
        stream = planner((json.dumps(packet), images), client.stopped,
                         min(client.deadline, monotonic()+end-perf_counter()))
        text = "".join(stream).strip()
        if text.startswith("```") and text.endswith("```"):
            text = text.partition("\n")[2][:-3]
        code = cell_source(text).strip()
        if not code:
            raise RuntimeError("Empty Cell")
        ctrl.log(dict(turn=turns, code=code, elapsed_s=perf_counter()-started,
                      token_usage=planner.usage), "turns")
        if code == "HANDOFF":
            phases = client.attended_handoffs.get(client.task)
            if not phases or client.arm != phases[0]:
                raise PermissionError("No phase change available")
            expected = ARM_FRAMES[phases[1]]
            confirmation = ask(client, f"Verify both arms stationary, support and clearance. "
                               f"On the host enter confirm-biforge-handoff, then type {expected} here.")
            client.accept_handoff(confirmation)
            ctrl.log(dict(handoff=client.arm, frame=client.frame, step=client.attempts))
            return "pass"
        return code

    summary = {}
    try:
        summary = loop(ctrl, "llm4robot", instruction, reply, ctrl.log, script, base, TURNS, BUDGET,
                       caps, "arx5-review-v2", spawn=partial(spawn, image=args.worker_image),
                       hard_deadline=started+BUDGET)
    except BaseException as exc:
        client.stop("interrupted" if isinstance(exc, KeyboardInterrupt) else "error")
        summary.update(error=type(exc).__name__)
        raise
    finally:
        if planner:
            planner.close()
        reason = client.stop_reason or summary.get("reason")
        if client.attempts >= ACTIONS and not client.stop_reason:
            reason = "action_budget"
        summary.update(metadata)
        summary.update(guide_sha256=digest(effective) if effective else None, model_turns=turns,
                       stop_reason=reason, actions=client.attempts, final_arm=client.arm,
                       service_tier=planner.service_tier if planner else None,
                       token_usage=planner.usage if planner else None, elapsed_s=perf_counter()-started,
                       observer_success="pending", instruction_compliance=None, native_success=None)
        (out / "result.json").write_text(json.dumps(summary, indent=2)+"\n")
    return summary


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--socket", type=Path, required=True)
    p.add_argument("--task", choices=sorted(BiForgeClient.tasks), required=True)
    p.add_argument("--arm", choices=ARM_FRAMES, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--skill-mode", choices=MODES, default="none")
    p.add_argument("--world-calibration", type=Path)
    p.add_argument("--worker-image", required=True, help="Immutable local Docker image ID")
    p.add_argument("--codex-bin", default="codex")
    p.add_argument("--enable-motion", action="store_true")
    p.add_argument("--confirm-frame", choices=ARM_FRAMES.values())
    args = p.parse_args(argv)
    if not args.enable_motion or not sys.stdin.isatty() or args.confirm_frame != ARM_FRAMES[args.arm]:
        p.error("Requires attended terminal, --enable-motion and matching --confirm-frame. "
                "For read-only use 'python -m harnesses preflight biforge ...'.")
    result = run(args)
    print(json.dumps(dict(output=str(args.output), stop_reason=result["stop_reason"])))
    return 0 if result["stop_reason"] == "finish" else 1
