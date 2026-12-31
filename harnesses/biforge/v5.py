"""Export the five-task simulation inputs or exercise their RGB adapter without actuating."""
import argparse
import json
from pathlib import Path
from threading import Event
from time import monotonic, perf_counter

from simpleharness.adapters.llm4robot import policy, r5, r5_links, r5_workspace
from simpleharness.core.episode import loop, plain
from simpleharness.core.skills import digest, MODES
from simpleharness.core.worker import cell_source
from .controller import Controller, GOAL_CHECK
from .linux_cell import spawn_linux
from .paired import readback
from .runner import png, Planner
from simpleharness.perception.inspection import LOOK_GUIDE
from .v5_profile import TASKS, V5_TASKS, reference, condition, simulation_inputs, sim_flags
from .v5_station import StationWorld, Snapshot, proposal
from .worker import program

FIRST = {"L1-04":"left", "L2-01":"right", "L2-02":"right", "L3-02":"right", "L3-03":"left"}


def write(path, obj):
    path.write_text(json.dumps(plain(obj), ensure_ascii=False, indent=2, allow_nan=False)+"\n")


def export(ref, task, mode, out, archive=None):
    skill, identity = condition(ref, task, mode, archive)
    cfg = ref["config"]
    prompt, script = simulation_inputs(skill, cfg)
    compile(script, "<simulation>", "exec")
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    (out/"simulation.txt").write_text(prompt)
    (out/"simulation.py").write_text(script)
    cases = []
    for seed in cfg["layout_sequence"]:
        row = ref["cases"][f"{task}-{seed}"]
        if mode == "root":
            flags = dict(cfg["common"], R5_DEV_SEED=str(seed), R5_PROC_ID=identity["reference_key"],
                         R5_EVOLVE_ARM=row["group"], SH_SKILL_MODE="executable",
                         R5_CONTACT_PROFILE="grip_v1" if task=="L3-02" else "stock",
                         R5_NUT_START="one_turn" if task=="L3-02" else "original")
        else:
            flags = sim_flags(ref, task, seed, mode)
        cases.append(dict(seed=seed, flags=flags, reference_pose_sha256=row["reference_scene"]["pose"]))
    meta = dict(task=task, instruction=ref["tasks"][task], service=cfg["service"], cases=cases,
                reference_suite="V5 Fast" if task in V5_TASKS else "AH120 aligned3",
                reference_metric=cfg["score"] if task in V5_TASKS else "physical_completion_v1",
                sync=task=="L3-03", goal_check=ref["goal_check"], **identity)
    write(out/"simulation.json", meta)
    return skill, meta


class Preview(Controller):
    """Only emit review candidates. Even a custom Cell cannot reach the robot transport."""
    def __init__(self, snapshot, world, task, out, cfg):
        snapshot.max_actions = int(cfg["common"]["R5_MAX_DECISIONS"])
        snapshot.deadline = monotonic()+int(cfg["common"]["R5_POLICY_SECONDS"])
        snapshot.stopped = Event()
        super().__init__(snapshot, out, world=world)
        self.task, self.sync = task, task == "L3-03"
        self.geometry = json.loads((r5.R5_DIR/"r5_hand.json").read_bytes())
        self.geometry["body"] = self.body
        self.candidates = []

    def state(self):
        if not self.snapshots:
            return super().state()
        return self.view()

    def view(self):
        state = super().view()
        for arm, measured in state["opening"].items():
            opening, command = readback(measured, state[arm]["command"], list(state["next_opening_bounds"][arm]))
            state["opening"][arm] = opening
            state[arm]["command"] = command
        state.update(sync_available=self.sync, motion_arm=None, preview_only=True)
        return state

    def enrich(self, packet, deadline):
        super().enrich(packet, deadline)
        packet.update(sync_available=self.sync, active_arm=None, preview_only=True)

    def dispatch(self, op, args):
        if op in ("state", "image", "look", "constraint_event"):
            return super().dispatch(op, args)
        if op not in ("move", "sync", "gripper") or len(self.candidates) >= self.client.max_actions:
            raise ValueError("Unsupported operation or preview limit")
        state = self.view()
        row = proposal(self.world, state, self.task, op, args)
        check = None
        if op != "gripper":
            targets, check = policy.prepare(self.geometry, state, op, args, self.sync)
            if check["passed"]:
                check["path"] = policy.preview_path(self.body, self.geometry, state, targets, op, args)
        row.update(precheck=check, virtual_request=args, operation=op)
        self.candidates.append(plain(row))
        self.log(row, "candidates")
        return dict(ok=False, reached=False, status="preview_only", steps_used=0,
                    command_s=0., remaining_s=max(0., self.client.deadline-monotonic()),
                    message="No motion was dispatched. This snapshot is unchanged.", precheck=check,
                    tracking=None, grip=state["grip"], pair_error=None, stopped="preview_only")


def fixture(task):
    arm = FIRST[task]
    op = ("robo.sync(p.left,p.right)" if task=="L3-03" else f"robo.move('{arm}',*p.{arm})")
    return ("s=robo.state()\np=robo.pair()\n"
            "assert all(robo.observe(k).rgb.ndim == 3 for k in s['cameras'])\n"
            "assert not hasattr(robo.observe(), 'depth')\n"
            "robo.look('overview',crop=(0,0,8,8))\n"
            f"t={op}\nassert not t.ok and t.steps_used==0\nprint(t.status)\n# END_CELL")


def preview(ref, task, skill, out, snap, world, *, model=False, model_timeout=None):
    cfg = ref["config"]
    limits, service = cfg["common"], cfg["service"]
    ctrl = Preview(snap, world, task, out, cfg)
    script = program(True, skill, preview_sync=ctrl.sync)
    api = """Read-only preview of the physical ARX5 using the R5 simulation world convention.
Reply with one plain Python Cell ending with # END_CELL, or FINISH. Use np, math, robo and memory.
Only one snapshot is available. No motion is dispatched. Preview one proposal and stop.
robo.state() returns tcp[arm] with xyz in world metres and quat_wxyz, joints_rad, opening
and next_opening_bounds. TCP is virtual, +X forward, Y closing. Task left is overview right,
task right is overview left. Wrist names follow task arms. Do not mirror coordinates.
robo.move(arm,xyz,quat=None) previews an absolute pose, keeping orientation if omitted.
robo.gripper(arm,opening) previews a normalized command (0 closed, 1 open). Neither moves hardware.
robo.observe(camera).rgb is uint8 HxWx3. No depth, contact measurement or object tracking.
Use native_hw and camera_order. No execution of carry, release or regrasp. Do not assume arrival.
All Stage I geometry and limits refer to the simulator and cannot certify hardware clearance.
""" + LOOK_GUIDE + r5_links.GUIDE + r5_workspace.GUIDE.partition("robo.dual(")[0]
    if ctrl.sync:
        api += "robo.sync((left_xyz,left_quat),(right_xyz,right_quat)) previews one paired request."
    else:
        api += "No sync or dual command."
    if GOAL_CHECK != ref["goal_check"]:
        raise ValueError("Goal check differs from simulation")
    caps = dict(arms=["left","right"], depth=False, sync=ctrl.sync, look=True, grip_measured=False,
                feedback_resolution="preview_only", motion_enabled=False)
    planner = None
    model_s = None
    started = perf_counter()
    def reply(packet, frames, end):
        nonlocal planner, model_s
        base = packet.pop("api","")
        if packet["turn"] == 2:
            if not model and (packet["output"].strip() != "preview_only" or len(frames)!=4):
                raise RuntimeError(f"Unexpected Cell output: {packet['output']}")
            return "FINISH"
        effective = skill.prompt(base) if skill else base
        (out/"rgb.txt").write_text(effective)
        write(out/"planner_input.json", packet)
        images = [png(data) for data in frames]
        if len(images)!=3:
            raise ValueError("Three images required")
        for name,data in zip(packet["camera_order"],images,strict=True):
            (out/f"planner-{name}.png").write_bytes(data)
        if model:
            import os
            planner = Planner(effective,out/"workspace",service["model"],os.environ.copy(),
                              effort=service["reasoning_effort"],fast=True)
            model_start = perf_counter()
            deadline = monotonic()+end-perf_counter()
            if model_timeout is not None:
                deadline = min(deadline, monotonic()+model_timeout)
            try:
                text = "".join(planner((json.dumps(packet),images),snap.stopped,deadline)).strip()
            finally:
                model_s = perf_counter()-model_start
                write(out/"turn-001.json", dict(turn=packet["turn"], service=service,
                      model_request_wall_s=model_s, token_usage=planner.usage, service_tier=planner.service_tier))
            if text.startswith("```") and text.endswith("```"):
                text = text.partition("\n")[2][:-3]
            code = cell_source(text).strip()
            if not code:
                raise ValueError("Empty preview")
        else:
            code = fixture(task)
        (out/"cell.py").write_text(code+"\n")
        return code
    try:
        result = loop(ctrl,"llm4robot",ref["tasks"][task],reply,ctrl.log,script,api,
                      int(limits["R5_POLICY_TURNS"]),int(limits["R5_POLICY_SECONDS"]),caps,
                      "no_dispatch",spawn=spawn_linux)
    finally:
        if planner:
            planner.close()
    if not model and (len(ctrl.candidates)!=1 or result["reason"]!="finish"):
        raise RuntimeError("Incomplete fixture")
    if (result["core_sha256"]!=ref["source"]["core_sha256"]
            or result["adapter_sha256"]!=ref["source"]["adapter_sha256"]):
        raise RuntimeError("Wrong simulation core")
    warnings = sorted({warning for row in ctrl.candidates
                       for warning in (row["precheck"] or {}).get("path", {}).get("warnings", [])})
    result.update(service=service, policy_wall_s=perf_counter()-started, model_request_wall_s=model_s,
                  path_warnings=warnings, geometry_verified=False, task=task, source=snap.source, observation_id=snap.current.observation_id,
                  planner="codex" if model else "fixture", model_calls=int(model),
                  service_tier=planner.service_tier if planner else None,
                  candidate_count=len(ctrl.candidates), dispatched_actions=0,
                  observer_success=None, native_success=None, physical_completion=None,
                  guide_sha256=digest((out/"rgb.txt").read_text()), skill=bool(skill),
                  token_usage=planner.usage if planner else None)
    write(out/"result.json",result)
    return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task", choices=(*TASKS,"all"), default="all")
    p.add_argument("--condition", choices=(*MODES,"root"), default="none")
    p.add_argument("--archive", type=Path)
    p.add_argument("--station", type=Path)
    src = p.add_mutually_exclusive_group()
    src.add_argument("--packet", type=Path, help="Recorded review_packet.json with corresponding JPEGs")
    src.add_argument("--socket", type=Path, help="Between episodes only. Read one new paired observation.")
    p.add_argument("--model", action="store_true", help="Send one RGB snapshot to Codex for a proposal only")
    p.add_argument("--output", required=True, type=Path)
    args = p.parse_args(argv)
    if (args.packet or args.socket) and not args.station:
        p.error("Specify the station root to validate tool and base transforms")
    if args.model and (args.task=="all" or not (args.packet or args.socket)):
        p.error("Model preview needs one task and a snapshot source")
    tasks = TASKS if args.task=="all" else (args.task,)
    if args.condition=="root" and args.task not in V5_TASKS:
        p.error("Choose a registered V5 task for an archived root")
    ref = reference()
    out = args.output
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    runs = {}
    snap = None
    if args.packet or args.socket:
        world = StationWorld(args.station)
        write(out/"transforms.json",world.evidence)
        snap = Snapshot(packet=args.packet, socket=args.socket)
    for task in tasks:
        skill, meta = export(ref, task, args.condition, out/task, args.archive)
        row = dict(suite=meta["reference_suite"], metric=meta["reference_metric"], cases=len(meta["cases"]),
                   matches_root=meta["matches_archived_simulation_root"])
        if snap:
            result = preview(ref,task,skill,out/task,snap,world,model=args.model)
            row.update(candidates=result["candidate_count"],dispatched_actions=result["dispatched_actions"],
                       path_warnings=result["path_warnings"])
        runs[task]=row
    write(out/"summary.json",dict(source=ref["source"],tasks=runs,service=ref["config"]["service"],
          condition=args.condition,mode=snap.source if snap else "export",model_calls=int(args.model),
          evaluation_layouts=ref["config"]["layout_sequence"], physical_completion=None))
    print(json.dumps(runs,ensure_ascii=False))


if __name__ == "__main__":
    main()
