"""Attended L1-04 V5 Base Harness. Default is a recorded, disabled startup check."""
import argparse
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
from threading import Event
from time import monotonic, perf_counter

from . import r5_capture, trial_return, v5, v5_rgbd
from .controller import GOAL_CHECK
from .cup_policy import PolicyEvidence, GUIDE as POLICY_GUIDE
from .ready_pose import require_current, start_check, verify_model
from .runner import guide, TURNS
from .v5_bridge import CupController, Feed, Halt, Peer, TASK, geometry
from .v5_station import StationWorld
from .v5_workbench import CAMERAS, VIDEO, PassiveSnapshot, passive, video_index


LIVE_TURNS = 120


def live_limits(config):
    return dict(config["common"], R5_POLICY_TURNS=str(LIVE_TURNS))


def confirm_hold(station, world, packet):
    """Read fresh workbench telemetry after review. Never update the target from it."""
    if StationWorld(station).files != world.files:
        raise Halt("Station calibration changed during the episode")
    live = r5_capture.state(station, world, include_command=True)
    for arm, sensor in live.items():
        old = packet["state"][arm]
        if (sensor["mode"] != "holding" or
                max(abs(x-y) for x,y in zip(sensor["joints"],old["joints_deg"],strict=True)) > .2 or
                abs(sensor["measured"]-old["gripper_measured_normalized"]) > .02):
            raise Halt(f"{arm}: hold or feedback changed during review")


def terminal_review(row, folder, timeout):
    if not sys.stdin.isatty() or timeout <= 0:
        raise Halt("Live review requires an attended terminal and a fresh observation")
    deadline = monotonic() + timeout

    def read_line():
        remaining = deadline - monotonic()
        if remaining <= 0 or not select.select([sys.stdin], [], [], remaining)[0]:
            raise Halt("Review expired：本条现场确认超时，动作未下发")
        line = sys.stdin.readline()
        if monotonic() >= deadline:
            raise Halt("Review expired：本条现场确认超时，动作未下发")
        if not line:
            raise Halt("Review declined：终端输入已关闭，动作未下发")
        return line.strip()

    print(json.dumps(row, ensure_ascii=True, allow_nan=False), flush=True)
    token = row["observation_id"]
    operation = row["operation"]
    print(f"本轮三路画面 {folder}", flush=True)
    if operation == "handoff":
        print("核对左杯已由桌面承托、左爪已松开并撤离、两臂静止，再切换到右臂。")
    else:
        print("核对手臂、基座坐标、整段净空、支撑、线缆和急停。")
    print(f"本条确认窗口约 {timeout:.0f} 秒。核对现场后输入下方编号，按回车再写核对记录；也可在编号后加空格，同一行写完。", flush=True)
    print(token, flush=True)
    fields = read_line().split(maxsplit=1)
    if not fields or fields[0] != token:
        raise Halt("Review declined：没有收到本条观测编号，动作未下发")
    if len(fields) == 1:
        print("编号已匹配。请写下你实际核对的现场情况并回车，或输入 STOP 取消。", flush=True)
        note = read_line()
    else:
        note = fields[1]
    if not note or note.isdecimal() or note.casefold() in ("no", "stop", "reject", "停止", "取消"):
        raise Halt("Review declined：未批准或缺少现场核对记录，动作未下发")
    return note


def mark_start(station, packet):
    # Use the installed station's helper and dependencies, not the vendored v2 modules.
    script = """import sys,json
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
from station_reset import save_start
save_start(json.load(sys.stdin),Path('analysis/hosts'))
"""
    subprocess.run([str(station/".venv-bench/bin/python"),"-IB","-c",script],
                   input=json.dumps(packet),text=True,cwd=station,check=True,timeout=10)


def prompt(continuous=False, *, rgbd=False):
    text = guide(TASK, True).replace("measured common world frame","nominal V5 world frame") + """
Task left is the physical left (overview right); wrist images follow task arm names.
Use the V5 world convention, with a virtual TCP at 140 mm along link6 +X. The adapter
converts it to the station TCP. No metric camera projection is available. R5a geometry
is approximate and does not certify physical clearance. Use only one action per Cell.
Each action requires fresh operator review. After a command inspect the new RGB views
and feedback on the next turn. A pending grasp is unverified. Never assume arrival.
planning_feedback means the previous proposal was rejected without dispatch. Inspect
the fresh images and rule, then change the target or stop. Never repeat a rejected target.
HANDOFF changes the active arm only after review. If uncertain, stop and report why.
For a normal finish, verify both cups are supported and both grippers empty, open and
withdrawn when safe. Never try to reset the arms. The station handles return separately.
"""
    text = text.replace(f"Up to {TURNS} Cells", f"Up to {LIVE_TURNS} Cells")
    if rgbd:
        text = text.replace("No metric camera projection is available.", "Only the overview has metric projection.")
        text = text.replace("No depth, pixel_to_3d, locate,\ntracking, sync, simultaneous dual, carry or release API. Never infer depth calibration.",
                            "No locate, tracking, sync, simultaneous dual, carry or release API.")
        text += """
f = robo.observe('overview') gives rectified RGB and f.depth (optical metres, holes NaN).
Use f.pixel_to_3d(row,col) for world XYZ in metres, f.calibration.project(xyz) for row,col,Z,
f.xyz() for the point cloud and f.heightmap(center_xy) for a local heightmap. Use native
pixels only. Bracketed captures are not hardware synchronized. Wrists are RGB only.
Avoid depth discontinuities. Missing depth never establishes free space or contact.
"""
    if continuous:
        text = text.replace("HANDOFF alone to request an operator switch", "a reviewed HANDOFF to switch")
        text = text.replace("Each action requires fresh operator review.", "Supply fresh visual evidence for each action.")
        text += POLICY_GUIDE
    return text


def delta(total, previous):
    if not total or previous is None or (previous and total.get("totalTokens",0) <= previous.get("totalTokens",0)):
        return None
    return {key:value-previous.get(key,0) for key,value in total.items()
            if value >= previous.get(key,0) and (not previous or key in previous)}


def episode(ref, station, out, peer, cancel, report, review=terminal_review, *, continuous=False):
    cfg = ref["config"]
    limits, service = live_limits(cfg), cfg["service"]
    if GOAL_CHECK != ref["goal_check"]:
        raise Halt("Task verification prompt changed")
    world = StationWorld(station)
    v5.write(out/"transforms.json",world.evidence)
    client = Feed(peer,limits,cancel)
    evidence = PolicyEvidence() if continuous else None
    def reviewed(row, folder, timeout):
        if continuous and (not sys.stdin.isatty() or not sys.stdout.isatty()):
            raise Halt("Lost attended terminal")
        note = (evidence or review)(row, folder, timeout)
        if note:
            confirm_hold(station, world, client.packet)
            if client.confirmed == 0 and row["operation"] in ("move", "gripper"):
                require_current(station, world, ctrl.geometry, report, at_initial=True)
                confirm_hold(station, world, client.packet)
        return note
    rgbd = report.get("depth") is True
    access = None
    if rgbd:
        checked = report["depth_preflight"]
        if checked["checks_passed"] is not True or checked["station_files"] != world.files:
            raise Halt("RGB-D calibration changed after preflight")
        source = v5_rgbd.Overview(station,world)
        source.identity = checked["profile"]
        access = v5_rgbd.DepthAccess(source)
    ctrl = CupController(client,out,world,reviewed,policy_mode=continuous,depth_access=access)
    script = v5.program(True,None,rgbd=rgbd)
    guide_text = prompt(continuous,rgbd=rgbd)
    caps = dict(arms=["left","right"], depth=rgbd, depth_cameras=["overview"] if rgbd else [], sync=False, look=True,
                grip_measured=False, stage_i_geometry=True, frame="world", attended=True,
                feedback_resolution="reviewed_command", motion_enabled=True)
    planner = None
    started = perf_counter()
    previous = {}
    def reply(packet, frames, deadline):
        nonlocal planner, previous
        peer.check()
        images = [v5.png(data) for data in frames]
        if len(images)<3 or packet["state"]["observation_id"] != client.current.observation_id:
            raise Halt("Model evidence does not match the current observation")
        if planner is None:
            # Match the native Bench: mark the first validated, live observation
            # before policy inference, even if the first decision is only a look.
            ctrl.require_clearance(ctrl.view(), "trial_start")
            confirm_hold(station, world, client.packet)
            mark_start(station, client.packet)
            report["start_observation_id"] = client.current.observation_id
            api = packet.pop("api")
            (out/"guide.txt").write_text(api)
            planner = v5.Planner(api, out/"workspace",service["model"],os.environ.copy(),
                                 effort=service["reasoning_effort"],fast=True)
        folder = out/ctrl.snapshot
        v5.write(folder/"planner_input.json",packet)
        for i,data in enumerate(images):
            (folder/f"planner-{i}.png").write_bytes(data)
        report["model_calls"] += 1
        t = perf_counter()
        planner.usage = None
        try:
            text = "".join(planner((json.dumps(packet,allow_nan=False),images),cancel,
                                   min(client.deadline,monotonic()+deadline-perf_counter()))).strip()
        finally:
            elapsed = perf_counter()-t
            report["model_request_wall_s"] += elapsed
            usage = planner.usage
            ctrl.log(dict(turn=packet["turn"],snapshot=ctrl.snapshot,model_request_wall_s=elapsed,
                          last_token_usage=delta(usage,previous),total_token_usage=usage,
                          service_tier=planner.service_tier),"turns")
            report["token_usage"] = previous = usage
            report["service_tier"] = planner.service_tier
        if cancel.is_set() or not text or planner.service_tier != service["service_tier"]:
            raise Halt("Planner stopped or service mismatch")
        if text.startswith("```") and text.endswith("```"):
            text = text.partition("\n")[2][:-3]
        code = v5.cell_source(text).strip()
        (folder/"reply.txt").write_text(code+"\n")
        if not code:
            raise Halt("Empty model reply")
        if evidence:
            code = evidence.read(code, packet["state"]["observation_id"])
        if code=="HANDOFF":
            ctrl.handoff()
            return "pass"
        return code
    try:
        result = v5.loop(ctrl,"llm4robot",ref["tasks"][TASK],reply,ctrl.log,script,guide_text,
                         int(limits["R5_POLICY_TURNS"]),int(limits["R5_POLICY_SECONDS"]),caps,
                         "attended_policy_v3" if continuous else "reviewed_v3",
                         spawn=v5.spawn_linux,hard_deadline=started+int(limits["R5_POLICY_SECONDS"]))
        report.update(result)
        report["status"] = "stopped_unverified"
    finally:
        report.update(policy_wall_s=perf_counter()-started,submitted_actions=client.attempts,
                      planning_refusals=ctrl.refusals, blocked_repeats=ctrl.repeats,
                      confirmed_receipts=client.confirmed, outcome_unknown=client.uncertain,
                      dispatched_actions=None if client.uncertain else client.confirmed,
                      pending_grip=ctrl.pending_grip, final_arm=client.arm,stop_reason=client.stop_reason or report.get("reason"))
        if planner:
            planner.close()


def check_start(ref, station, out):
    world = StationWorld(station)
    snap = PassiveSnapshot(station,world,out/"capture")
    ctrl = v5.Preview(snap,world,TASK,out,ref["config"])
    state = ctrl.state()
    verify_model(station)
    sweep = start_check(state,geometry())
    v5.write(out/"stationary.json",dict(state=state,clearance=sweep,transforms=world.evidence))
    passive(station,world)
    return sweep, snap, world


def disabled_phase(ref, station, task, report, recorder, plan_if_blocked):
    sweep, snap, world = check_start(ref, station, task)
    report.update(clearance=sweep, status="blocked_clearance", motion="no_dispatch")
    warnings = sweep.get("warnings")
    if sweep.get("clear") is True and warnings == []:
        report["status"]="checked"
        return
    if (not plan_if_blocked and sweep.get("clear") is False
            and warnings and set(warnings) <= {"left_self", "right_self"}):
        # This stage only captures disabled arms. The preparation module
        # independently checks the live start and every proposed route.
        report["status"] = "checked_with_clearance_warning"
        print("只读启动记录已保存。V5 自身净空告警 " + ", ".join(warnings), flush=True)
        return
    # This branch has no Peer, motion transport or handoff to an enabled session.
    if not plan_if_blocked or sweep.get("clear") is not False or not sweep.get("warnings"):
        return
    if not isinstance(snap, PassiveSnapshot) or snap.motion or snap.source!="disabled_workbench":
        raise Halt("Only a disabled workbench snapshot may be previewed")
    recorder.check()
    passive(station,world)
    preview_dir = task/"planning-only"
    preview_dir.mkdir()
    report.update(phase="blocked_planning_only", model_calls=1)
    try:
        result = v5.preview(ref,TASK,None,preview_dir,snap,world,model=True,model_timeout=120)
    finally:
        turn = preview_dir/"turn-001.json"
        if turn.is_file():
            details = json.loads(turn.read_bytes())
            report.update({k:details[k] for k in ("token_usage","model_request_wall_s","service_tier")})
    if (result["dispatched_actions"] != 0 or result["motion"]!="no_dispatch"
            or result["observation_id"]!=snap.current.observation_id or result["skill"]):
        raise Halt("Unexpected preview evidence")
    report.update(token_usage=result["token_usage"],model_request_wall_s=result["model_request_wall_s"],
                  policy_wall_s=result["policy_wall_s"],candidate_count=result["candidate_count"],
                  service_tier=result["service_tier"],observation_id=result["observation_id"])
    recorder.check()
    passive(station,world)


def run(args):
    from bench_video import TrialVideo
    import bench_video
    station, out = args.station.resolve(), args.output.resolve()
    if Path(bench_video.__file__).resolve()!=station/"bench_video.py":
        raise Halt("Expected the selected workbench recorder")
    if args.execute and not sys.stdin.isatty():
        raise Halt("An attended terminal is required for real actions")
    ref = v5.reference()
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    task = out/TASK
    v5.export(ref,TASK,"none",task)
    folder = out/"recording"
    folder.mkdir()
    cancel = Event()
    start = perf_counter()
    report = dict(phase="attended_trial" if args.execute else "disabled_preflight",
                  review_source=("policy" if args.continuous else "operator") if args.execute else None,
                  status="starting",task=TASK,condition="none",skill=False,depth=args.rgbd,
                  service=ref["config"]["service"],
                  limits=live_limits(ref["config"]) if args.execute else ref["config"]["common"],
                  reference_turns=int(ref["config"]["common"]["R5_POLICY_TURNS"]),
                  return_to_initial=dict(status="skipped" if args.execute else "not_applicable"),
                  model_calls=0, model_request_wall_s=0., token_usage=None, server_inference_time_s=None,
                  dispatched_actions=0, physical_completion=None, observer_success=None, native_success=None,
                  geometry_verified=False, source=ref["source"])
    v5.write(out/"settings.json",report)
    try:
        if args.execute:
            if args.rgbd:
                report["task_recording_status"] = "not_started"
                try:
                    report["depth_preflight"] = v5_rgbd.diagnose(station,out/"depth-check",for_trial=True)
                except (ValueError,OSError,RuntimeError) as exc:
                    raise Halt(f"深度预检失败，未开始准备或套杯。{exc}") from exc
                report.pop("task_recording_status")
            print("先回到双臂实测初始位，再开始 V5 套杯。", flush=True)
            preparation = out / "preparation"
            result = subprocess.run([sys.executable, "-B", "-m", "harnesses.biforge.prepare_pair",
                                     "--station", str(station), "--output", str(preparation),
                                     "--prepare"])
            if result.returncode != 0:
                report["task_recording_status"] = "not_started"
                raise Halt(f"初始位准备未完成，详见 {preparation / 'preparation.json'}")
        with TrialVideo(folder, cancel.set) as recorder:
            recorder.check()
            for arm,key in VIDEO.items():
                if recorder.stats[key]["device"] != CAMERAS[arm][1]:
                    raise Halt("Recorder camera mapping changed")
            if args.execute:
                socket = Path(f"/run/user/{os.getuid()}/r5-bench/host.sock")
                peer = Peer(socket, station, recorder, cancel)
                peer.check()
                require_current(station, StationWorld(station), geometry(), report, at_initial=True)
                peer.check()
                episode(ref,station,task,peer,cancel,report,continuous=args.continuous)
            else:
                disabled_phase(ref,station,task,report,recorder,args.plan_if_blocked)
            recorder.check()
        if cancel.is_set():
            raise Halt("Trial interrupted")
    except BaseException as exc:
        report.update(status="interrupted",error=type(exc).__name__,message=str(exc)[:400])
        raise
    finally:
        report["elapsed_s"] = perf_counter()-start
        usage = report.get("token_usage") or {}
        for dest,source in [("input_tokens","inputTokens"),("output_tokens","outputTokens"),
                            ("total_tokens","totalTokens"),("cached_input_tokens","cachedInputTokens"),
                            ("reasoning_output_tokens","reasoningOutputTokens")]:
            report[dest] = usage.get(source)
        if report.get("task_recording_status") == "not_started":
            report["recording_verified"] = False
            print("套杯阶段尚未开始录制。", flush=True)
        else:
            try:
                rec = json.loads((folder/"recording.json").read_bytes())
                report.update(videos=video_index(rec),fps=rec["fps"],recording_verified=True)
            except (OSError,ValueError,KeyError,TypeError) as exc:
                report.update(recording_verified=False,recording_error=str(exc),status="interrupted")
        v5.write(out/"episode_metrics.json",report)
        print(json.dumps({k:report.get(k) for k in ("status","model_calls","dispatched_actions",
                         "total_tokens","physical_completion","clearance","recording_verified")}),flush=True)
        if args.execute:
            print("工作站可能仍在使能保持。请勿进入工作区。",flush=True)
    # Never request movement from a finally/exception path. Release the trial
    # recorder before the operator-only station reset takes its recording lock.
    if args.execute and report["status"] == "stopped_unverified" and not cancel.is_set():
        result = report["return_to_initial"]
        try:
            trial_return.finish(station,report,result)
        except (Exception,KeyboardInterrupt) as exc:
            result.update(status="unknown" if result["status"]=="return_requested" else "blocked",
                          error=type(exc).__name__,message=str(exc)[:400])
            raise Halt(f"回位未确认，不自动重试。{exc}") from exc
        finally:
            v5.write(out/"return.json",result)
            v5.write(out/"episode_metrics.json",report)
            print("回位结果",result["status"],result.get("reason",""),flush=True)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--station",type=Path,required=True)
    p.add_argument("--task",choices=[TASK],default=TASK)
    p.add_argument("--output",type=Path,required=True)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--plan-if-blocked",action="store_true",
                      help="On a clearance warning, record one isolated model preview and still exit blocked")
    mode.add_argument("--execute",action="store_true",help="Use an already attended v3 Host")
    p.add_argument("--continuous",action="store_true",help="Use V5 policy evidence during the supervised cup task")
    p.add_argument("--rgbd", action="store_true", help="Require verified overview RGB-D before preparation")
    args=p.parse_args()
    if args.rgbd and not args.execute:
        p.error("--rgbd requires --execute. For offline checks use harnesses.biforge.v5_rgbd")
    if args.continuous and not args.execute:
        p.error("--continuous requires --execute")
    os.umask(0o077)
    sys.path.append(str(args.station.resolve()))
    def interrupt(signum, frame):
        raise KeyboardInterrupt("Termination requested")
    signal.signal(signal.SIGTERM, interrupt)
    try:
        result=run(args)
    except Halt as exc:
        print(f"实验已停止。{exc}", file=sys.stderr, flush=True)
        raise SystemExit(2) from None
    if args.execute and result["return_to_initial"]["status"] != "at_initial":
        raise SystemExit(2)
    if result["status"] in ("blocked_clearance","interrupted"):
        raise SystemExit(2)


if __name__=="__main__":
    main()
