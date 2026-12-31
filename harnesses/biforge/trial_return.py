"""Post-trial station reset. Outside the Cell and the policy's action catalog."""
import json
import select
import subprocess
import sys
import termios
import time

import numpy as np
from simpleharness.adapters.llm4robot import r5_sweep
from . import ready_pose as pose, r5_capture
from .v5_bridge import Halt, geometry, clearance
from .v5_station import OVERVIEW, StationWorld


def eligible(report):
    return (report.get("phase") == "attended_trial" and report.get("status") == "stopped_unverified"
            and report.get("reason") == report.get("stop_reason") == "finish"
            and report.get("recording_verified") is True and report.get("outcome_unknown") is False
            and report.get("confirmed_receipts") == report.get("dispatched_actions")
            and isinstance(report.get("confirmed_receipts"), int)
            and report.get("pending_grip") is False
            and report.get("initial_pose_sha256") == pose.REGISTERED_SHA256
            and str(report.get("start_observation_id","")).isdecimal())


def marked_goal(station, report):
    # Read the same owner-bound first observation as the native operator CLI.
    script = """import sys,os,json
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
import station_reset as reset
owner=Path(f'/run/user/{os.getuid()}/r5-bench/owner').read_text().strip()
source, goals=reset.reference(Path('analysis/hosts'),owner)
reset.validate(goals,owner)
print(json.dumps([source,{s:v['joints_deg'] for s,v in goals.items()}],allow_nan=False))
"""
    source, raw = json.loads(subprocess.check_output(
        [str(station/'.venv-bench/bin/python'),'-IB','-c',script],cwd=station,timeout=10))
    if not source.startswith('实验首帧 ') or source.split('/')[-1] != report["start_observation_id"]:
        raise Halt('工作站复位参考并非本轮首帧')
    goal = {arm:pose.checked_joints(np.radians(raw[side])) for side,arm in OVERVIEW.items()}
    err = pose.errors(dict(joints_rad=goal), pose.reference(station,registered=True))
    if max(err.values()) > pose.RETURN_POSE_ERROR_DEG:
        raise Halt('本轮复位目标不在登记初始位容差内')
    return goal


def route(state, command, goal, geom):
    """Sample the station's grouped 6 deg / 8.25 deg joint segments, including sample zero."""
    sweep = r5_sweep.Sweep(geom['body'],geom,state)
    def span(q):
        x,y = [sweep.chain.frames(sweep.reach[i],q[i])[-1][0] for i in range(2)]
        return float(np.linalg.norm(x-y))
    def pair(values):
        return np.array([pose.checked_joints(values[a]) for a in pose.ARMS])
    measured, q, target = pair(state['joints_rad']),pair(command),pair(goal)
    if np.max(abs(np.degrees(measured-q))) > pose.RETURN_POSE_ERROR_DEG:
        raise Halt('保持指令与实测关节位置不一致')
    samples = list(np.linspace(measured,q,11))
    bounds = [span(measured),span(q)]
    for _ in range(128):
        delta = target-q
        largest = np.max(abs(np.degrees(delta)),axis=1)
        if largest.max() < 1e-8:
            break
        scale = np.minimum(1.,np.minimum(pose.AXIS_STEP/np.maximum(largest,1e-8),
                    pose.NORM_STEP/np.maximum(np.linalg.norm(np.degrees(delta),axis=1),1e-8)))
        end = q+delta*scale[:,None]
        samples.extend(np.linspace(q,end,25)[1:])
        bounds.append(span(end))
        q = end
    else:
        raise Halt('复位预演未收敛')
    check = sweep.measure(samples,bounds)
    if check['clear'] is not True or check['warnings']:
        raise Halt('复位路径净空告警 '+str(check['warnings']))
    return check


def preview(station, report):
    goal = marked_goal(station,report)
    world, geom = StationWorld(station),geometry()
    rows = pose.stable(station,world,'holding')
    state = pose.measured(rows)
    raw = json.loads(r5_capture.get('arms')[0])['arms']
    command = {r['id']:np.deg2rad(r['state']['command_deg']) for r in raw}
    for arm,row in rows.items():
        if not all(.99 <= row[key] <= 1.01 for key in ('measured','command')):
            raise Halt('双爪未确认完全打开，停止回位以免带动物体')
    if not clearance(state,geom)['clear']:
        raise Halt('停止位存在净空告警')
    check = route(state,command,goal,geom)
    # Check the native gripper cycle at the returned pose as well.
    for width in np.linspace(1.,0.,11):
        end_sweep = r5_sweep.Sweep(geom['body'],geom,dict(state,opening=dict.fromkeys(pose.ARMS,width)))
        q = [goal[a] for a in pose.ARMS]
        x,y = [end_sweep.chain.frames(end_sweep.reach[i],q[i])[-1][0] for i in range(2)]
        result = end_sweep.measure([q],[float(np.linalg.norm(x-y))])
        if not result['clear'] or result['warnings']:
            raise Halt('复位夹爪开合净空告警')
    return dict(path=check,joints_rad=state['joints_rad'],goal_rad={a:q.tolist() for a,q in goal.items()},
                calibration=world.files)


def approve():
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        return False
    termios.tcflush(sys.stdin.fileno(),termios.TCIFLUSH)
    print('工作站将双臂分段回本轮初始位，再将双爪全开后闭合。'
          '请确认双爪空载、人员撤离、杯子和线缆全程有净空、急停可用且持续值守。'
          '确认整次回位按 y 回车，其他输入或 60 秒无输入保持原位。',flush=True)
    deadline = time.monotonic()+60
    return (bool(select.select([sys.stdin],[],[],60)[0]) and sys.stdin.readline().strip().lower()=='y'
            and time.monotonic()<deadline)


def finish(station, report, result):
    """One local operator decision, no action on cancellation/fault, no retry."""
    if not eligible(report):
        result.update(status='skipped',reason='未正常结束、抓取未决或回执不完整')
        return
    before = result['preview'] = preview(station,report)
    print('本轮首帧复核通过。回位目标 J2（度） 左 %.2f  右 %.2f。' %
          tuple(np.degrees(before['goal_rad'][a][1]) for a in pose.ARMS),flush=True)
    if not approve():
        result.update(status='cancelled')
        return
    approved_at = time.monotonic()
    after = preview(station,report)
    if (before['calibration']!=after['calibration'] or before['goal_rad']!=after['goal_rad']
            or max(pose.errors(after,before['joints_rad']).values())>.2):
        raise Halt('复位确认期间姿态或参考发生变化')
    if time.monotonic()-approved_at > 10:
        raise Halt('确认后复测超时，未请求回位')
    result['status']='return_requested'
    subprocess.run([str(station/'station'),'reset'],cwd=station,check=True)
    pose.require_current(station,StationWorld(station),geometry(),result,at_initial=True)
    result['status']='at_initial'
