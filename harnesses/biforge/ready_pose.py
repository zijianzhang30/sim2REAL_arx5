"""Reference posture and V5 geometry for the attended pre-trial stage."""
from hashlib import sha256
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time
from . import r5_capture
from .paired import readback
import numpy as np
from motion_safety import JOINT_MARGIN_DEG
from control import LOWER, UPPER
from simpleharness.adapters.llm4robot import policy, r5_sweep
from simpleharness.adapters.llm4robot.r5_kinematics import Reach, forward, quaternion
from .v5_bridge import Halt, clearance
from .v5_station import OVERVIEW
from .r5_capture import CHANNEL, URDF, MODEL

ARMS = r5_sweep.ARMS
SESSION = '20261227-132509-501598417'
STAMP = 1798349987366642325
DIGEST = 'b02ec16acee918ce9587679b062c3715cab2e2a18756c5752e64a8c01c8e5470'
# Match the native station return planner's segment envelope, in degrees.
AXIS_STEP, NORM_STEP, RETURN_POSE_ERROR_DEG = 6., 8.25, 2.5
# Fraction of calibrated jaw travel for the attended empty-gripper check.
PRE_TRIAL_MAX_OPENING = .05
INITIAL_POSE = Path('analysis/biforge/initial_pose.json')
# Registered pair measured after settling on 2026-12-31. An experiment
# must never commission a new target from an incidental start observation.
REGISTERED_SHA256 = '9c6496c8f5c2faffc39c4fe3409eaaf97e23c51c4abdf66811ff2582306081a4'


SETTLED_SHA256 = '968e084b88866c08dfde636e6a1e567a3ab1e5806547047a387c03321131ef65'


def checked_joints(value):
    q = np.asarray(value)
    margin = np.deg2rad(JOINT_MARGIN_DEG)
    if (q.shape != (6,) or q.dtype.kind not in 'fiu' or not np.isfinite(q).all()
            or np.any(q < LOWER+margin) or np.any(q > UPPER-margin)):
        raise Halt('关节数据无效或进入行程保护区')
    return q.astype(float)


def verify_model(station):
    if sha256((station/URDF).read_bytes()).hexdigest() != MODEL:
        raise Halt('本机机械臂模型变化，请重新核验准备位')


def historical_reference(station):
    verify_model(station)
    with (station/'analysis/hosts'/SESSION/'events.jsonl').open('rb') as f:
        line = next((l.rstrip(b'\r\n') for l in f if str(STAMP).encode() in l
                     and sha256(l.rstrip(b'\r\n')).hexdigest() == DIGEST), None)
    if line is None:
        raise Halt('无法验证准备位的原始实测记录')
    event = json.loads(line)
    if event['event'] != 'observation' or event['image_stamp'] != STAMP:
        raise Halt('准备位观测编号不匹配')
    result = {}
    for profile, arm in OVERVIEW.items():
        sample = event['state']['arms'][profile]
        raw = sample['raw_state']
        q = checked_joints(sample['joint_positions_rad'])
        if (raw['channel'] != CHANNEL[arm] or raw['simulation'] is not False
                or raw['moving'] is not False or raw['control_state'] != 'holding'
                or raw['error_codes'] != [] or not np.allclose(np.degrees(q),raw['joints_deg'],atol=.01)):
            raise Halt('准备位通道或状态不匹配')
        result[arm] = q
    return result


def reference(station, *, registered=False):
    """Use the first settled pair, or the historical target for commissioning."""
    path = station / INITIAL_POSE
    if not path.exists():
        if registered:
            raise Halt('缺少已登记的实测初始位，禁止使用历史位置替代')
        return historical_reference(station)
    raw = path.read_bytes()
    if registered and sha256(raw).hexdigest() != REGISTERED_SHA256:
        raise Halt('实测初始位记录已变化，请核对双臂准备位')
    saved = json.loads(raw)
    if saved.get('schema') == 2:
        verify_model(station)
        source = path.with_name('level10-settled.json').read_bytes()
        if (sha256(raw).hexdigest() != REGISTERED_SHA256 or sha256(source).hexdigest() != SETTLED_SHA256
                or saved['settled_digest'] != SETTLED_SHA256 or saved['model_sha256'] != MODEL
                or saved['channels'] != CHANNEL):
            raise Halt('水平准备位与原始实测记录不一致')
        record = json.loads(source)
        if (not record['settled']['ready'] or record['unknown'] or record['settled']['warnings']
                or record['confirmed'] != record['submitted'] or not record['confirmed']
                or saved['joints_rad'] != record['final']['joints_rad']
                or max(errors(saved,{a:np.radians(record['goal_deg'][a]) for a in ARMS}).values()) > RETURN_POSE_ERROR_DEG):
            raise Halt('水平准备位无有效到位回执')
        return {a:checked_joints(saved['joints_rad'][a]) for a in ARMS}
    result = historical_reference(station)
    if (saved['schema'] != 1 or saved['model_sha256'] != MODEL
            or saved['channels'] != CHANNEL or saved['historical_digest'] != DIGEST
            or set(saved['joints_rad']) != set(ARMS)):
        raise Halt('已保存的双臂初始位与工作站不匹配')
    if max(errors(saved,result).values()) > RETURN_POSE_ERROR_DEG:
        raise Halt('已保存的双臂初始位超出首次到位容差')
    return {arm: checked_joints(saved['joints_rad'][arm]) for arm in ARMS}


def remember_initial(station, state, goal, geom, source):
    if not assess(state, goal, geom)['ready']:
        raise Halt('双臂停稳复测未到位，无法记录初始位')
    path = station / INITIAL_POSE
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        record = dict(schema=1, channels=CHANNEL, model_sha256=MODEL,
                      historical_digest=DIGEST, capture_time_s=time.time(),
                      preparation=str(source), joints_rad=state['joints_rad'])
        with NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8') as f:
            json.dump(record, f, allow_nan=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
            try:
                os.link(f.name, path)
            except FileExistsError:
                pass
    # Another preparation may have published first. Never rewrite the origin.
    if max(errors(state, reference(station)).values()) > RETURN_POSE_ERROR_DEG:
        raise Halt('当前双臂与已保存初始位不符')
    return str(path)


def errors(state, goal):
    return {a:float(np.max(np.abs(np.degrees(checked_joints(state['joints_rad'][a])-goal[a]))))
            for a in ARMS}


def motion_conditions(state, geom, *, max_opening=.01):
    """Common travel, empty-gripper and clearance evidence. Does not grant control."""
    for arm in ARMS:
        checked_joints(state['joints_rad'][arm])
    result = clearance(state,geom)
    warnings = list(result['warnings'])
    if result['clear'] is not True and not warnings:
        warnings.append('unknown_clearance')
    # Empty grippers still need visual confirmation. Never close them here.
    for a in ARMS:
        if not (0 <= state['opening'][a] <= max_opening
                and 0 <= state[a]['command'] <= max_opening):
            warnings.append(a+'_gripper_not_near_closed')
    return dict(result,clear=not warnings,warnings=warnings)


def start_check(state, geom):
    """Automatic trial entry. Never use a manual session or a stored pose as clearance."""
    return motion_conditions(state, geom, max_opening=PRE_TRIAL_MAX_OPENING)


def assess(state, goal, geom):
    result = start_check(state,geom)
    gaps = {a:round(result['self_m'][a]*1000,3) for a in ARMS}
    delta, warnings = errors(state,goal), result['warnings']
    return dict(gap_mm=gaps, warnings=warnings, max_error_deg=delta,
                ready=not warnings and max(delta.values()) <= RETURN_POSE_ERROR_DEG)


def preview(state, goal, geom):
    """Both complete joint routes include sample zero. Send no stored joint targets."""
    sweep = r5_sweep.Sweep(geom['body'],geom,state)
    start = np.array([checked_joints(state['joints_rad'][a]) for a in ARMS])
    end = np.array([checked_joints(goal[a]) for a in ARMS])
    def span(q):
        x,y = [sweep.chain.frames(sweep.reach[i],q[i])[-1][0] for i in range(2)]
        return float(np.linalg.norm(x-y))
    paths = {}
    for i,a in enumerate(ARMS):
        mid = start.copy()
        mid[i] = end[i]
        legs = []
        for x,y in ((start,mid),(mid,end)):
            count = max(4,int(np.ceil(np.degrees(abs(x-y).max())/.25)))
            legs.append(sweep.measure(np.linspace(x,y,count+1),[span(x),span(y)]))
        paths[a] = dict(clear=all(l['clear'] and not l['warnings'] for l in legs), legs=legs)
    return paths


def next_move(state, goal, geom, paths):
    info = assess(state,goal,geom)
    if info['warnings']:
        raise Halt('当前实测起点未通过检查，禁止下发')
    if info['ready']:
        return None
    for a in ARMS:
        if info['max_error_deg'][a] <= RETURN_POSE_ERROR_DEG or not paths[a]['clear']:
            continue
        reach = Reach(state,a)
        delta = goal[a]-reach.joints
        scale = min(1.,np.deg2rad(AXIS_STEP)/abs(delta).max(),
                    np.deg2rad(NORM_STEP)/np.linalg.norm(delta))
        q = checked_joints(reach.joints+scale*delta)
        local,rot = forward(q)
        xyz = reach.base+reach.base_r@local
        quat = quaternion(reach.base_r@rot)
        branch = reach.check(xyz,quat)
        if branch is None or not np.allclose(q,branch,rtol=0,atol=1e-5):
            continue
        args = [a,xyz.tolist(),quat.tolist()]
        targets,check = policy.prepare(geom,state,'move',args,False)
        if check['passed']:
            leg = policy.preview_path(geom['body'],geom,state,targets,'move',args)
            if leg['clear'] and not leg['warnings']:
                return args
    raise Halt('没有通过 V5 检查的分段路径，未下发')


def stable(station, world, mode):
    trace = []
    for i in range(9):
        if i:
            time.sleep(.105)
        row = r5_capture.state(station,world,include_command=True)
        if any(s['mode'] != mode for s in row.values()):
            raise Halt('两臂必须处于相同的预期静止状态')
        trace.append(row)
    r5_capture.steady(trace)
    return trace[-1]


def measured(rows):
    # The paired bench uses [0, 1]. Interpret sensor and command together,
    # just as the V5 bridge does. Retain the original values in the capture.
    openings = {a: readback(r['measured'], r['command'], [0., 1.])
                for a, r in rows.items()}
    return dict(tcp={a:r['tcp'] for a,r in rows.items()},
                joints_rad={a:np.deg2rad(r['joints']).tolist() for a,r in rows.items()},
                opening={a: values[0] for a, values in openings.items()},
                **{a: dict(command=values[1]) for a, values in openings.items()})


def require_current(station, world, geom, report, *, at_initial=False):
    verify_model(station)
    live = measured(stable(station,world,'holding'))
    check = start_check(live,geom)
    report['held_start_check'] = check
    if not check['clear']:
        raise Halt('当前双臂未通过起点检查，未启动套杯。' + ', '.join(check['warnings']))
    if at_initial:
        if not (station / INITIAL_POSE).is_file():
            raise Halt('尚无双臂停稳实测初始位')
        delta = errors(live, reference(station, registered=True))
        report['initial_pose_sha256'] = REGISTERED_SHA256
        report['initial_pose_error_deg'] = delta
        if max(delta.values()) > RETURN_POSE_ERROR_DEG:
            raise Halt('双臂偏离已保存初始位，停止进入任务')
