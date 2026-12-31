"""Attended single-step preparation. No model, SDK, homing, reset, or enable calls."""
from contextlib import contextmanager
from pathlib import Path
from threading import Event
from time import monotonic
import fcntl
import json
import os
import secrets
import select
import signal
import stat
import sys
import tempfile

import numpy as np

from aspire_review import ARM_FRAMES
from simpleharness.adapters.llm4robot.r5_kinematics import Reach, matrix, quaternion, rotation
from .ready_pose import (AXIS_STEP, NORM_STEP, ARMS, checked_joints, measured, preview,
                         motion_conditions, stable, verify_model)
from .v5_bridge import CupController, Feed, Halt, Peer, geometry
from .v5_station import StationWorld
from .v5_trial import confirm_hold, terminal_review
from .v5_workbench import CAMERAS, VIDEO, video_index
from .v5 import write

STATION = Path.home()/'llm4robot-v2/third-party/GPT6-ARX5'
RUNTIME = Path(f'/run/user/{os.getuid()}/r5-bench')
ROOT = Path(__file__).resolve().parents[2]
AXES = ('X','Y','Z','RX','RY','RZ')
MAX_MOVES = 16
LIFETIME = 900


def validate_request(row):
    if (not isinstance(row,dict) or set(row) != {'arm','axis','delta'}
            or row['arm'] not in ARMS or row['axis'] not in AXES
            or type(row['delta']) is not int
            or abs(row['delta']) not in ((1,2,5) if len(row['axis'])==1 else (1,2))):
        raise Halt('只允许单臂单轴、固定步长的末端调整')
    return row['arm'], row['axis'], row['delta']


def manual_entry(s, geom, mode):
    """Inspection is possible without a motion session. Never promote it automatically."""
    if mode not in ('holding','disabled'):
        raise Halt('未确认静止状态')
    evidence = motion_conditions(s,geom)
    can_review = mode=='holding' and evidence['clear'] is True and not evidence['warnings']
    return dict(mode='review' if can_review else 'inspect_only', feedback=mode, evidence=evidence)


def safe_start(s, geom):
    check = motion_conditions(s,geom)
    if check['clear'] is not True or check['warnings']:
        raise Halt('手动动作未通过检查。'+', '.join(check['warnings']))
    return check


def plan(world, geom, state, row):
    """Use native TCP in the selected arm's base. No user-supplied pose or trajectory."""
    arm,axis,delta = validate_request(row)
    safe_start(state,geom)
    tcp = state['tcp'][arm]
    xyz,q = world.convert(arm,tcp['xyz'],tcp['quat_wxyz'],to_base=True)
    e = np.eye(3)['XYZ'.index(axis[-1])]
    if len(axis)==1:
        xyz = np.asarray(xyz)+e*delta/1000
    else:
        q = quaternion(rotation(e,np.radians(delta)) @ matrix(q))
    x,w = world.convert(arm,xyz,q)
    reach = Reach(state,arm)
    target = reach.check(x,w)
    if target is None:
        raise Halt('无可验证的逆解')
    d = np.degrees(checked_joints(target)-reach.joints)
    if np.max(np.abs(d))>AXIS_STEP or np.linalg.norm(d)>NORM_STEP:
        raise Halt('预计关节变化超出准备阶段单段范围')
    goal = {a:checked_joints(state['joints_rad'][a]) for a in ARMS}
    goal[arm] = target
    path = preview(state,goal,geom)[arm]
    if not path['clear'] or any(p['warnings'] for p in path['legs']):
        raise Halt('分段路径检查未通过')
    return [arm,x,w], path


def check_feedback(before, after, arm, geom):
    safe_start(after,geom)
    peer = 'right' if arm=='left' else 'left'
    change = {a:np.degrees(np.subtract(after['joints_rad'][a],before['joints_rad'][a])) for a in ARMS}
    if np.abs(change[peer]).max() > .2:
        raise Halt('非操作臂发生漂移')
    if np.abs(change[arm]).max() > AXIS_STEP or np.linalg.norm(change[arm]) > NORM_STEP:
        raise Halt('实测关节变化超过准备阶段范围')


def check_progress(world, state, post, args):
    arm, x, q = args
    def tcp(s):
        t = s['tcp'][arm]
        return world.convert(arm,t['xyz'],t['quat_wxyz'],to_base=True)
    start, orient = tcp(state)
    actual, final = tcp(post)
    goal, target = world.convert(arm,x,q,to_base=True)
    def angle(u,v):
        return 2*np.arccos(np.clip(abs(np.dot(u,v)),0.,1.))
    linear = np.linalg.norm(np.subtract(goal,start))
    angular = angle(orient,target)
    # Never count stationary feedback as a completed small adjustment.
    if (np.linalg.norm(np.subtract(actual,goal)) > (min(.002,linear*.6) if linear>1e-6 else .002)
            or angle(final,target) > (min(.02,angular*.6) if angular>1e-6 else .02)):
        raise Halt('工作站回执与末端实测进度不一致')


def one_step(ctrl, row, baseline, audit):
    arm,axis,delta = validate_request(row)
    c = ctrl.client
    c.arm,c.frame = arm,ARM_FRAMES[arm]
    ctrl.post = False  # Every human proposal gets new paired images and telemetry.
    state = ctrl.state()
    for a in ARMS:
        if np.max(np.abs(np.degrees(np.subtract(state['joints_rad'][a],baseline['joints_rad'][a])))) > .2:
            raise Halt('自本次提议开放以来姿态已改变')
    args,path = plan(ctrl.world,ctrl.geometry,state,row)
    audit.update(proposal=row,observation_id=state['observation_id'],preview=path)
    ctrl.log(audit,'manual')
    result = ctrl.dispatch('move',args)
    if result.get('reached') is not True or result['status']!='review_completed':
        raise Halt('未确认到位，停止手动会话，不重试')
    post = ctrl.view()
    check_feedback(state,post,arm,ctrl.geometry)
    check_progress(ctrl.world,state,post,args)
    audit.update(post=post['observation_id'],settled=True)
    return post


def private_runtime(root):
    info = root.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_mode & 0o077 or info.st_uid != os.getuid():
        raise Halt('工作站会话目录不可信')


@contextmanager
def exclusive(root):
    private_runtime(root)
    with os.fdopen(os.open(root/'biforge-L1-04.lock',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600),'r+') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise Halt('套杯、准备或其他手动会话正在使用工作站') from exc
        yield


def publish(root,phase,**fields):
    path = root/'manual-panel.json'
    with tempfile.NamedTemporaryFile(dir=root,mode='w',delete=False) as f:
        json.dump(dict(phase=phase,pid=os.getpid(),**fields),f,allow_nan=False)
    os.replace(f.name,path)


def offer(root,client,number):
    nonce = secrets.token_hex(16)
    deadline = min(client.deadline,monotonic()+60)
    path = root/('step-'+nonce)
    publish(root,'ready',nonce=nonce,deadline=deadline,number=number)
    print(f'第 {number} 段。在网页提出单步调整。空行退出，等待最多 60 秒。',flush=True)
    try:
        while monotonic()<deadline:
            if client.stopped.is_set():
                raise Halt('录像或会话中断')
            client.peer.recorder.check()
            if select.select([sys.stdin],[],[],.1)[0]:
                sys.stdin.readline()
                return None
            if not path.exists():
                continue
            with os.fdopen(os.open(path,os.O_RDONLY|os.O_NOFOLLOW),'rb') as f:
                packet = json.loads(f.read(1025))
            publish(root,'review',number=number)
            if (set(packet) != {'nonce','proposal','expires'} or packet['nonce']!=nonce
                    or not monotonic() < packet['expires'] <= deadline):
                raise Halt('提议已失效')
            validate_request(packet['proposal'])
            return packet['proposal']
        raise Halt('等待网页提议超时')
    finally:
        path.unlink(missing_ok=True)


def attended(root,station,world,out,report,video,cancel,identity):
    peer = Peer(root/'host.sock',station,video,cancel)
    if identity != peer.identity:
        raise Halt('工作站 Host 已更换')
    peer.check()
    client = Feed(peer,dict(R5_MAX_DECISIONS=MAX_MOVES,R5_POLICY_SECONDS=LIFETIME),cancel)

    def review(request,images,timeout):
        if request['operation']!='move' or len(request['targets'])!=1:
            raise Halt('仅支持单臂位姿调整')
        arm,axis,delta = validate_request(row)
        if request['targets'][0]['arm']!=arm:
            raise Halt('确认手臂不一致')
        print(f"本次提议  {arm}  基座轴 {axis}  {delta:+d} {'mm' if len(axis)==1 else '°'}",flush=True)
        note = terminal_review(request,images,min(timeout,25))
        confirm_hold(station,world,client.packet)
        verify_model(station)
        report['manual_hold_check'] = safe_start(
            measured(stable(station,world,'holding')),ctrl.geometry)
        confirm_hold(station,world,client.packet)
        publish(root,'submitting',number=i)
        return note

    ctrl = CupController(client,out,world,review)
    try:
        for i in range(1,MAX_MOVES+1):
            peer.check()
            baseline = measured(stable(station,world,'holding'))
            safe_start(baseline,ctrl.geometry)
            row = offer(root,client,i)
            if row is None:
                break
            entry = dict(number=i)
            report['steps'].append(entry)
            post = one_step(ctrl,row,baseline,entry)
            confirm_hold(station,world,client.packet)
            settled = measured(stable(station,world,'holding'))
            safe_start(settled,ctrl.geometry)
            for a in ARMS:
                drift=np.degrees(np.subtract(post['joints_rad'][a],settled['joints_rad'][a]))
                if abs(drift).max()>.2:
                    raise Halt('到位后姿态发生变化')
            publish(root,'settled',number=i)
            print('本段确认到位，等待新的独立提议。',flush=True)
    finally:
        report.update(submitted=client.attempts,confirmed=client.confirmed,unknown=client.uncertain)


def run(root,station,out,report):
    socket = root/'host.sock'
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise Halt('手动调整需要现场交互终端')
    world = StationWorld(station)
    verify_model(station)
    mode = 'holding' if socket.is_socket() else 'disabled'
    entry = manual_entry(measured(stable(station,world,mode)),geometry(),mode)
    report['initial'] = entry
    if entry['mode']=='inspect_only':
        report['status']='inspect_only'
        print('仅查看姿态，未申请控制权。',entry['evidence']['warnings'] or '没有静止保持的 Host。')
        print('手动面板可继续查看反馈，条件变化不会自动使能或下发。')
        return
    info = socket.lstat()
    if not stat.S_ISSOCK(info.st_mode) or info.st_uid!=os.getuid():
        raise Halt('无效的 Host')
    print('请确认现场无人进入、空爪、桌面和路径有净空、线缆无压、急停可用且有人值守。',flush=True)
    print('输入 MANUAL 开始手动复核。网页不会自动下发，退出后 Host 仍保持。',flush=True)
    if not select.select([sys.stdin],[],[],60)[0] or sys.stdin.readline().strip()!='MANUAL':
        raise Halt('已取消')
    import bench_video
    if Path(bench_video.__file__).resolve()!=station/'bench_video.py':
        raise Halt('录像模块路径不符')
    folder = out/'recording'
    folder.mkdir()
    cancel = Event()
    # TrialVideo holds the station's exclusive lock used by Bench, V5 and reset.
    with bench_video.TrialVideo(folder,cancel.set) as video:
        video.check()
        if any(video.stats[key]['device']!=CAMERAS[a][1] for a,key in VIDEO.items()):
            raise Halt('相机映射变化')
        attended(root,station,world,out,report,video,cancel,(info.st_dev,info.st_ino))
        video.check()
    report['video'] = video_index(json.loads((folder/'recording.json').read_bytes()))


def main():
    if sys.argv[1:]!=['--manual']:
        raise SystemExit('仅支持现场手动复核模式')
    os.umask(0o077)
    sys.path.append(str(STATION))
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    try:
        with exclusive(RUNTIME):
            return main_locked()
    except (OSError,Halt) as exc:
        print('手动会话未启动或发生文件错误。',exc,file=sys.stderr)
        return 2


def main_locked():
    (ROOT/'runs').mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='manual-',dir=ROOT/'runs'))
    report = dict(mode='manual',submitted=0,confirmed=0,unknown=False,steps=[],model_calls=0)
    try:
        publish(RUNTIME,'checking')
        run(RUNTIME,STATION,out,report)
        report.setdefault('status','ended')
        return 3 if report['status']=='inspect_only' else 0
    except (Exception,KeyboardInterrupt) as exc:
        report.update(status='stopped',reason=str(exc))
        print('手动会话停止。',exc,file=sys.stderr)
        return 2
    finally:
        (RUNTIME/'manual-panel.json').unlink(missing_ok=True)
        write(out/'manual.json',report)
        print('记录目录',out,'。未启动实验。退出不解除使能，按现场规程核实保持状态。',flush=True)
        if report['unknown']:
            print('执行结果未知，禁止重试或切换实验，请现场检查。',flush=True)


if __name__=='__main__':
    raise SystemExit(main())
