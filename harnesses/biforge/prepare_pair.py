"""Separate attended preparation stage. No policy, homing, reset, enable or gripper action."""
import argparse
import json
import os
from pathlib import Path
import signal
import select
import sys
from threading import Event

import numpy as np
from aspire_review import ARM_FRAMES
from . import r5_capture, v5
from .ready_pose import ARMS, assess, errors, next_move, preview, reference, SESSION, STAMP, stable, measured
from .ready_pose import INITIAL_POSE, REGISTERED_SHA256, RETURN_POSE_ERROR_DEG
from .v5_bridge import CupController, Feed, Halt, Peer, geometry
from .v5_station import StationWorld
from .v5_trial import confirm_hold, terminal_review
from .v5_workbench import video_index, CAMERAS, VIDEO

MAX_STEPS = 16


def inspect(state, goal, geom, report):
    info = assess(state,goal,geom)
    paths = preview(state,goal,geom)
    angles={arm:np.degrees(state['joints_rad'][arm]).tolist() for arm in ARMS}
    report['checks'].append(dict(info=info,paths=paths,joints_deg=angles))
    print('当前 J2（度） 左 %.2f  右 %.2f。登记目标 左 %.2f  右 %.2f。' %
          (*(angles[a][1] for a in ARMS),*(np.degrees(goal[a][1]) for a in ARMS)),flush=True)
    print('V5 自身净空（毫米） 左 %.2f  右 %.2f。距准备位最大关节误差（度） 左 %.2f  右 %.2f。' %
          (*(info['gap_mm'][a] for a in ARMS),*(info['max_error_deg'][a] for a in ARMS)),flush=True)
    print('路径预演  '+'  '.join(label+('通过' if paths[a]['clear'] else '未通过')
                                for a,label in zip(ARMS,('左先 ','右先 '))),flush=True)
    if not any(path['clear'] for path in paths.values()):
        reasons = sorted({warning for path in paths.values() for leg in path['legs']
                          for warning in leg['warnings']})
        raise Halt('两条回位路径均未通过预演  '+', '.join(reasons))
    if info['warnings']:
        raise Halt('实测起点未通过检查  '+', '.join(info['warnings']))
    return next_move(state,goal,geom,paths)


def approach(ctrl, goal, report, settle):
    """One reviewed Cartesian segment, then re-observe and replan from feedback."""
    for step in range(MAX_STEPS+1):
        state = ctrl.state()
        args = inspect(state,goal,ctrl.geometry,report)
        if args is None:
            final = settle()
            if not assess(final,goal,ctrl.geometry)['ready']:
                raise Halt('停稳复测未通过')
            report['settled'] = assess(final,goal,ctrl.geometry)
            return
        if step == MAX_STEPS:
            raise Halt('已达准备阶段分段上限')
        arm = args[0]
        peer = 'right' if arm == 'left' else 'left'
        ctrl.client.arm,ctrl.client.frame = arm,ARM_FRAMES[arm]
        print(f'准备阶段第 {step+1} 段，工作站 {arm}。检查空爪、人员撤离、线缆、桌面及整段路径。',flush=True)
        result = ctrl.dispatch('move',args)
        if result.get('reached') is not True or result.get('status') != 'review_completed':
            raise Halt('动作未确认到位，停止准备')
        post = ctrl.view()
        if errors(post,goal)[arm] >= errors(state,goal)[arm]-.05:
            raise Halt('未向准备位有效收敛，停止准备')
        if np.max(np.abs(np.degrees(np.subtract(post['joints_rad'][peer],
                                                 state['joints_rad'][peer])))) > .2:
            raise Halt('另一臂出现漂移，停止准备')


def attended(station, world, out, goal, report, socket):
    from bench_video import TrialVideo
    import bench_video
    if Path(bench_video.__file__).resolve() != station/'bench_video.py':
        raise Halt('录像组件来源不符')
    cancel = Event()
    folder = out/'recording'
    folder.mkdir()
    with TrialVideo(folder,cancel.set) as video:
        video.check()
        if any(video.stats[VIDEO[key]]['device'] != camera[1] for key,camera in CAMERAS.items()):
            raise Halt('三路相机映射有变化')
        peer = Peer(socket,station,video,cancel)
        client = Feed(peer,dict(R5_MAX_DECISIONS=MAX_STEPS,R5_POLICY_SECONDS=900),cancel)
        def review(row, images, timeout):
            if row['operation'] != 'move' or len(row['targets']) != 1:
                raise Halt('准备阶段仅允许单臂位姿动作')
            note = terminal_review(row,images,min(timeout,25))
            confirm_hold(station,world,client.packet)
            rows = r5_capture.state(station,world,include_command=True)
            if any(row['mode'] != 'holding' for row in rows.values()):
                raise Halt('复核后保持状态改变')
            current = measured(rows)
            if assess(current,goal,ctrl.geometry)['warnings']:
                raise Halt('复核后起点检查失败')
            return note
        ctrl = CupController(client,out,world,review)
        try:
            approach(ctrl,goal,report,lambda:measured(stable(station,world,'holding')))
            peer.check()
        finally:
            report.update(submitted=client.attempts,confirmed=client.confirmed,unknown=client.uncertain)
    report['video'] = video_index(json.loads((folder/'recording.json').read_bytes()))
    if cancel.is_set():
        raise Halt('准备阶段已中断')


def verify_settled(station, state, geom, report):
    goal = reference(station, registered=True)
    if not assess(state,goal,geom)['ready']:
        raise Halt('双臂停稳复测未到登记位置')
    report['initial_pose'] = str(station / INITIAL_POSE)


def run(station, out, execute, report):
    world = StationWorld(station)
    goal = reference(station, registered=True)
    report.update(target_source=str(station / INITIAL_POSE), target_sha256=REGISTERED_SHA256,
                  target_deg={arm:np.degrees(q).tolist() for arm,q in goal.items()},
                  tolerance_deg=RETURN_POSE_ERROR_DEG)
    socket = Path(f'/run/user/{os.getuid()}/r5-bench/host.sock')
    mode = 'holding' if socket.exists() else 'disabled'
    state = measured(stable(station,world,mode))
    geom = geometry()
    args = inspect(state,goal,geom,report)
    if not execute:
        return 'at_reference' if args is None else 'preview_only'
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise Halt('需要现场交互终端')
    if mode == 'disabled':
        raise Halt('只读预演通过，尚未移动。需要已由现场核验、静止保持的 v3 Host。本脚本不使能。')
    identity = socket.stat()
    if not socket.is_socket() or socket.is_symlink() or identity.st_uid != os.getuid():
        raise Halt('工作站 Host 来源不符')
    if args is None:
        verify_settled(station,state,geom,report)
        return 'at_reference'
    print('仅准备双臂，不运行套杯。模型无法检查杯子、人体和线缆。请从工作区外核实全程净空、空夹爪、急停和现场值守。',flush=True)
    print('确认仅进入逐段复核请输入 PREPARE，其他输入或超时退出。',flush=True)
    if not select.select([sys.stdin],[],[],60)[0] or sys.stdin.readline().strip() != 'PREPARE':
        raise Halt('已取消')
    if not os.path.samestat(identity,socket.stat()):
        raise Halt('工作站 Host 已变更')
    attended(station,world,out,goal,report,socket)
    if not os.path.samestat(identity, socket.stat()):
        raise Halt('准备结束前 Host 已变更')
    settled = measured(stable(station,world,'holding'))
    verify_settled(station,settled,geom,report)
    return 'at_reference'


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False,description='双臂准备位检查与独立分段准备')
    parser.add_argument('--station',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check-only',action='store_true',help='只读检查和路径预演（默认）')
    group.add_argument('--prepare',action='store_true',help='在已保持的 v3 Host 下逐段复核准备，不启动任务')
    options = parser.parse_args()
    station,out = options.station.resolve(),options.output.resolve()
    sys.path.append(str(station))
    os.umask(0o077)
    out.mkdir(parents=True,exist_ok=False)
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    report = dict(reference=[SESSION,STAMP],checks=[],model_calls=0,submitted=0,confirmed=0,
                  unknown=False,experiment_started=False,mode='prepare' if options.prepare else 'read_only')
    try:
        report['status'] = run(station,out,options.prepare,report)
        if report['status']=='at_reference':
            print('实测姿态符合准备位。未启动实验，启动前须重新核验。')
            return 0
        print('只读预演已通过，尚未到达准备位。没有发送动作。')
        return 3
    except (Exception,KeyboardInterrupt) as exc:
        report.update(status='stopped',reason=f'{type(exc).__name__} {exc}')
        print('准备停止。'+report['reason'],file=sys.stderr)
        return 2
    finally:
        v5.write(out/'preparation.json',report)
        print(f"已提交 {report['submitted']} 段，已确认 {report['confirmed']} 段。记录 {out}")
        if report['unknown']:
            print('下发结果未知，禁止重试，请现场核实。')
        print('程序不会改变 Host 的使能状态。保持期间请勿进入工作区。')


if __name__ == '__main__':
    raise SystemExit(main())
