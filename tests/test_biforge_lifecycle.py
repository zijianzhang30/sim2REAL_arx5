"""Offline lifecycle and calibrated view tests. Never access a workstation."""
import json
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
from test_v5_bridge import pair, config
from harnesses.biforge import trial_return as home, v5_trial as trial, v5_rgbd as depth
from harnesses.biforge.v5_bridge import Halt


def finished():
    return dict(phase='attended_trial',status='stopped_unverified',reason='finish',
                stop_reason='finish',pending_grip=False,recording_verified=True,outcome_unknown=False,
                dispatched_actions=1,confirmed_receipts=1,start_observation_id='123',
                initial_pose_sha256=home.pose.REGISTERED_SHA256)


@pytest.mark.parametrize("change",[
    dict(phase='disabled_preflight'),dict(status='interrupted'),dict(stop_reason='timeout'),
    dict(reason='native_end'),dict(recording_verified=False),dict(outcome_unknown=True),
    dict(confirmed_receipts=0),dict(pending_grip=True),dict(start_observation_id=None),
    dict(initial_pose_sha256='changed')])
def test_no_reset_on_ambiguous_outcome(change):
    result={}
    with patch.object(home,'preview') as preview,patch.object(home.subprocess,'run') as run:
        home.finish(None,dict(finished(),**change),result)
    assert result['status']=='skipped'
    preview.assert_not_called()
    run.assert_not_called()


def test_no_reset_on_decline_or_moved_arm(tmp_path):
    result={}
    before=dict(joints_rad={a:[0.]*6 for a in home.pose.ARMS},calibration={},goal_rad={a:[0.]*6 for a in home.pose.ARMS})
    with patch.object(home,'preview',return_value=before) as preview, \
         patch.object(home,'approve',return_value=False) as approval,patch.object(home.subprocess,'run') as run:
        home.finish(tmp_path,finished(),result)
        assert result['status']=='cancelled'
        approval.return_value=True
        preview.side_effect=[before,dict(before,calibration={'changed':1})]
        with pytest.raises(Halt):
            home.finish(tmp_path,finished(),result)
        run.assert_not_called()


def test_reset_not_retried_on_failure(tmp_path):
    before=dict(joints_rad={a:[0.]*6 for a in home.pose.ARMS},calibration={},goal_rad={a:[0.]*6 for a in home.pose.ARMS})
    result={}
    with patch.object(home,'preview',return_value=before),patch.object(home,'approve',return_value=True), \
         patch.object(home.pose,'errors',return_value={'left':0,'right':0}), \
         patch.object(home.subprocess,'run',side_effect=OSError('no response')) as run:
        with pytest.raises(OSError):
            home.finish(tmp_path,finished(),result)
        assert result['status']=='return_requested'
        run.assert_called_once()


def fake_camera():
    return depth.Camera([[480,0,320],[0,480,200],[0,0,1]],np.eye(4),640,480)


def test_native_registration_holes_and_zbuffer():
    camera=fake_camera()
    profile=dict(serial=depth.sensor.SERIAL,uri='2bc5/0614@fixture',height=400,width=640,
                 unit_mm=1,fps=15,depth_D=[0]*5,depth=[480,480,320,200],R=np.eye(3).ravel().tolist(),
                 t_mm=[0]*3,color_D=[0]*5,color=[200,200,320,200])
    d=np.full((400,640),np.nan)
    d[200,320:322]=[.7,.6]
    rgb=np.full((480,640,3),77,np.uint8)
    image,z,meta=depth.register(rgb,d,profile,camera,depth.rectification(camera,np.zeros(5)))
    assert z[200,320]==pytest.approx(.6) and np.isfinite(z).sum()==1
    assert np.array_equal(image[200,320],rgb[200,320]) and meta['distortion']==[0.]*5


def test_reference_landmarks_and_invalid_table():
    cam=fake_camera()
    world=SimpleNamespace(files={'survey':'fixture'})
    points=[[r,c,.8,*cam.back_project((r,c),.8)] for r,c in [(10,10),(400,200),(240,500)]]
    record=dict(station_files=world.files,profile={},independent=True,synthetic=False,points=points)
    assert depth.validate_landmarks(cam,{},world,record)<1e-6
    points[1][-1]+=.01
    with pytest.raises(ValueError):
        depth.validate_landmarks(cam,{},world,record)
    z=np.full((480,640),.8)
    assert depth.table_check(cam,z)['within_5mm']
    assert not depth.table_check(cam,z+np.arange(640)*.0001)['within_5mm']


def test_no_reuse_after_failed_capture(tmp_path):
    src=Mock(camera=fake_camera())
    src.capture.return_value=(None,np.full((480,640),.8),{})
    (tmp_path/'rgbd').mkdir()
    a=depth.DepthAccess(src)
    a.update(dict(observation_id='1'),tmp_path)
    assert a.read('1','depth','overview').shape==(480,640)
    src.capture.side_effect=ValueError('stale')
    with pytest.raises(ValueError):
        a.update(dict(observation_id='2'),tmp_path)
    with pytest.raises(ValueError):
        a.read('1','depth','overview')


@pytest.mark.parametrize('mode',['rgb','rgbd','preflight_failed','interrupted','bad_video'])
def test_full_mock_bench_lifecycle(pair,tmp_path,monkeypatch,mode):
    host,ctrl=pair
    out=tmp_path/'trial'
    seq=[]
    rgbd=mode in ('rgbd','preflight_failed')
    args=SimpleNamespace(station=tmp_path,output=out,execute=True,continuous=True,rgbd=rgbd)
    class Video:
        def __init__(self,folder,cancel):
            self.folder=folder
            self.stats={key:dict(device=trial.CAMERAS[a][1],frames=5,fresh=5,duplicates=0,
                                  verified_packets=5) for a,key in trial.VIDEO.items()}
        def check(self): pass
        def __enter__(self):
            seq.append('video')
            return self
        def __exit__(self,*exc):
            seq.append('sealed')
            trial.v5.write(self.folder/'recording.json',dict(statistics=self.stats,errors=[],
                           status='failed' if mode=='bad_video' else 'verified',fps=10))
    monkeypatch.setitem(sys.modules,'bench_video',SimpleNamespace(__file__=str(tmp_path/'bench_video.py'),TrialVideo=Video))
    def shell(cmd,**kwargs):
        if 'harnesses.biforge.prepare_pair' in cmd:
            seq.append('prepare')
        else:
            assert cmd==[str(tmp_path/'station'),'reset'] and seq[-1]=='sealed'
            seq.append('reset')
        return SimpleNamespace(returncode=0)
    def current(station,world,geom,report,*,at_initial):
        assert at_initial
        report['initial_pose_sha256']=home.pose.REGISTERED_SHA256
        if seq[-1]=='reset':
            seq.append('verified')
    def preflight(*args,**kwargs):
        if mode=='preflight_failed':
            raise ValueError('table')
        return dict(checks_passed=True,station_files=host.world.files,profile={})
    def capture(packet,folder):
        (folder/'rgbd').mkdir()
        cam=fake_camera()
        return np.zeros((480,640,3),np.uint8),np.full((480,640),.8,np.float32),dict(
            distortion=[0]*5,intrinsic_matrix=cam.intrinsics.tolist(),extrinsic_matrix=np.diag([1,-1,-1,1]).tolist())
    source=Mock(camera=fake_camera())
    source.capture.side_effect=capture
    class Planner:
        service_tier='priority'
        def __init__(self,*args,**kwargs): pass
        def close(self): pass
        def __call__(self,item,*unused):
            data=json.loads(item[0])
            seq.append('model')
            turn=data['turn']
            assert data['turns_left']==121-turn and data['capabilities']['depth']==rgbd
            self.usage=dict(totalTokens=turn*100)
            if mode=='interrupted':
                raise KeyboardInterrupt
            if turn==1 and rgbd:
                yield """f=robo.observe()
p=f.pixel_to_3d(200,320)
assert np.allclose(f.calibration.project(p),(200,320,.8))
assert np.allclose(f.xyz()[200,320],p)
assert f.heightmap(p[:2]).z.shape==(41,41)
assert not hasattr(robo.observe('left_wrist'),'depth')
print('depth_ok')
# END_CELL"""
            elif turn==1+int(rgbd):
                if rgbd:
                    assert 'depth_ok' in data['output']
                yield '# CLEAR left gripper fixture space clear and empty both sides\nrobo.gripper("left",.8)\n# END_CELL'
            else:
                yield 'FINISH'
    peek=dict(calibration={},joints_rad={},goal_rad={a:[0.]*6 for a in home.pose.ARMS})
    monkeypatch.setattr(trial,'subprocess',SimpleNamespace(run=shell))
    monkeypatch.setattr(home,'subprocess',SimpleNamespace(run=shell))
    monkeypatch.setattr(home,'preview',lambda *a:peek)
    monkeypatch.setattr(home.pose,'errors',lambda *a:dict(left=0,right=0))
    monkeypatch.setattr(home,'approve',lambda:True)
    monkeypatch.setattr(trial,'Peer',lambda *a:ctrl.client.peer)
    monkeypatch.setattr(trial,'mark_start',lambda *a:seq.append('mark'))
    monkeypatch.setattr(trial,'confirm_hold',lambda *a:None)
    monkeypatch.setattr(trial,'require_current',current)
    monkeypatch.setattr(home.pose,'require_current',current)
    monkeypatch.setattr(trial.v5,'Planner',Planner)
    monkeypatch.setattr(depth,'diagnose',preflight)
    monkeypatch.setattr(depth,'Overview',lambda *a:source)
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    monkeypatch.setattr(sys.stdout,'isatty',lambda:True)
    if mode in ('interrupted','preflight_failed'):
        with pytest.raises(KeyboardInterrupt if mode=='interrupted' else Halt):
            trial.run(args)
        assert 'reset' not in seq
        if mode=='preflight_failed':
            assert not seq
        return
    report=trial.run(args)
    if mode=='bad_video':
        assert 'reset' not in seq and report['status']=='interrupted'
        return
    assert report['model_calls']==2+int(rgbd) and report['total_tokens']==100*report['model_calls']
    assert report['dispatched_actions']==1 and report['recording_verified']
    assert report['reference_turns']==40 and report['replies']==120
    assert 'Up to 120 Cells' in (out/'L1-04/guide.txt').read_text()
    assert seq==['prepare','video','mark']+['model']*report['model_calls']+['sealed','reset','verified']
    assert json.loads((out/'return.json').read_text())['status']=='at_initial'


@pytest.mark.parametrize('fold',[True,False])
def test_return_sweep_includes_actual_start(pair,fold):
    from test_prepare_pair import set_pair
    host,ctrl=pair
    start,_=set_pair(host,ctrl,fold=fold)
    state=ctrl.state()
    end={a:np.radians([0.,11.,2.,8.5,0.,-1.]) for a in home.pose.ARMS}
    if fold:
        with pytest.raises(Halt,match='净空'):
            home.route(state,start,end,ctrl.geometry)
    else:
        check=home.route(state,start,end,ctrl.geometry)
        assert check['clear'] and check['samples']>10
    assert not any(name.startswith('v3.') for name,args in host.calls)
