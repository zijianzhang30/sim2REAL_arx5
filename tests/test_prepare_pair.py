"""Offline only. A fake v3 host follows each reviewed Cartesian endpoint."""
from copy import deepcopy
from unittest.mock import patch
import numpy as np
import pytest
from simpleharness.adapters.llm4robot.r5_kinematics import Reach,forward,quaternion
from harnesses.biforge import prepare_pair as prep, ready_pose as ready
from harnesses.biforge.v5_bridge import Halt
from test_v5_bridge import pair,config


def test_preparation_uses_paired_endpoint_readback():
    row = dict(tcp={}, joints=[0.] * 6, opening=0., measured=-.009875, command=-.010691)
    state = ready.measured({'right': row})
    assert state['opening']['right'] == state['right']['command'] == 0.
    assert row['command'] == -.010691 and row['measured'] == -.009875
    with pytest.raises(ValueError):
        ready.measured({'right': dict(row, command=-.025)})


def test_trial_never_substitutes_another_origin(pair, tmp_path, monkeypatch):
    from hashlib import sha256
    host, ctrl = pair
    angles, _ = set_pair(host, ctrl)
    monkeypatch.setattr(ready, 'historical_reference', lambda station: angles)
    path = tmp_path / ready.INITIAL_POSE
    with pytest.raises(Halt, match='缺少'):
        ready.reference(tmp_path, registered=True)
    state = ctrl.state()
    ready.remember_initial(tmp_path, state, angles, ctrl.geometry, tmp_path)
    monkeypatch.setattr(ready, 'REGISTERED_SHA256', sha256(path.read_bytes()).hexdigest())
    report = {}
    prep.verify_settled(tmp_path, state, ctrl.geometry, report)
    assert report['initial_pose'] == str(path)
    path.write_bytes(path.read_bytes()+b' ')
    with pytest.raises(Halt, match='变化'):
        prep.verify_settled(tmp_path, state, ctrl.geometry, report)
    assert not moves(host)


def test_initial_pose_requires_both_arms_and_is_not_overwritten(pair, tmp_path, monkeypatch):
    host, ctrl = pair
    angles, _ = set_pair(host, ctrl)
    monkeypatch.setattr(ready, 'historical_reference', lambda station: angles)
    state = ctrl.state()
    for arm in ready.ARMS:
        state['joints_rad'][arm] = angles[arm].tolist()
    off_target = deepcopy(state)
    off_target['joints_rad']['right'][1] += np.deg2rad(4)
    with pytest.raises(Halt):
        ready.remember_initial(tmp_path, off_target, angles, ctrl.geometry, tmp_path)
    path = tmp_path / ready.INITIAL_POSE
    assert not path.exists()
    state['joints_rad']['left'][1] += np.deg2rad(.1)
    ready.remember_initial(tmp_path, state, angles, ctrl.geometry, tmp_path)
    first = path.read_bytes()
    saved = ready.reference(tmp_path)
    assert np.allclose(saved['left'], state['joints_rad']['left'])
    state['joints_rad']['right'][1] += np.deg2rad(.2)
    ready.remember_initial(tmp_path, state, saved, ctrl.geometry, tmp_path)
    assert path.read_bytes() == first


@pytest.mark.parametrize('opening,command,allowed', [
    (.01021, .00075, True),
    (.05, .05, True),
    (.05001, 0., False),
    (0., .05001, False),
])
def test_near_closed_limit(pair, opening, command, allowed):
    host, ctrl = pair
    set_pair(host, ctrl)
    state = ctrl.state()
    state['opening']['left'] = opening
    state['left']['command'] = command
    result = ready.start_check(state, ctrl.geometry)
    assert result['clear'] is allowed
    assert ('left_gripper_not_near_closed' in result['warnings']) is not allowed

def set_pair(host,ctrl,fold=False,freeze=False):
    angles={a:np.array([0.,.31,.12,.12,0.,0.]) if not fold else np.radians([0.,-.16,.14,-13.3,.05,-.66])
            for a in ready.ARMS}
    original=host.observe
    host.opening=dict(left=0.,right=0.)
    def observe():
        packet=original()
        for a,q in angles.items():
            pos,R=forward(q)
            t=host.world.transforms[a]
            x,r=host.world.convert(a,t[:3,:3]@pos+t[:3,3],quaternion(t[:3,:3]@R),to_base=True)
            packet['state'][a].update(joints_deg=np.degrees(q).tolist(),tcp_position_m=x,tcp_quaternion_wxyz=r)
        return packet
    host.observe=observe
    rpc=host.rpc
    def handle(tool,req):
        if tool!='v3.cap_move_to_pose':
            return rpc(tool,req)
        host.calls.append((tool,req))
        assert req['observation_id']==host.last['observation_id']
        target,=req['targets']
        a=target['arm']
        pose=target['target_pose']
        x,r=host.world.convert(a,pose['position'],pose['quaternion_wxyz'])
        q=Reach(ctrl.view(),a).check(x,r)
        deg=np.degrees(q-angles[a])
        assert max(abs(deg))<=6.00001 and np.linalg.norm(deg)<=8.25001
        if not freeze:
            angles[a]=q
        if host.fault=='peer_drift':
            angles['right' if a=='left' else 'left'][0]+=.01
        if host.fault=='lost':
            return dict(ok=False,status='outcome_unknown')
        return dict(ok=True,status='review_completed',observation=observe(),
            receipt=dict(arms={a:dict(channel=ready.CHANNEL[a],frame=pose['frame'],
                                      control_state='holding',settle=dict(settled=True))}))
    host.rpc=handle
    return angles,{a:q+np.deg2rad([0,10,0,0,0,0]) for a,q in angles.items()}

def moves(host):
    return [req['targets'][0]['arm'] for tool,req in host.calls if tool.startswith('v3.')]

def test_two_arms_then_stop(pair):
    host,ctrl=pair
    angles,goal=set_pair(host,ctrl)
    report={'checks':[]}
    prep.approach(ctrl,goal,report,ctrl.view)
    assert moves(host)==['left','left','right','right']
    assert ctrl.review.call_count==4 and report['settled']['ready']
    assert all(np.allclose(angles[a],goal[a]) for a in angles)

def test_already_ready_skips_dispatch_and_settle_rechecks(pair):
    host,ctrl=pair
    angles,_=set_pair(host,ctrl)
    def drift():
        state=deepcopy(ctrl.view())
        state['joints_rad']['left'][1]+=.15
        return state
    with pytest.raises(Halt,match='停稳'):
        prep.approach(ctrl,deepcopy(angles),{'checks':[]},drift)
    assert not moves(host) and not ctrl.review.called

@pytest.mark.parametrize('mode',['folded','gripper','lost','no_progress','declined','peer_drift'])
def test_stop_no_retry(pair,mode):
    host,ctrl=pair
    angles,goal=set_pair(host,ctrl,fold=mode=='folded',freeze=mode=='no_progress')
    if mode=='gripper':host.opening['left']=.7
    if mode in ('lost','peer_drift'):host.fault=mode
    if mode=='declined':ctrl.review.return_value=''
    with pytest.raises(Halt):
        prep.approach(ctrl,goal,{'checks':[]},ctrl.view)
    assert len(moves(host))==(1 if mode in ['lost','no_progress','peer_drift'] else 0)
    if mode=='lost':assert ctrl.client.uncertain

def test_preview_does_not_open_motion_peer(tmp_path):
    with patch.object(prep,'StationWorld'),patch.object(prep,'reference'),patch.object(prep,'stable'), \
         patch.object(prep,'measured'),patch.object(prep,'inspect',return_value=['left']), \
         patch.object(prep,'attended') as start:
        assert prep.run(tmp_path,tmp_path,False,{})=='preview_only'
        start.assert_not_called()

def test_expired_peer_or_readback_cannot_be_ready():
    with patch.object(ready.r5_capture,'state',return_value={'left':{'mode':'disabled'}}):
        with pytest.raises(Halt):ready.stable(None,None,'holding')

def test_invalid_or_out_of_travel_values():
    for q in [[0.]*5,[0.,float('nan'),0,0,0,0],[0,-.2,0,0,0,0]]:
        with pytest.raises(Halt):ready.checked_joints(q)

def test_trial_uses_measured_start_without_historical_record(pair):
    host,ctrl=pair
    angles,goal=set_pair(host,ctrl)
    report={}
    with patch.object(ready,'reference',side_effect=AssertionError('history not needed')), \
            patch.object(ready,'verify_model'),patch.object(ready,'stable'), \
            patch.object(ready,'measured',side_effect=lambda rows:ctrl.state()):
        assert not ready.assess(ctrl.state(),goal,ctrl.geometry)['ready']
        ready.require_current(None,None,ctrl.geometry,report)
        assert report['held_start_check']['clear']
        angles['left'][:]=np.radians([0.,-.16,.14,-13.3,.05,-.66])
        with pytest.raises(Halt,match='left_self'):
            ready.require_current(None,None,ctrl.geometry,report)
        assert not report['held_start_check']['clear']
    assert not moves(host)


def test_disabled_start_does_not_load_historical_reference(pair,tmp_path):
    from harnesses.biforge import v5_trial as trial
    host,ctrl=pair
    _,goal=set_pair(host,ctrl)
    state=ctrl.state()
    assert not ready.assess(state,goal,ctrl.geometry)['ready']
    with patch.object(ready,'reference',side_effect=AssertionError('history not needed')), \
         patch.object(trial,'verify_model'),patch.object(trial,'PassiveSnapshot'), \
         patch.object(trial.v5,'Preview',return_value=ctrl),patch.object(trial,'passive'):
        sweep,_,_=trial.check_start({'config':{}},tmp_path,tmp_path)
    assert sweep['clear'] and 'ready_pose' not in sweep
    assert not moves(host)
