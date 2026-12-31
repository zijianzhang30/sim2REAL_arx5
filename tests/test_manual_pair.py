"""Synthetic eyes, socket and actuators only. No real session or devices."""
import json
import time
from unittest.mock import patch
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest
from harnesses.biforge import manual_pair as manual, manual_panel as panel
from test_v5_bridge import pair,config
from test_prepare_pair import set_pair,moves

REQUEST = dict(arm='left',axis='Z',delta=2)


def test_two_distinct_manual_turns(pair):
    host,ctrl=pair
    set_pair(host,ctrl)
    before=ctrl.state()
    for a in ('left','right'):
        old=before['tcp'][a]
        x,q=ctrl.world.convert(a,old['xyz'],old['quat_wxyz'],to_base=True)
        audit={}
        after=manual.one_step(ctrl,dict(REQUEST,arm=a),before,audit)
        assert audit['settled'] and audit['observation_id']!=audit['post']
        nxt=after['tcp'][a]
        xx,qq=ctrl.world.convert(a,nxt['xyz'],nxt['quat_wxyz'],to_base=True)
        assert np.allclose(np.subtract(xx,x),[0,0,.002],atol=1e-6)
        assert abs(np.dot(q,qq))==pytest.approx(1.)
        before=after
    assert moves(host)==['left','right'] and ctrl.review.call_count==2


@pytest.mark.parametrize('axis', ['RX','RY','RZ'])
def test_rotation_keeps_native_tcp_fixed(pair,axis):
    host,ctrl=pair
    angles,_=set_pair(host,ctrl)
    angles['left'][4]=.32
    s=ctrl.state()
    args,path=manual.plan(ctrl.world,ctrl.geometry,s,dict(REQUEST,axis=axis,delta=1))
    a,x,q=args
    ox,oq=ctrl.world.convert(a,s['tcp'][a]['xyz'],s['tcp'][a]['quat_wxyz'],to_base=True)
    nx,nq=ctrl.world.convert(a,x,q,to_base=True)
    assert np.allclose(nx,ox) and np.degrees(2*np.arccos(abs(np.dot(nq,oq))))==pytest.approx(1.)
    assert path['clear'] and not moves(host)


@pytest.mark.parametrize('change',[dict(axis='jog'),dict(arm='both'),dict(arm='can1'),dict(delta=True),
    dict(delta=3),dict(delta=0),dict(delta=2.0),dict(delta=5,axis='RX'),dict(target=[1,2,3]),dict(approve=True)])
def test_strict_schema(change):
    with pytest.raises(manual.Halt): manual.validate_request(dict(REQUEST,**change))


@pytest.mark.parametrize('mode',['contact','lost','drift','gripper','decline','changed','invalid_ik'])
def test_stops(pair,mode,monkeypatch):
    host,ctrl=pair
    angles,_=set_pair(host,ctrl,fold=mode=='contact')
    if mode=='lost':host.fault='lost'
    if mode=='drift':host.fault='peer_drift'
    if mode=='gripper':host.opening['left']=.25
    if mode=='decline':ctrl.review.return_value=' '
    before=ctrl.state()
    if mode=='changed':angles['left'][1]+=.03
    if mode=='invalid_ik':monkeypatch.setattr(manual.Reach,'check',lambda *args: None)
    with pytest.raises(manual.Halt):
        manual.one_step(ctrl,dict(REQUEST,axis='RY') if mode=='invalid_ik' else REQUEST,before,{})
    assert len(moves(host))==int(mode in ('lost','drift'))
    if mode=='lost':assert ctrl.client.uncertain and ctrl.client.stopped.is_set()


def test_locked_to_one_mode(tmp_path):
    tmp_path.chmod(0o700)
    with manual.exclusive(tmp_path):
        with pytest.raises(manual.Halt):
            with manual.exclusive(tmp_path):pass
    with manual.exclusive(tmp_path):pass


def test_no_queue_replay_or_stale_session(tmp_path):
    tmp_path.chmod(0o700)
    nonce='a'*32
    body=dict(nonce=nonce,proposal=REQUEST)
    with pytest.raises(manual.Halt):panel.submit(tmp_path,body)
    manual.publish(tmp_path,'ready',nonce=nonce,number=1,deadline=time.monotonic()+30)
    def send(_):
        try:
            result=panel.submit(tmp_path,body)
            assert result['dispatched'] is False
            return 1
        except (manual.Halt,FileExistsError):
            return 0
    with ThreadPoolExecutor(6) as pool:
        assert sum(pool.map(send,range(10)))==1
    path=tmp_path/('step-'+nonce)
    assert json.loads(path.read_bytes())['proposal']==REQUEST
    assert panel.session(tmp_path)['phase']=='review'
    manual.publish(tmp_path,'ready',nonce='b'*32,number=2,deadline=time.monotonic()+30)
    with pytest.raises(manual.Halt):panel.submit(tmp_path,body)
    manual.publish(tmp_path,'ready',nonce=nonce,number=3,deadline=time.monotonic()-1)
    assert panel.session(tmp_path)['phase']=='expired'
    with pytest.raises(manual.Halt):panel.submit(tmp_path,body)


def test_no_control_without_attended_host(tmp_path):
    with patch.object(manual.sys.stdin,'isatty',return_value=False),patch.object(manual,'Peer') as peer:
        with pytest.raises(manual.Halt):manual.run(tmp_path,tmp_path,tmp_path,{})
    peer.assert_not_called()


def test_no_progress_does_not_complete(pair):
    host,ctrl=pair
    set_pair(host,ctrl,freeze=True)
    with pytest.raises(manual.Halt,match='进度'):
        manual.one_step(ctrl,REQUEST,ctrl.state(),{})
    assert len(moves(host))==1


def test_real_web_mailbox_to_mock_host(pair,tmp_path,monkeypatch):
    host,ctrl=pair
    set_pair(host,ctrl)
    ctrl.client.peer.recorder.check()
    tmp_path.chmod(0o700)
    before=ctrl.state()
    def inject_once(*args):
        event=panel.session(tmp_path)
        assert event['phase']=='ready'
        response=panel.submit(tmp_path,dict(nonce=event['nonce'],proposal=REQUEST))
        assert response['accepted_for_review'] and not response['dispatched']
        assert not ctrl.review.called and not moves(host)
        return [],[],[]
    monkeypatch.setattr(manual.select,'select',inject_once)
    row=manual.offer(tmp_path,ctrl.client,1)
    assert row==REQUEST and panel.session(tmp_path)['phase']=='review'
    assert not list(tmp_path.glob('step-*'))
    ctrl.review.return_value='mock station only'
    manual.one_step(ctrl,row,before,{})
    assert ctrl.review.call_count==1 and moves(host)==['left']


def test_proposal_after_expiry_never_reaches_review(pair,tmp_path,monkeypatch):
    host,ctrl=pair
    tmp_path.chmod(0o700)
    def stale(*args):
        event=panel.session(tmp_path)
        payload=dict(nonce=event['nonce'],proposal=REQUEST,expires=time.monotonic()-1)
        (tmp_path/('step-'+event['nonce'])).write_text(json.dumps(payload))
        return [],[],[]
    monkeypatch.setattr(manual.select,'select',stale)
    with pytest.raises(manual.Halt,match='失效'):
        manual.offer(tmp_path,ctrl.client,1)
    assert not moves(host) and not ctrl.review.called


@pytest.mark.parametrize('fold,mode,expected',[
    (True,'disabled','inspect_only'), (True,'holding','inspect_only'),
    (False,'disabled','inspect_only'), (False,'holding','review')])
def test_manual_entry_is_independent_of_trial(pair,fold,mode,expected):
    host,ctrl=pair
    set_pair(host,ctrl,fold=fold)
    state=ctrl.state()
    with patch('harnesses.biforge.ready_pose.start_check',side_effect=AssertionError('trial entry')), \
         patch('harnesses.biforge.ready_pose.require_current',side_effect=AssertionError('trial hold')):
        outcome=manual.manual_entry(state,ctrl.geometry,mode)
        assert outcome['mode']==expected
        if fold:
            assert outcome['evidence']['warnings']
            with pytest.raises(manual.Halt): manual.plan(ctrl.world,ctrl.geometry,state,REQUEST)
    assert not moves(host)


def test_folded_manual_inspection_without_host_or_request(pair,tmp_path):
    host,ctrl=pair
    set_pair(host,ctrl,fold=True)
    s=ctrl.state()
    report={}
    with patch.object(manual.sys.stdin,'isatty',return_value=True),patch.object(manual.sys.stdout,'isatty',return_value=True), \
         patch.object(manual,'verify_model'), patch.object(manual,'stable'),patch.object(manual,'measured',return_value=s), \
         patch.object(manual,'attended') as enter,patch.object(manual,'offer') as offer:
        manual.run(tmp_path,tmp_path,tmp_path,report)
    assert report['status']=='inspect_only'
    assert report['initial']['evidence']['clear'] is False
    enter.assert_not_called()
    offer.assert_not_called()
    assert not moves(host)
