"""No hardware or model calls. Exercise the real Cell sandbox and v3 socket framing."""
import json
import os
from pathlib import Path
from socketserver import UnixStreamServer, StreamRequestHandler
from threading import Thread, Event
from time import time_ns
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image
import pytest

from aspire_review import CAMERAS,ARM_FRAMES
from workbench_arms import ARM_CHANNELS
from simpleharness.adapters.llm4robot.r5_kinematics import forward, quaternion
from harnesses.biforge import v5_bridge as bridge, v5_trial as trial, v5
from test_biforge_v5 import station


@pytest.fixture(scope="module")
def config():
    return v5.reference()


class Host:
    def __init__(self, root):
        self.root=root/"analysis/hosts/fixture"
        self.root.mkdir(parents=True)
        self.world=station(root)
        self.calls=[]
        self.opening={"left":.1,"right":.1}
        self.info=dict(ok=True,protocol=3,motion_profile=bridge.PROFILE,motion_enabled=True,
                       motion_frames=ARM_FRAMES)
        self.fault=None
        self.q=[.2,-.2,.4,-.25,-.1,.1]
        self.last=None

    def observe(self):
        stamp=time_ns()
        state={}
        x, rot=forward(self.q)
        for arm, channel in ARM_CHANNELS.items():
            t=self.world.transforms[arm]
            xyz,q=self.world.convert(arm,t[:3,:3]@x+t[:3,3],quaternion(t[:3,:3]@rot),to_base=True)
            state[arm]=dict(channel=channel,frame=ARM_FRAMES[arm],joints_deg=np.degrees(self.q).tolist(),
                         tcp_position_m=xyz,tcp_quaternion_wxyz=q,gripper_next_opening_bounds=[0.,1.],
                         gripper_measured_normalized=self.opening[arm],gripper_command_normalized=self.opening[arm])
        images={}
        for i,(name,tag) in enumerate(CAMERAS.items()):
            path=self.root/f"{stamp}_{tag}.jpg"
            Image.new("RGB",(64,48),(30*len(self.calls),i*30,50)).save(path)
            images[name]=str(path)
        self.last=dict(observation_id=str(stamp),timestamp_s=stamp/1e9,images=images,
                       state=state,camera_mode="rgb")
        return self.last

    def rpc(self,tool,args):
        self.calls.append((tool,args))
        if tool=="capabilities":
            return self.info
        if tool=="observe":
            return dict(ok=True,observation=self.observe())
        assert tool in ("v3.cap_set_gripper","v3.cap_move_to_pose")
        assert args["observation_id"]==self.last["observation_id"]
        target,=args["targets"]
        arm=target["arm"]
        if tool=="v3.cap_set_gripper":
            self.opening[arm]=target["position"]
        else:
            assert target["target_pose"]["frame"]==ARM_FRAMES[arm]
            assert np.allclose(target["target_pose"]["position"],self.last["state"][arm]["tcp_position_m"])
            if self.fault=="post_release_translation":
                self.q[0]+=.05
        if self.fault=="lost":
            return dict(ok=False,status="outcome_unknown")
        post=self.last if self.fault=="stale" else self.observe()
        receipt=dict(control_state="holding",channel=ARM_CHANNELS[arm],frame=ARM_FRAMES[arm],settle=dict(settled=True))
        if self.fault=="wrong": receipt["channel"]="can0"
        status="review_completed"
        if self.fault=="pending":
            status="grasp_pending_verification"
            receipt["settle"]=dict(status=status,settled=False,grasp_verified=False)
        return dict(ok=True,status=status,observation=post,receipt=dict(arms={arm:receipt}))


@pytest.fixture
def pair(tmp_path,config):
    host=Host(tmp_path)
    class Handler(StreamRequestHandler):
        def handle(self):
            row=json.loads(self.rfile.readline())
            data=host.rpc(row["tool"],row["arguments"])
            self.wfile.write((json.dumps(data)+"\n").encode())
    # Keep Unix paths short. No real station directory or socket is referenced.
    from tempfile import TemporaryDirectory
    with TemporaryDirectory(dir="/tmp") as folder:
        path=Path(folder)/"mock.sock"
        with UnixStreamServer(str(path),Handler) as server:
            thread=Thread(target=server.serve_forever,args=(.01,),daemon=True)
            thread.start()
            try:
                cancel=Event()
                peer=bridge.Peer(path,tmp_path,Mock(),cancel)
                client=bridge.Feed(peer,config["config"]["common"],cancel)
                ctrl=bridge.CupController(client,tmp_path,host.world,Mock(return_value="test only"))
                yield host,ctrl
            finally:
                server.shutdown()
                thread.join()


def test_real_cell_and_v3_turns(pair,config,tmp_path):
    host,ctrl=pair
    class Planner:
        service_tier="priority"
        def __init__(self,*args,**kwargs):
            assert args[2]=="gpt-6.2-sol"
        def __call__(self,snapshot,*args):
            frame,images=snapshot
            p=json.loads(frame)
            assert len(images)==3
            assert p["state"]["observation_id"]==host.last["observation_id"]
            assert p["instruction"]==config["tasks"]["L1-04"]
            self.usage=dict(totalTokens=10*p["turn"])
            if p["turn"]==2:
                assert p["state"]["opening"]["left"]==.7
                assert p["transitions"][-1]["ok"] is True
            if p["turn"]==4:
                assert p["active_arm"]=="right"
            yield ['robo.gripper("left",.7)\n# END_CELL',
                   's=robo.state()\nrobo.move("left",s["tcp"]["left"]["xyz"])\n# END_CELL',
                   'HANDOFF','robo.gripper("right",.6)\n# END_CELL','FINISH'][p["turn"]-1]
        def close(self): pass
    report=dict(model_calls=0,model_request_wall_s=0.)
    with patch.object(v5,"Planner",Planner),patch.object(trial,"confirm_hold") as hold, \
         patch.object(trial,"require_current") as current,patch.object(trial,"mark_start") as mark:
        trial.episode(config,tmp_path,tmp_path,ctrl.client.peer,ctrl.client.stopped,report,ctrl.review)
    mark.assert_called_once()
    assert hold.call_count==6
    current.assert_called_once()
    first=json.loads((tmp_path/"obs-0001"/"planner_input.json").read_text())
    assert report["start_observation_id"]==first["state"]["observation_id"]==mark.call_args.args[1]["observation_id"]
    assert report["model_calls"]==5 and report["confirmed_receipts"]==3
    assert report["status"]=="stopped_unverified" and report["token_usage"]["totalTokens"]==50
    assert [a["targets"][0]["arm"] for t,a in host.calls if t.startswith("v3.")]==["left","left","right"]
    assert ctrl.review.call_count==4
    assert [json.loads(x)["last_token_usage"]["totalTokens"] for x in
            (tmp_path/"turns.jsonl").read_text().splitlines()]==[10]*5


@pytest.mark.parametrize("fault",["stale","lost","wrong"])
def test_bad_reply_latches_stop(pair,fault):
    host,ctrl=pair
    host.fault=fault
    ctrl.state()
    for i in range(2):
        with pytest.raises(bridge.Halt):
            ctrl.dispatch("gripper",["left",.4])
    assert ctrl.client.uncertain and ctrl.client.stopped.is_set()
    assert ctrl.client.attempts==1 and ctrl.client.confirmed==0


@pytest.mark.parametrize("fault",["v2","disabled","cancel","old","recording","decline","swapped"])
def test_guard_before_command(pair,fault):
    host,ctrl=pair
    ctrl.state()
    if fault=="v2":host.info["protocol"]=2
    if fault=="disabled":host.info["motion_enabled"]=False
    if fault=="cancel":ctrl.client.stopped.set()
    if fault=="old":ctrl.client.packet["timestamp_s"]-=130
    if fault=="recording":ctrl.client.peer.recorder.check.side_effect=RuntimeError("video failed")
    if fault=="decline":ctrl.review.return_value=" "
    if fault=="swapped":ctrl.client.peer.identity=None
    with pytest.raises(bridge.Halt):
        ctrl.dispatch("gripper",["left",.5])
    assert not any(t.startswith("v3.") for t,a in host.calls)


@pytest.mark.parametrize("op", ["move","gripper"])
def test_folded_observation_available_but_never_dispatched(pair,op):
    host,ctrl=pair
    host.q=np.radians([0.,-.16,.14,-13.3,.05,-.66]).tolist()
    with patch.object(bridge,"clearance",side_effect=AssertionError("no startup sweep")):
        state=ctrl.state()
        assert ctrl.dispatch("state",[])["observation_id"]==state["observation_id"]
        assert len(ctrl.capture())==3
    args=["left",state["tcp"]["left"]["xyz"],None] if op=="move" else ["left",1.]
    with pytest.raises(bridge.Halt,match="clearance"):
        ctrl.dispatch(op,args)
    assert ctrl.client.attempts==0 and ctrl.client.stop_reason=="blocked_clearance"
    ctrl.review.assert_not_called()
    assert not any(t.startswith("v3.") for t,a in host.calls)


def test_folded_first_cell_stops_before_planner_and_marking_reset(pair,config,tmp_path):
    host,ctrl=pair
    host.q=np.radians([0.,-.16,.14,-13.3,.05,-.66]).tolist()
    planner=Mock(service_tier="priority")
    planner.return_value=iter(['robo.gripper("left",1.0)\n# END_CELL'])
    report=dict(model_calls=0,model_request_wall_s=0.)
    with patch.object(v5,"Planner",return_value=planner),patch.object(trial,"mark_start") as mark:
        with pytest.raises(bridge.Halt,match="clearance"):
            trial.episode(config,tmp_path,tmp_path,ctrl.client.peer,ctrl.client.stopped,report,ctrl.review)
    planner.assert_not_called()
    mark.assert_not_called()
    assert report["model_calls"]==0 and report["dispatched_actions"]==0
    assert report["stop_reason"]=="blocked_clearance"
    assert not any(t.startswith("v3.") for t,a in host.calls)


def test_stop_on_post_motion_warning(pair):
    host,ctrl=pair
    ctrl.state()
    with patch.object(bridge,"clearance",side_effect=[dict(clear=True,warnings=[]),
                                                    dict(clear=False,warnings=["left_self"])]):
        with pytest.raises(bridge.Halt,match="clearance"):
            ctrl.dispatch("gripper",["left",.7])
    assert ctrl.client.stop_reason=="blocked_clearance" and ctrl.client.confirmed==1
    with pytest.raises(bridge.Halt):
        ctrl.dispatch("gripper",["left",.8])
    assert len([t for t,a in host.calls if t.startswith("v3.")])==1


def test_missing_geometry_stops_before_review(pair):
    host,ctrl=pair
    ctrl.state()
    with patch.object(bridge,"clearance",side_effect=ValueError("invalid feedback")):
        with pytest.raises(bridge.Halt,match="clearance"):
            ctrl.dispatch("gripper",["left",.7])
    assert ctrl.client.stop_reason=="clearance_unavailable"
    ctrl.review.assert_not_called()
    assert not any(t.startswith("v3.") for t,a in host.calls)


def test_bounds_phase_and_pending(pair):
    host,ctrl=pair
    host.fault="pending"
    ctrl.state()
    with pytest.raises(ValueError):
        ctrl.dispatch("gripper",["right",.4])
    with pytest.raises(ValueError):
        ctrl.dispatch("gripper",["left",1.01])
    ctrl.state()
    out=ctrl.dispatch("gripper",["left",.4])
    assert not out["ok"] and out["status"]=="grasp_pending_verification"
    with pytest.raises(bridge.Halt):
        ctrl.dispatch("gripper",["left",.3])
    assert ctrl.client.attempts==1


def test_live_review_hold_checks(pair,tmp_path):
    host,ctrl=pair
    ctrl.state()
    obs=ctrl.client.packet
    states={arm:dict(mode="holding",joints=s["joints_deg"][:],measured=s["gripper_measured_normalized"])
            for arm,s in obs["state"].items()}
    with patch.object(trial.r5_capture,"state",return_value=states):
        trial.confirm_hold(tmp_path,host.world,obs)
        states["left"]["joints"][1]+=.5
        with pytest.raises(bridge.Halt):
            trial.confirm_hold(tmp_path,host.world,obs)
        states["left"]["joints"][1]-=.5
        states["right"]["mode"]="disabled"
        with pytest.raises(bridge.Halt):
            trial.confirm_hold(tmp_path,host.world,obs)


def test_usage_delta_is_not_a_sum_of_cumulative_totals():
    assert trial.delta(dict(totalTokens=120,inputTokens=99),dict(totalTokens=80,inputTokens=69))==dict(totalTokens=40,inputTokens=30)
    assert trial.delta(dict(totalTokens=120),dict(totalTokens=120)) is None
    assert trial.delta(dict(totalTokens=120),None) is None


@pytest.mark.parametrize("entry,expected", [
    ("12345 已核对\n", "已核对"),
    ("12345\n已核对\n", "已核对"),
    ("12345\n", "Review expired"),
    ("12345\nSTOP\n", "Review declined"),
    ("12345\n12345\n", "Review declined"),
    ("54321 已核对\n", "Review declined"),
])
def test_terminal_review_on_tty(entry, expected, monkeypatch, tmp_path):
    master, slave = os.openpty()
    try:
        with os.fdopen(slave, encoding="utf-8") as reader:
            monkeypatch.setattr(trial.sys, "stdin", reader)
            os.write(master, entry.encode())
            row = dict(operation="move", observation_id="12345")
            if expected.startswith("Review"):
                with pytest.raises(bridge.Halt, match=expected):
                    trial.terminal_review(row, tmp_path, .5)
            else:
                assert trial.terminal_review(row, tmp_path, .5) == expected
    finally:
        os.close(master)


def test_partial_execute_flag_is_not_accepted(monkeypatch,tmp_path):
    import sys
    monkeypatch.setattr(sys,"argv",["biforge-v5-bench","--exec","--station",str(tmp_path),"--output",str(tmp_path/"out")])
    with patch.object(trial,"run") as run,pytest.raises(SystemExit):
        trial.main()
    run.assert_not_called()


@pytest.mark.parametrize("warnings,want_plan,call_count,status",[
    ([], True, 0, "checked"),
    (["left_self"], False, 0, "checked_with_clearance_warning"),
    (["left_self", "arms_close"], False, 0, "blocked_clearance"),
    (["left_self"], True, 1, "blocked_clearance"),
])
def test_start_planning_never_releases_motion(tmp_path,warnings,want_plan,call_count,status):
    from types import SimpleNamespace
    snap=object.__new__(trial.PassiveSnapshot)
    snap.source="disabled_workbench"
    snap.motion=False
    snap.current=SimpleNamespace(observation_id="disabled-1")
    sweep=dict(clear=not warnings,warnings=warnings)
    record=dict(dispatched_actions=0,motion="no_dispatch",observation_id="disabled-1",skill=False,
                token_usage=dict(totalTokens=42),model_request_wall_s=2.,policy_wall_s=3.,
                candidate_count=1,service_tier="priority")
    report=dict(dispatched_actions=0,physical_completion=None)
    with patch.object(trial,"check_start",return_value=(sweep,snap,None)),patch.object(trial,"passive"), \
         patch.object(v5,"preview",return_value=record) as preview,patch.object(trial,"Peer") as peer:
        trial.disabled_phase({},tmp_path,tmp_path,report,Mock(),want_plan)
    assert report["status"]==status and report["dispatched_actions"]==0
    assert report["motion"]=="no_dispatch" and report["physical_completion"] is None
    assert preview.call_count==call_count
    if call_count:
        assert report["token_usage"]["totalTokens"]==42
        assert preview.call_args.args[2] is None and preview.call_args.args[4] is snap
    peer.assert_not_called()


def test_preview_cannot_be_combined_with_execute(monkeypatch,tmp_path):
    import sys
    monkeypatch.setattr(sys,"argv",["biforge-v5-bench","--plan-if-blocked","--execute",
                                     "--station",str(tmp_path),"--output",str(tmp_path/"out")])
    with patch.object(trial,"run") as run,pytest.raises(SystemExit):
        trial.main()
    run.assert_not_called()


def refusal(rule="duration"):
    return dict(ok=False, status="rejected", message="Path exceeds the Bench action duration",
                dispatched=False, planning_error=rule)


@pytest.mark.parametrize("rule", ["duration", "joint_step"])
def test_refusal_reobserves_before_new_review(pair, config, tmp_path, rule):
    host, ctrl = pair
    original = host.rpc
    def rpc(tool, args):
        if tool == "v3.cap_move_to_pose":
            host.calls.append((tool, args))
            assert args["observation_id"] == host.last["observation_id"]
            return refusal(rule)
        return original(tool, args)
    host.rpc = rpc
    packets = []
    class Planner:
        service_tier = "priority"
        def __call__(self, snapshot, *args):
            packet = json.loads(snapshot[0])
            packets.append(packet)
            assert packet["state"]["observation_id"] == host.last["observation_id"]
            yield ['s=robo.state()\nrobo.move("left",s["tcp"]["left"]["xyz"])\n# END_CELL',
                   'robo.move("left",s["tcp"]["left"]["xyz"])\n# END_CELL',
                   'robo.gripper("left",.6)\n# END_CELL', 'FINISH'][len(packets)-1]
        def close(self):
            pass

    report = dict(model_calls=0, model_request_wall_s=0.)
    with patch.object(v5, "Planner", return_value=Planner()), patch.object(trial, "confirm_hold"), \
         patch.object(trial, "require_current") as check, patch.object(trial, "mark_start") as mark:
        trial.episode(config, tmp_path, tmp_path, ctrl.client.peer, ctrl.client.stopped, report, ctrl.review)
    mark.assert_called_once()
    assert check.call_count == ctrl.review.call_count == 2
    assert report["planning_refusals"] == report["blocked_repeats"] == 1
    assert report["submitted_actions"] == 2 and report["dispatched_actions"] == 1
    assert report["confirmed_receipts"] == 1 and report["outcome_unknown"] is False
    assert [t for t, _ in host.calls if t != "capabilities"] == [
        "observe", "v3.cap_move_to_pose", "observe", "observe", "v3.cap_set_gripper"]
    ids = [p["state"]["observation_id"] for p in packets]
    assert len(set(ids)) == 4
    for i in (1, 2):
        feedback = packets[i]["planning_feedback"]
        assert feedback["observation_id"] == ids[i-1] and feedback["rule"] == rule
        assert feedback["repeated"] == (i == 2) and feedback["dispatched"] is False
        assert packets[i]["active_arm"] == "left"
    assert "planning_feedback" not in packets[-1]
    assert packets[1]["transitions"][-1]["steps_used"] == 0


@pytest.mark.parametrize("change", [
    {"dispatched": True}, {"dispatched": 0}, {"dispatched": None}, {"receipt": {}},
    {"observation": {}}, {"observation_error": "lost"}, {"status": "fault_hold"},
    {"planning_error": "duration"}, {"planning_error": "unknown"}, {"planning_error": []},
    {"status": "outcome_unknown"}, {"error": "unexpected"}, {},
])
def test_ambiguous_or_wrong_tool_rejection_stops(pair, change):
    host, ctrl = pair
    ctrl.state()
    reply = refusal("gripper_bounds")
    if not change:
        del reply["dispatched"]
    reply.update(change)
    with patch.object(ctrl.client.peer, "call", return_value=reply) as call:
        with pytest.raises(bridge.Halt):
            ctrl.dispatch("gripper", ["left", .5])
        assert ctrl.client.uncertain and ctrl.client.stopped.is_set()
        assert ctrl.refusals == 0 and ctrl.client.confirmed == 0
        call.assert_called_once()


def test_explicit_refusal_no_same_turn_retry_or_handoff(pair):
    host, ctrl = pair
    ctrl.state()
    with patch.object(ctrl.client.peer, "call", return_value=refusal("gripper_bounds")) as call:
        result = ctrl.dispatch("gripper", ["left", .5])
        assert result["dispatched"] is False and result["steps_used"] == 0
        with pytest.raises(bridge.Halt):
            ctrl.dispatch("gripper", ["left", .4])
        call.assert_called_once()
    ctrl.state()
    with pytest.raises(bridge.Halt):
        ctrl.handoff()
    assert ctrl.left_actions == 0 and ctrl.client.confirmed == 0


def test_attended_policy_uses_live_turn_not_terminal_answers(pair, config, tmp_path):
    host,ctrl = pair
    host.fault="post_release_translation"
    replies = iter([
        '# CLEAR left gripper fixture empty opening space visible on both sides\nrobo.gripper("left",.8)',
        '# CLEAR left gripper fixture closure observed clear of both rim and table\nrobo.gripper("left",.3)',
        '# CLEAR left gripper fixture support visible and path free for release\nrobo.gripper("left",.8)',
        '# CLEAR left move fixture unloaded left path clear of table and cup\ns=robo.state()\nrobo.move("left",s["tcp"]["left"]["xyz"])',
        '# CLEAR right handoff fixture center cup supported and left jaw visibly withdrawn\nHANDOFF',
        '# CLEAR right gripper fixture fingers can open away from both cups\nrobo.gripper("right",.7)',
        'FINISH',
    ])
    planner = Mock(service_tier='priority')
    def policy(snapshot,*args):
        assert len(snapshot[1])==3
        assert json.loads(snapshot[0])['state']['observation_id']==host.last['observation_id']
        yield next(replies)
    planner.side_effect=policy
    report=dict(model_calls=0,model_request_wall_s=0.)
    with patch.object(v5,'Planner',return_value=planner),patch.object(trial,'confirm_hold'), \
         patch.object(trial,'require_current') as initial,patch.object(trial,'mark_start'), \
         patch.object(trial.sys.stdin,'isatty',return_value=True),patch.object(trial.sys.stdout,'isatty',return_value=True):
        trial.episode(config,tmp_path,tmp_path,ctrl.client.peer,ctrl.client.stopped,report,ctrl.review,continuous=True)
    ctrl.review.assert_not_called()
    initial.assert_called_once()
    requests=[a for t,a in host.calls if t.startswith('v3.')]
    assert len({r['observation_id'] for r in requests}) == len(requests) == 5
    assert all(r['note'].startswith('BiForge policy: fixture') for r in requests)
    assert report['final_arm']=='right' and report['confirmed_receipts']==5
    assert 'operator switch' not in (tmp_path/'guide.txt').read_text()


@pytest.mark.parametrize('fault',['missing','other_id','arm','op','timeout','reused','safety','turn'])
def test_policy_evidence_never_reused(fault):
    evidence=trial.PolicyEvidence()
    row=dict(operation='move', targets=[dict(arm='left')], observation_id='1')
    with pytest.raises(bridge.Halt):
        if fault=='safety':
            evidence.read('SAFETY: view obstructed','1')
        if fault!='missing':
            evidence.read('# CLEAR left move fixture clear path in all three views\npass','1')
        if fault=='other_id': row['observation_id']='2'
        if fault=='arm':row['targets'][0]['arm']='right'
        if fault=='op':row['operation']='gripper'
        if fault=='reused':assert evidence(row,None,1)
        if fault=='turn':evidence.read('pass','1')
        evidence(row,None,0 if fault=='timeout' else 1)


def test_continuous_blocks_early_switch_and_repeat_squeeze(pair):
    host, ctrl=pair
    ctrl.policy_mode=True
    ctrl.state()
    host.fault='pending'
    ctrl.dispatch('gripper',['left',.05])
    ctrl.state()
    with pytest.raises(bridge.Halt,match='withdrawal'):
        ctrl.handoff()
    with pytest.raises(bridge.Halt,match='squeezed'):
        ctrl.dispatch('gripper',['left',.04])
    assert ctrl.client.attempts==1
