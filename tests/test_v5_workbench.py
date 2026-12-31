"""Offline regression checks for the disabled bench and v3 archive."""
from unittest.mock import patch
import pytest
from harnesses.biforge import v5_workbench as bench
from harnesses.biforge.paired import readback
from harnesses.biforge.v5_station import proposal
from harnesses.biforge.v5_receipts import validate_receipt


def test_endpoint_feedback_does_not_change_outgoing_limits():
    assert readback(-.00845, -.00961, [0., 1.]) == (0., 0.)
    assert readback(1.004, 1., [0., 1.]) == (1., 1.)
    state = dict(observation_id="obs", next_opening_bounds={"left":[0.,1.]})
    for bad in (-.001,1.001):
        with pytest.raises(ValueError):
            proposal(None,state,"L1-04","gripper",["left",bad])


@pytest.mark.parametrize("measured,cmd,bounds",[
    (-.021,0.,[0.,1.]),(-.01,.1,[0.,1.]),(-.01,0.,[.05,1.]),
    (.5,-.01,[0.,1.]),(1.01,1.03,[0.,1.]),(float("nan"),0.,[0.,1.])])
def test_invalid_feedback(measured,cmd,bounds):
    with pytest.raises(ValueError):
        readback(measured,cmd,bounds)


def test_reject_holding_and_stale_camera(tmp_path):
    state = {"left":dict(mode="holding"),"right":dict(mode="disabled")}
    with patch.object(bench.reader,"state",return_value=state), patch.object(bench.reader,"get") as get:
        with pytest.raises(RuntimeError):
            bench.PassiveSnapshot(None,None,tmp_path/"a")
        get.assert_not_called()
        state["left"]["mode"]="disabled"
        get.side_effect=lambda endpoint: (b"",{"X-Frame-Id":"1","X-Camera-Device":
            next(dev for source,dev in bench.CAMERAS.values() if endpoint==source+"/frame.jpg")})
        with pytest.raises(ValueError,match="stale"):
            bench.PassiveSnapshot(None,None,tmp_path/"b")


def test_recording_alignment():
    record=dict(status="verified", errors=[], fps=10, statistics={
        key:dict(frames=100, fresh=98, duplicates=2, verified_packets=100,device=bench.CAMERAS[side][1])
        for side,key in bench.VIDEO.items()})
    result=dict(task="L1-04", model_calls=1, service={},policy_wall_s=3.,model_request_wall_s=2.,
                candidate_count=1, dispatched_actions=0, token_usage=dict(inputTokens=51,outputTokens=9,
                    totalTokens=60, cachedInputTokens=21, reasoningOutputTokens=3))
    data=bench.metrics(result,record)
    assert data["total_tokens"]==60 and data["server_inference_time_s"] is None
    assert data["videos"]["left_wrist"]["file"]=="recording/right_wrist.mp4"
    assert data["videos"]["right_wrist"]["device"]=="/dev/video10"
    record["statistics"]["left_wrist"]["verified_packets"]=95
    with pytest.raises(ValueError):
        bench.metrics(result,record)


def test_receipt_requires_matching_fresh_feedback(tmp_path):
    def obs(i):
        images={}
        for name,tag in (("overview","top"),("left_wrist","right"),("right_wrist","left")):
            path=tmp_path/f"{i}_{tag}.jpg"
            path.touch()
            images[name]=str(path)
        return dict(observation_id=str(i), timestamp_s=i, images=images, state={
            arm:dict(channel=channel, frame=arm+"_base", tcp_quaternion_wxyz=[1,0,0,0],
                     gripper_measured_normalized=.5,gripper_command_normalized=.5,
                     gripper_next_opening_bounds=[0,1]) for arm,channel in bench.reader.CHANNEL.items()})
    before=obs(1)
    req=dict(observation_id="1",note="offline test",targets=[dict(arm="left",position=1.)])
    receipt=dict(channel="can1", frame="left_base", control_state="holding", settle=dict(settled=True))
    reply=dict(ok=True,status="review_completed",observation=obs(2),receipt=dict(arms={"left":receipt}))
    assert validate_receipt(before,req,reply)["grasp_verified"] is None
    receipt["channel"]="can0"
    with pytest.raises(ValueError):
        validate_receipt(before,req,reply)
    receipt["channel"]="can1"
    reply["observation"]=before
    with pytest.raises(ValueError):
        validate_receipt(before,req,reply)


def test_fresh_disabled_connection_has_no_gripper_command(tmp_path, monkeypatch):
    from hashlib import sha256
    import json
    from types import SimpleNamespace

    import numpy as np

    world = SimpleNamespace(files={}, transforms={})
    rows = []
    for arm, channel in bench.reader.CHANNEL.items():
        path = f"r5_{bench.reader.OVERVIEW[arm]}_image_grasp_20260927_profile.json"
        profile = dict(feedback_closed_raw=.1, feedback_open_raw=4.1,
                       command_closed_raw=.1, command_open_raw=4.1)
        content = json.dumps(dict(gripper=profile)).encode()
        (tmp_path/path).write_bytes(content)
        world.files[path] = sha256(content).hexdigest()
        world.transforms[arm] = np.eye(4)
        state = dict(channel=channel, simulation=False, robot_status="ready",
                     worker_running=True, model_ready=True, moving=False,
                     policy_trajectory_active=False, tracking_limited=False,
                     error_codes=[], worker_fault_reason=None, enabled=False, control_state="disabled",
                     feedback_sample_monotonic_s=1., feedback_age_ms=0, rx_age_ms=0, rx_count=1,
                     joints_deg=[0.]*6, lower_deg=[-90.]*6, upper_deg=[90.]*6,
                     frames=[np.eye(4).tolist()], pose=[0.]*6, gripper_raw=.14, gripper_command_raw=None)
        rows.append(dict(id=arm, channel=channel, state=state))

    monkeypatch.setattr(bench.reader.time, "monotonic", lambda: 1.)
    monkeypatch.setattr(bench.reader, "get", lambda endpoint: (json.dumps(dict(arms=rows)).encode(), {}))
    snapshot = bench.passive(tmp_path, world)
    assert all(s["command"] == pytest.approx(.01) and
               s["command_source"] == "disabled_feedback_reference" for s in snapshot.values())

    rows[0]["state"].update(control_state="holding", enabled=True)
    with pytest.raises(ValueError, match="missing gripper command feedback"):
        bench.reader.state(tmp_path, world, include_command=True)
