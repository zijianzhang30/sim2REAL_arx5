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
