"""Simulation-side and RGB contracts. No SDK, live motion, model call or external service."""
import json
from pathlib import Path
import socket
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image
import pytest

from aspire_review import ARM_FRAMES, public_observation
from test_aspire_system2 import packet
from harnesses.biforge import v5, v5_profile as profile
from harnesses.biforge.v5_station import Snapshot, StationWorld, proposal, pose
from simpleharness.core.skills import MODES, digest


@pytest.fixture(scope="module")
def ref():
    return profile.reference()


def station(root):
    eye = np.eye(4)
    eye[1, 3] = .47
    conv = dict(workbench_api_arm_by_overview_side={"left":"right","right":"left"},
                can_channel_by_overview_side={"left":"can0","right":"can1"}, translation_unit="m")
    cal = dict(conventions=conv, inter_base_transform=dict(left_base_from_right_base=eye.tolist()))
    (root/"calibration").mkdir()
    (root/"calibration/arx_r5_real_station_20261208.json").write_text(json.dumps(cal))
    for s in ("left","right"):
        t = [[0,0,1,.08],[0,1,0,0],[-1,0,0,0],[0,0,0,1]]
        (root/f"r5_{s}_image_grasp_20260927_profile.json").write_text(json.dumps(
            dict(calibration=dict(link6_from_tcp=t))))
    return StationWorld(root)


def recorded(root):
    paths = {}
    for i,k in enumerate(("top","left","right")):
        f = root / f"123_{k}.jpg"
        Image.new("RGB",(16,16),(i*100,0,0)).save(f)
        paths[k] = str(f)
    raw = packet(123, paths)
    path = root/"review_packet.json"
    path.write_text(json.dumps(raw))
    return raw, path


@pytest.mark.parametrize("task",profile.TASKS)
def test_static_simulation_inputs(ref,task,tmp_path):
    for mode in MODES:
        skill, meta = v5.export(ref,task,mode,tmp_path/mode)
        assert meta["instruction"] == ref["tasks"][task]
        assert [c["seed"] for c in meta["cases"]] == [73006,73007,73008,73100,73101]
        assert meta["sync"] == (task=="L3-03")
        assert meta["reference_metric"] == ("physical_completion_v5" if task in profile.V5_TASKS
                                             else "physical_completion_v1")
        for c in meta["cases"]:
            f = c["flags"]
            assert f["R5_STAGE"]=="I" and f["SH_HARNESS"]=="shared-v1"
            assert [f["R5_"+k] for k in ("POLICY_TURNS","MAX_DECISIONS","POLICY_SECONDS")] == ["40","120","4800"]
            assert f["R5_CONTACT_PROFILE"] == ("grip_v1" if task=="L3-02" else "stock")
            assert f["R5_NUT_START"] == ("one_turn" if task=="L3-02" else "original")
        assert (skill is None) == (mode=="none")
        assert digest((tmp_path/mode/"simulation.py").read_text())==meta["simulation_worker_sha256"]
        assert meta["matches_archived_simulation_root"] is not True


def test_mismatched_conditions_fail_closed(ref,tmp_path):
    with pytest.raises(ValueError):
        profile.sim_flags(ref,"L3-02",73004,"none")
    with pytest.raises(FileNotFoundError):
        profile.condition(ref,"L3-02","root",tmp_path)
    with pytest.raises(ValueError):
        profile.condition(ref,"L1-04","root",tmp_path)
    with pytest.raises(ValueError):
        profile.condition(ref,"L3-04","none")


@pytest.mark.parametrize("task",profile.TASKS)
@pytest.mark.parametrize("mode", ("none", "executable"))
def test_native_callback_only_for_matching_simulation(ref,task,mode):
    args = SimpleNamespace(task=task,seed=73006,max_decisions=120,model="gpt-6.2-sol",reasoning="high")
    backend = SimpleNamespace(instruction=ref["tasks"][task])
    flags = profile.sim_flags(ref,task,73006,mode)
    with patch.dict("os.environ",flags),patch.object(profile.policy,"run_policy",return_value="native") as run:
        assert profile.native_policy(args,None,backend,None,None,None,0)=="native"
        args.max_decisions=60
        with pytest.raises(ValueError):
            profile.native_policy(args,None,backend,None,None,None,0)
        run.assert_called_once()


def test_tool_axes_and_world_roundtrip(tmp_path):
    world = station(tmp_path)
    for arm in ("left","right"):
        p, q = world.convert(arm,[.08,0,0],[2**-.5,0,2**-.5,0])
        assert np.allclose(p,world.transforms[arm][:3,3]+[0,-.14,0])
        assert np.allclose(pose(p,q)[:3,:3],world.transforms[arm][:3,:3])
        for quat in ([1,0,0,0],[0,0,0,1],[.5,.5,-.5,.5]):
            xyz = [.14,-.18,.25]
            a,b = world.convert(arm,xyz,quat)
            u,v = world.convert(arm,a,b,to_base=True)
            assert np.allclose(pose(u,v),pose(xyz,quat),atol=1e-10)


def test_live_snapshot_only_requests_capabilities_and_observe(socket_dir):
    raw,_ = recorded(socket_dir)
    path=socket_dir/"host.sock"
    with socket.socket(socket.AF_UNIX) as sock:
        sock.bind(str(path))
        info=dict(ok=True,protocol=3,motion_frames=ARM_FRAMES,motion_profile="r5_bench_aligned_v2")
        with patch("harnesses.biforge.v5_station.host_call",side_effect=[
                info,dict(ok=True, observation=public_observation(raw))]) as call:
            snap=Snapshot(socket=path)
            with pytest.raises(PermissionError):
                snap.execute_tool("cap_set_gripper",{})
            assert snap.observe().right.channel=="can0"
            assert [c.args[1] for c in call.call_args_list]==["capabilities","observe"]


def test_sync_atomic_and_observation_validation(tmp_path):
    world=station(tmp_path)
    raw,path=recorded(tmp_path)
    snap=Snapshot(packet=path)
    assert snap.current.left.channel=="can1"
    snap.save_snapshot(tmp_path/"paired")
    assert json.loads((tmp_path/"paired/state.json").read_text())["motion_arm"] is None
    assert snap.motion is False
    assert snap.frames["left_wrist"] != snap.frames["right_wrist"]
    state={"observation_id":"123","tcp":{a:{"quat_wxyz":[1,0,0,0]} for a in ARM_FRAMES}}
    args=[[[.2,1.1,1.],None],[[.1,1.1,1.],None]]
    pair=proposal(world,state,"L3-03","sync",args)
    assert pair["dispatched"] is False
    assert [r["target_pose"]["frame"] for r in pair["targets"]]==["left_base","right_base"]
    with pytest.raises(ValueError):
        proposal(world,state,"L3-02","sync",args)
    raw["arms"]["left"]["channel"]="can1"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):
        Snapshot(packet=path)


@pytest.mark.parametrize("task",profile.TASKS)
@pytest.mark.parametrize("mode", ("none", "executable"))
def test_frozen_simulator_loop_on_cpu(task, ref, tmp_path, mode):
    """Run the unmodified simulation worker with synthetic RGB-D and a literal test Cell."""
    from dataclasses import make_dataclass
    from time import perf_counter
    import subprocess
    import sys
    from simpleharness.adapters.llm4robot.r5_kinematics import forward, quaternion
    from simpleharness.core.episode import loop, COMMON

    cfg = ref["config"]
    skill, identity = profile.condition(ref, task, mode)
    prompt, script = profile.simulation_inputs(skill,cfg)
    base,_ = profile.simulation_inputs(None,cfg)
    assert base.startswith(COMMON)
    if mode == "none":
        assert skill is None and identity["skill"] is None
        assert prompt == base
        assert digest(script) == ref["source"]["stage_i_no_skill_worker_sha256"]
    assert digest(script)==identity["simulation_worker_sha256"]
    q=[.2,-.2,.4,-.25,-.1,.1]
    xyz,r=forward(q)
    rot=np.array([[0,1,0],[-1,0,0],[0,0,1]])
    tcp={side:dict(xyz=rot@xyz+[x,1.56,.89], quat_wxyz=quaternion(rot@r))
         for side,x in (("left",.40355),("right",-.06645))}
    obj=dict(step=0,decisions=0,joints_rad={a:q for a in tcp},tcp=tcp,
             opening={a:.6 for a in tcp},time_s=0.)
    robot=Mock()
    robot.state.return_value=make_dataclass("State",list(obj))(**obj)
    robot.image.return_value=np.zeros((954,1280,3),dtype=np.uint8)
    robot.depth.return_value=np.ones((954,1280),dtype=float)
    backend=SimpleNamespace(cameras=["overview","left_wrist","right_wrist"],episode_over=lambda:False)
    flags=profile.sim_flags(ref,task,73006,mode)
    flags["R5_OVERVIEW"]=str(profile.SIM/"biforge/runs/r5-precision-20261218/overview_v2.json")
    with patch.dict("os.environ",flags):
        ctrl=profile.policy.R5(robot,backend,120,task=="L3-03")
        def reply(packet,frames,deadline):
            assert len(frames)==3 and packet["sync_available"]==(task=="L3-03")
            if packet["turn"]==1:
                assert (skill.prompt(packet["api"]) if skill else packet["api"]) == prompt
                return "f=robo.observe(); print(f.rgb.shape, f.depth.shape, robo.state()['remaining'])"
            assert packet["output"].strip()=="(954, 1280, 3) (954, 1280) 120"
            return "FINISH"
        def spawn_literal(source):
            # Tests only. The fixed Cell above is never read from user or model input.
            return subprocess.Popen([sys.executable,"-IBu","-c",source],stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE,bufsize=0)
        result=loop(ctrl,"llm4robot",ref["tasks"][task],reply,lambda row:None,
                    script,base[len(COMMON):],40,4800,dict(depth=True),"cpu-fixture",
                    spawn=spawn_literal,hard_deadline=perf_counter()+20)
    assert result["reason"]=="finish" and result["step"]==0
    robot.move_to.assert_not_called()
    robot.move_synchronized.assert_not_called()
