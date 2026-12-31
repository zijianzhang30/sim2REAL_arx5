"""No devices. Synthetic pixels here test plumbing, never physical readiness."""
from copy import deepcopy
import json
from unittest.mock import patch

import numpy as np
import pytest

from harnesses.biforge import overview_depth as d, real_calibration as rc
from harnesses.biforge.r5_capture import steady
from simpleharness.adapters.llm4robot import r5_calibration as r5

P = dict(serial=d.SERIAL, uri="2bc5/0614@test", width=640, height=400, fps=15, unit_mm=1,
         depth=[475,475,320,200], depth_D=[0]*5, color=[475,475,320,240], color_D=[0]*5,
         R=np.eye(3).ravel().tolist(), t_mm=[0,0,0])


def shot(index):
    tcp = dict(xyz=[0,0,.7], quat_wxyz=[1,0,0,0])
    trace = [{arm:dict(feedback_s=5*index+n*.1, rx=index*100+n, mode="holding", joints=[0.]*6,
                      raw=index*4 if arm=="left" else 0, opening=index if arm=="left" else 0, tcp=tcp)
              for arm in rc.CHANNEL} for n in range(5)]
    info = dict(boot="test", profile=P, model=rc.MODEL, world={}, trace=trace,
                rgb_ids=[index*10,index*10+2],monotonic_ns=(index+1)*5*10**9)
    z = np.ones(d.SHAPE)
    x = 300+index*25
    z[200:212,x:x+12] = .7
    return info, z


def test_packet_clocks_unit_and_grid():
    data = np.zeros(2, dtype=d.RECORD)
    data["stamp"] = [[100,1,1], [66700,2,66600001]]
    data["mm"] = 800
    def parse(p=P, cut=None):
        return d.parse(json.dumps(p).encode()+b"\n"+data.tobytes()[:cut], 2, 0, 10**8)
    p, _, mm = parse()
    assert d.intrinsics(p)[0,2] == 320.5
    assert d.stable(np.tile(mm,(6,1,1)))[0,0] == .8
    for args in (dict(serial="other"),dict(unit_mm=.1),dict(height=480),dict(depth_D=[1]*5)):
        with pytest.raises(ValueError):
            parse(dict(P, **args))
    with pytest.raises(ValueError):
        parse(cut=-1)
    data["stamp"][1,0] = 100
    with pytest.raises(ValueError):
        parse()


def test_unregistered_depth_holes_and_nearer_surface():
    mm = np.full((12,*d.SHAPE),800,dtype=np.uint16)
    mm[0,200,320] = 0
    mm[:,0,1] = 9992
    z = d.stable(mm)
    assert np.isnan(z[200,320]) and np.isnan(z[0,1])
    z[:] = np.nan
    z[200,320:322] = [.9,.7]
    out = d.color_projection(z,dict(P,color=[10,10,320,240]))
    assert out.shape == (480,640) and out[240,320] == .7 and np.isfinite(out).sum()==1


def test_noise_and_secondary_motion_rejected():
    a = shot(0)[1]
    b = a.copy()
    b[100:120,70:90] += .008
    b[200:220,100:120] -= .009
    with pytest.raises(ValueError,match="No supported"):
        d.pair(a,b)
    b = shot(1)[1]
    b[10:40,50:80] = .6
    with pytest.raises(ValueError,match="Non-local"):
        d.pair(a,b)


def test_positive_pair_and_frozen_gate():
    row, _, views = rc.combine("left", 6, [shot(0),shot(1)])
    assert row["split"]=="check" and all(len(v.points)>100 for v in views)
    np.testing.assert_allclose(views[0].points[0],[(301-320)*.7/475,0,.7])
    stats = [dict(arm=arm, index=i, split="check", opening=j, surface_p90_mm=1., within_2mm=.95)
             for arm in rc.CHANNEL for i in range(6,9) for j in (0,1)]
    assert r5.quality(stats)
    stats[-1]["surface_p90_mm"] = 1.001
    assert not r5.quality(stats)


@pytest.mark.parametrize("fault",["clock","other","role","drift","rig","same","time","reuse"])
def test_pair_rejects_bad_evidence(fault):
    a, b = shot(0), deepcopy(shot(1))
    info = b[0]
    if fault=="clock": info["trace"][1]["left"]["feedback_s"] = 1
    if fault=="other": info["trace"][0]["right"]["raw"] = 1
    if fault=="role": info["trace"][0]["left"]["mode"] = "disabled"
    if fault=="drift": info["trace"][0]["left"]["joints"][2] = .3
    if fault=="rig": info["boot"] = "other"
    if fault=="same": info["trace"][2]["left"]["opening"] = 0
    if fault=="time": info["monotonic_ns"] += 200*10**9
    if fault=="reuse": info["rgb_ids"] = [1,2]
    with pytest.raises(ValueError):
        steady(info["trace"])
        rc.combine("left",0,[a,b])


def test_missing_stops_fail_before_fit(tmp_path):
    with patch.object(r5,"calibrate") as fit:
        with pytest.raises(ValueError,match="Missing 36"):
            rc.prepare(tmp_path,tmp_path/"out")
        fit.assert_not_called()
    assert not (tmp_path/"out").exists()


def test_passive_wait_permits_transient_only_between_captures():
    a,b = shot(0)[0]["trace"][-1],shot(1)[0]["trace"][0]
    b["left"]["mode"] = "active"
    steady([a,b],toggle="left",waiting=True)
    with pytest.raises(ValueError):
        steady([a,b],toggle="left")
    b["left"]["joints"][0] = .5
    with pytest.raises(ValueError):
        steady([a,b],toggle="left",waiting=True)


def test_watch_fails_closed_while_disabled(tmp_path):
    with patch.object(rc,"StationWorld"), patch.object(rc,"state",return_value={
            arm:{"mode":"disabled"} for arm in rc.CHANNEL}), patch.object(rc,"sample") as capture:
        with pytest.raises(ValueError,match="supervised hold"):
            rc.watch(tmp_path,tmp_path,"left",0)
        capture.assert_not_called()


def test_sweep_repeats_across_halves_without_hole_filling():
    raw = np.full((24,*d.SHAPE),800,dtype=np.uint16)
    raw[::3,10,10] = 0  # 16 consistent returns from the same pixel
    raw[:8,10,11] = 0   # 16 total but insufficient support in the first half
    raw[:,10,12] = 0
    raw[12:,10,13] += 30
    z = d.sweep_depth(raw)
    assert z[10,10] == .8 and np.isnan(z[10,11:14]).all()
    with pytest.raises(ValueError):
        d.sweep_depth(raw[:12])


def test_back_wall_cannot_supply_a_finger_and_static_noise_cannot_pass():
    a,b = (shot(i)[1] for i in (0,1))
    a[20:40,20:40] = 1.40
    b[20:40,20:40] = 1.43
    first, second = d.pair(a,b)
    assert np.isnan(first[20:40,20:40]).all()
    assert np.isnan(second[20:40,20:40]).all()
    assert np.isfinite(first).sum() >= 100
    with pytest.raises(ValueError):
        d.pair(a, a.copy())


def test_diagnostics_exclude_check_positions(tmp_path):
    for arm in rc.CHANNEL:
        for i in (0, 1, 6, 7, 8):
            (tmp_path/f"{arm}-{i}").mkdir()
    with patch.object(rc, "load_shot") as load, pytest.raises(ValueError, match="three fitting"):
        rc.diagnose(tmp_path, tmp_path)
    load.assert_not_called()


def test_diagnostics_require_reference_cad(tmp_path):
    for arm in rc.CHANNEL:
        for i in range(3):
            (tmp_path/f"{arm}-{i}").mkdir()
    (tmp_path/"link7.STL").write_bytes(b"unreviewed model")
    with pytest.raises(ValueError, match="CAD changed"):
        rc.diagnose(tmp_path, tmp_path)


def test_long_burst_averages_only_supported_returns():
    m = np.full((60,*d.SHAPE),800,dtype=np.uint16)
    m[::3,10,10] = 802
    m[:10,10,11] = 1120
    m[30:40,10,11] = 0
    m[:16,10,12] = 1200
    m[::2,10,13] = 0
    m[:,10,14] = 0
    z = d.sweep_depth(m)
    assert z[10,10] == pytest.approx(.80066666667)
    assert z[10,11] == pytest.approx(.800)
    assert np.isnan(z[10,12:15]).all()
    with pytest.raises(ValueError):
        d.sweep_depth(m[:59])


def test_different_burst_lengths_never_paired():
    a,b = shot(0),shot(1)
    b[0]["frames"] = 60
    with pytest.raises(ValueError,match="burst lengths"):
        rc.combine("left",0,[a,b])


def test_long_burst_rejects_discontinuous_sensor_clock():
    info,_ = shot(0)
    info.update(frames=60,trace=[deepcopy(info["trace"][0]) for _ in range(52)])
    for i,s in enumerate(info["trace"]):
        for a in rc.CHANNEL:
            s[a].update(feedback_s=i*.1,rx=i+1)
    stamps = np.c_[np.arange(60)*66000+1,np.arange(60)+1,np.arange(60)*66000000+100000000]
    m = np.full((60,*d.SHAPE),800,dtype=np.uint16)
    rc.check_capture(info,stamps,m)
    stamps[15:,0] += 400000
    with pytest.raises(ValueError,match="timestamps"):
        rc.check_capture(info,stamps,m)


def test_geometry_known_plane_rejects_cover_or_wrong_grid():
    from harnesses.biforge.r5_geometry_check import desk_plane
    k = d.intrinsics(P)
    y, x = np.indices(d.SHAPE)
    n = np.array([0, -.9, -np.sqrt(.19)])
    z = -.56/(n[1]*(y+.5-k[1,2])/k[1,1]+n[2])
    normal, height, p90 = desk_plane(z, k)
    np.testing.assert_allclose(n, normal, atol=1e-9)
    assert height == pytest.approx(.56) and p90 < 1e-6
    with pytest.raises(ValueError, match="unobstructed"):
        desk_plane(np.full(d.SHAPE, np.nan), k)
    with pytest.raises(ValueError, match="grid"):
        desk_plane(z[:24], k)
    with pytest.raises(ValueError, match="table"):
        desk_plane(np.full(d.SHAPE, .7), k)


def test_geometry_rejects_independent_views():
    from harnesses.biforge.r5_geometry_check import compare_stroke
    _, _, views = rc.combine("left", 6, [shot(0),shot(1)])
    with pytest.raises(ValueError, match="training"):
        compare_stroke(None, views * 6, None, None)
