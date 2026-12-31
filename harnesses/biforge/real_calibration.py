"""R5 real-station sweep: read measured stops, fit in native depth, never actuate."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

import numpy as np

from simpleharness.adapters.llm4robot import r5_calibration as r5
from . import overview_depth as depth
from .r5_capture import capture, CHANNEL, MODEL, probe, save, steady, state
from .v5_station import rigid, StationWorld

MESH_HASHES = {
    "link7.STL": "cf13153c5a4058980a472983b80ce73fb0cb7c10a0ff9b7107b88c72b6e6766f",
    "link8.STL": "19d1dcc773a32f003d9b9d8794f7f821661b5488f35198028db5d1885ca7cc8b",
}


def check_capture(info, stamps, mm):
    trace = info["trace"]
    steady(trace)
    count = info.get("frames", 24)
    if count not in (24, 60) or mm.shape != (count,*depth.SHAPE) or mm.dtype != np.uint16:
        raise ValueError("Wrong kinematics or burst format")
    if (stamps.shape != (count,3) or stamps.dtype != np.int64 or np.any(stamps <= 0)
            or np.any(np.diff(stamps, axis=0) <= 0) or np.max(np.diff(stamps[:, 0])) > 250000
            or np.max(np.diff(stamps[:, 2])) > 300000000
            or stamps[-1, 2]-stamps[0, 2] < (count-1)*40000000):
        raise ValueError("Invalid depth timestamps")
    if info["rgb_ids"][0] >= info["rgb_ids"][1]:
        raise ValueError("Stale RGB")
    for arm in CHANNEL:
        if not trace[0][arm]["feedback_s"] < stamps[0,2]/1e9 < stamps[-1,2]/1e9 < trace[-1][arm]["feedback_s"]:
            raise ValueError("Unbracketed depth")
    depth.intrinsics(info["profile"])


def load_shot(folder):
    info = json.loads((folder/"capture.json").read_bytes())
    with np.load(folder/"burst.npz", allow_pickle=False) as burst:
        mm = burst["mm"]
        check_capture(info, burst["stamps"], mm)
    return info, depth.sweep_depth(mm)


def identity(info):
    return {k:info[k] for k in ("boot","profile","world","model")}


def combine(arm, index, shots):
    (first, a), (second, b) = shots
    if first.get("frames", 24) != second.get("frames", 24):
        raise ValueError("Different burst lengths within a pair")
    if identity(first) != identity(second) or first["rgb_ids"][1] >= second["rgb_ids"][0]:
        raise ValueError("Rig changed or observations out of order")
    dt = (second["monotonic_ns"]-first["monotonic_ns"])/1e9
    if not 0 < dt <= 180:
        raise ValueError("Stale sweep pair")
    steady([first["trace"][-1], second["trace"][0]], toggle=arm)
    frames = []
    for j, info in enumerate((first, second)):
        trace = info["trace"]
        mid = trace[len(trace)//2][arm]
        if not (0 <= mid["opening"] <= .06 or .94 <= mid["opening"] <= 1):
            raise ValueError("Measured hand not at endpoint")
        frames.append(dict(name=f"{arm}-{index}-{j}", tcp=mid["tcp"], opening=mid["opening"]))
    row = dict(arm=arm,index=index,burst_frames=first.get("frames",24),split="fit" if index<6 else "check",frames=frames)
    depths = depth.pair(a, b)
    k = depth.intrinsics(first["profile"])
    views = r5.samples(row, depths, k)
    if any(not np.isfinite(v.points).all() for v in views):
        raise ValueError("Invalid sample coordinates")
    return row, depths, views


def sample(root, station, arm, index, which, *, frames=24):
    base = root/f"{arm}-{index}"
    if which == "second":
        first = load_shot(base/"first")
        if first[0].get("frames", 24) != frames:
            raise ValueError("Different burst lengths within a pair")
    info, mm = capture(base/which, station, frames=frames)
    mid = info["trace"][len(info["trace"])//2][arm]
    if .06 < mid["opening"] < .94:
        raise ValueError("Not at measured endpoint; retain this attempt separately")
    report = dict(arm=arm, index=index, capture=which, frames=frames, opening=mid["opening"], tcp=mid["tcp"])
    if which == "second":
        row, _, views = combine(arm, index, [first, (info, depth.sweep_depth(mm))])
        report.update(split=row["split"], points=[len(v.points) for v in views])
    return report


def watch(root, station, arm, index):
    """Detect a single externally supervised hand toggle. No command transport."""
    world = StationWorld(station)
    start = state(station, world)
    if any(start[a]["mode"] != "holding" for a in CHANNEL):
        raise ValueError("Watch requires an existing supervised hold")
    first = sample(root, station, arm, index, "first")
    print(json.dumps(first), flush=True)
    print("First stop saved. Waiting for an independently supervised empty-hand toggle.", flush=True)
    reference = load_shot(root/f"{arm}-{index}"/"first")[0]["trace"][-1]
    end = time.monotonic()+150
    stable_since = None
    while time.monotonic()<end:
        time.sleep(.12)
        current = state(station, world, observing_toggle=arm)
        steady([reference,current], toggle=arm, waiting=True)
        if current[arm]["mode"] != "holding":
            stable_since = None
            continue
        opening = current[arm]["opening"]
        opposite = opening >= .94 if first["opening"] <= .06 else opening <= .06
        if not opposite:
            stable_since = None
        elif stable_since is None:
            stable_since = time.monotonic()
        elif time.monotonic()-stable_since >= .6:
            return sample(root, station, arm, index, "second")
    raise ValueError("No stable opposite endpoint observed")


def audit(root, arm, index):
    """Replay a raw pair with no camera, station connection or motion."""
    shots = [load_shot(root/f"{arm}-{index}"/s) for s in ("first","second")]
    masks = depth.occlusions(shots[0][1], shots[1][1])
    counts = [int(m.sum()) for m in masks]
    report = dict(arm=arm, index=index, occlusion_pixels=counts, calibration_accepted=False)
    try:
        row, _, views = combine(arm,index,shots)
    except ValueError as exc:
        return dict(report, usable_pair=False, reason=str(exc))
    return dict(report, usable_pair=True, split=row["split"], points=[len(v.points) for v in views])


def prepare(root, out):
    expected = [(arm,i) for arm in CHANNEL for i in range(9)]
    missing = [f"{arm}-{i}/{s}" for arm,i in expected for s in ("first","second")
               if not (root/f"{arm}-{i}"/s/"capture.json").is_file()]
    if missing:
        raise ValueError(f"Missing {len(missing)} of 36 stops, first missing {missing[0]}")
    out.mkdir(parents=True, exist_ok=False)
    rig, positions, intervals = None, [], []
    with (out/"views.jsonl").open("x") as log:
        for arm, i in expected:
            shots = [load_shot(root/f"{arm}-{i}"/s) for s in ("first","second")]
            item = identity(shots[0][0])
            if rig is None:
                rig = item
                np.save(out/"intrinsics.npy", depth.intrinsics(rig["profile"]))
                save(out/"rig.json", rig)
            if rig != item:
                raise ValueError("Mixed camera, station or boot")
            row, depths, views = combine(arm, i, shots)
            pos = views[0].position
            if any(np.linalg.norm(pos-other)<.005 for other in positions):
                raise ValueError("Repeated calibration position")
            positions.append(pos)
            intervals.append(tuple(s[0]["monotonic_ns"] for s in shots))
            for f, d in zip(row["frames"], depths, strict=True):
                np.save(out/(f["name"]+".npy"), d)
            print(json.dumps(row, allow_nan=False), file=log)
    intervals.sort()
    if any(a[1]>=b[0] for a,b in zip(intervals, intervals[1:])):
        raise ValueError("Reused or interleaved observations")
    return rig


def verify_meshes(meshes):
    for name, digest in MESH_HASHES.items():
        if sha256((meshes/name).read_bytes()).hexdigest() != digest:
            raise ValueError("R5a reference CAD changed")


def diagnose(root, meshes):
    """Offline training diagnostics only. Never read held-out views or export extrinsics."""
    from scipy.spatial.distance import pdist
    pairs = [(a, i) for a in CHANNEL for i in range(6) if (root/f"{a}-{i}").is_dir()]
    if any(sum(a == arm for a, _ in pairs) < 3 for arm in CHANNEL):
        raise ValueError("Need at least three fitting positions per arm for diagnostics")
    verify_meshes(meshes)
    rig, positions, intervals, training, jitter = None, [], [], [], []
    for arm, i in pairs:
        folder = root/f"{arm}-{i}"
        ends = [folder/side for side in ("first", "second")]
        shots = [load_shot(end) for end in ends]
        item = identity(shots[0][0])
        if rig is None:
            rig = item
        if rig != item:
            raise ValueError("Mixed camera, station or boot")
        _, _, views = combine(arm, i, shots)
        positions.append(views[0].position)
        intervals.append(tuple(s[0]["monotonic_ns"] for s in shots))
        k = depth.intrinsics(item["profile"])
        for end, view in zip(ends, views, strict=True):
            if view.split != "fit":
                raise ValueError("Unexpected check view")
            uv = view.points @ k.T
            x, y = np.floor(uv[:, :2]/uv[:, 2:]).astype(int).T
            with np.load(end/"burst.npz", allow_pickle=False) as raw:
                values = raw["mm"][:, y, x].astype(float)
            values[(values < 200) | (values > 2000)] = np.nan
            halves = np.nanmedian(values.reshape(2, len(values)//2, -1), axis=1)
            jitter.append(float(np.quantile(abs(halves[0]-halves[1]), .9)))
            training.append(view)
    intervals.sort()
    if any(a[1] >= b[0] for a, b in zip(intervals, intervals[1:])):
        raise ValueError("Reused or interleaved observations")
    spacing = float(pdist(positions).min())
    if spacing < .005:
        raise ValueError("Repeated calibration position")
    model = r5.Fingers(meshes)
    t = rigid(r5.fit(model, training))
    stats = []
    for v, noise in zip(training, jitter, strict=True):
        _, dist, _, _ = r5.residuals(model, v, t[:3, :3], t[:3, 3])
        stats.append(dict(arm=v.arm, index=v.index, opening=v.opening, n=len(dist),
                          half_burst_difference_p90_mm=noise,
                          surface_median_mm=float(np.median(dist)*1000),
                          surface_p90_mm=float(np.quantile(dist, .9)*1000),
                          within_2mm=float(np.mean(dist < .002))))
    return dict(training_only=True, accepted=False, deployable=False, fit_positions=len(pairs),
                min_separation_mm=spacing*1000, stats=stats)


def solve(root, out, meshes):
    verify_meshes(meshes)
    rig = prepare(root, out)
    cam, stats, issues = r5.calibrate(out, meshes)
    passed = not issues and len(stats)==36 and r5.quality(stats)
    fixture = rig["world"].get("fixture", False)
    # The projection belongs only to the 640x400 depth raster. Do not advertise
    # this as calibrated RGB or publish it to the motion host.
    data = dict(schema="r5-overview-v1", accepted=passed and not fixture, sensor="native_depth",
                synthetic=fixture,
                width=cam.width, height=cam.height, intrinsics=cam.intrinsics.tolist(),
                camera_to_world=rigid(cam.camera_to_world).tolist(), stats=stats, issues=issues,
                serial=rig["profile"]["serial"], rgb_registration_verified=False,
                physical_geometry_verified=False, deployable=False, mesh_hashes=MESH_HASHES)
    path = out/"depth_candidate.json"
    save(path, data)
    if data["accepted"]:
        r5.fitted_meta(path, depth.SHAPE)
    return dict(depth_fit_accepted=data["accepted"], numerical_gate=passed, synthetic=fixture,
                deployable=False, views=len(stats),
                check_max_p90_mm=max(v["surface_p90_mm"] for v in stats if v["split"]=="check"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for cmd in ("probe","sample","watch","audit","diagnose","geometry","fit"):
        p = sub.add_parser(cmd)
        p.add_argument("root", type=Path)
        if cmd not in ("fit","audit","diagnose","geometry"):
            p.add_argument("--station", type=Path, required=True)
        if cmd in ("sample", "watch", "audit"):
            p.add_argument("arm", choices=list(CHANNEL))
            p.add_argument("index", type=int, choices=range(9))
        if cmd == "sample":
            p.add_argument("which", choices=("first","second"))
            p.add_argument("--frames", type=int, choices=(24,60), default=24)
        if cmd in ("fit", "diagnose", "geometry"):
            p.add_argument("--meshes", type=Path, required=True)
        if cmd == "fit":
            p.add_argument("--out", type=Path, required=True)
    a = parser.parse_args()
    if a.action=="probe":
        report = probe(a.root, a.station)
    elif a.action=="audit":
        report = audit(a.root,a.arm,a.index)
    elif a.action=="geometry":
        from .r5_geometry_check import assess
        report = assess(a.root, a.meshes)
    elif a.action=="diagnose":
        report = diagnose(a.root, a.meshes)
    elif a.action=="watch":
        report = watch(a.root, a.station, a.arm, a.index)
    elif a.action=="sample":
        report = sample(a.root, a.station, a.arm, a.index, a.which, frames=a.frames)
    else:
        report = solve(a.root, a.out, a.meshes)
    print(json.dumps(report, allow_nan=False, indent=2))
    return int(report.get("depth_fit_accepted") is False or report.get("usable_pair") is False)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        sys.exit(f"Calibration stopped: {exc}")
