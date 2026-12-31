"""Read-only station sampler. It never starts a host, enables or commands an arm."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from http.client import HTTPConnection
from io import BytesIO
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.ndimage import maximum_filter

from . import overview_depth as depth
from .paired import readback
from .v5_station import OVERVIEW, StationWorld, rigid, quaternion
from ..cells import numbers

CHANNEL = {"left": "can1", "right": "can0"}
URDF = "vendor/R5-master/py/ARX_R5_python/bimanual/script/X5liteaa0.urdf"
MODEL = "77a3cd0ae94e0920dcbd4475409b22c1786dd0e2fdabee5d9915a9ee90948df6"


def save(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, allow_nan=False, indent=2)
        f.write("\n")


def get(path):
    c = HTTPConnection("127.0.0.1", 8768, timeout=1)
    try:
        c.request("GET", "/api/"+path)
        r = c.getresponse()
        if r.status != 200:
            raise RuntimeError(f"Workbench GET {path}: {r.status}")
        return r.read(), r.headers
    finally:
        c.close()


def rgb():
    data, headers = get("cameras/external/frame.jpg")
    device = Path(headers["X-Camera-Device"]).name
    serial = (Path("/sys/class/video4linux")/device/"device/../serial").read_text().strip()
    if serial != depth.SERIAL or Image.open(BytesIO(data)).size != (640, 480):
        raise ValueError("Wrong overview RGB camera")
    return data, int(headers["X-Frame-Id"])


def state(station, world, *, observing_toggle=None, include_command=False):
    rows = json.loads(get("arms")[0])["arms"]
    now = time.monotonic()
    if len(rows) != 2 or {a["id"]:a["channel"] for a in rows} != CHANNEL:
        raise ValueError("Wrong arm mapping")
    result = {}
    for row in rows:
        arm, s = row["id"], row["state"]
        stamp = s["feedback_sample_monotonic_s"]
        # Only the passive wait between bursts may see an active gripper.
        transient = (arm == observing_toggle and s["enabled"] is True
                     and s["control_state"] in ("active", "pausing"))
        if not (s["channel"] == CHANNEL[arm] and s["simulation"] is False
                and s["robot_status"] == "ready" and s["worker_running"] is True
                and s["model_ready"] is True and (s["moving"] is False or transient)
                and s["policy_trajectory_active"] is False and s["tracking_limited"] is False
                and s["error_codes"] == [] and s["worker_fault_reason"] is None
                and (transient or (s["enabled"], s["control_state"]) in [(True, "holding"), (False, "disabled")])
                and 0 <= now-stamp <= .15 and 0 <= s["feedback_age_ms"] <= 150
                and 0 <= s["rx_age_ms"] <= 150 and s["rx_count"] > 0):
            raise ValueError(f"{arm}: stale, unsteady or unhealthy feedback")
        j = numbers(s["joints_deg"], 6)
        if np.any(np.array(j)<s["lower_deg"]) or np.any(np.array(j)>s["upper_deg"]):
            raise ValueError("Measured joint outside limits")
        # Live workbench frames are base_from_link1..link6, not tool poses.
        link = rigid(s["frames"][-1])
        if not np.allclose(link[:3,3]*1000, s["pose"][:3], atol=.01, rtol=0):
            raise ValueError("Inconsistent link6 frame")
        t = world.transforms[arm] @ link
        xyz = t[:3,3]+.14*t[:3,0]
        path = f"r5_{OVERVIEW[arm]}_image_grasp_20260927_profile.json"
        config = (station/path).read_bytes()
        if sha256(config).hexdigest() != world.files[path]:
            raise ValueError("Gripper profile changed")
        g = json.loads(config)["gripper"]
        raw = s["gripper_raw"]
        gap = (raw-g["feedback_closed_raw"])/(g["feedback_open_raw"]-g["feedback_closed_raw"])
        if not -.02 <= gap <= 1.02:
            raise ValueError("Invalid gripper feedback")
        result[arm] = dict(tcp=dict(xyz=xyz.tolist(), quat_wxyz=quaternion(t[:3,:3]).tolist()),
                           opening=float(np.clip(gap, 0, 1)), raw=raw, joints=j,
                           feedback_s=stamp, rx=s["rx_count"], mode=s["control_state"])
        if include_command:
            raw_command = s["gripper_command_raw"]
            if raw_command is None and s["control_state"] == "disabled":
                # Freshly connected arms have no commanded opening. The
                # read-only planner uses the measured opening as its reference.
                command = float(np.clip(gap, 0., 1.))
                source = "disabled_feedback_reference"
            else:
                if raw_command is None:
                    raise ValueError(f"{arm}: missing gripper command feedback")
                command = (raw_command-g["command_closed_raw"])/(g["command_open_raw"]-g["command_closed_raw"])
                source = "command_feedback"
            readback(gap, command, [0., 1.])
            result[arm].update(command=command, measured=gap, command_source=source)
    return result


def steady(trace, toggle=None, *, waiting=False):
    for arm in CHANNEL:
        seq = [x[arm] for x in trace]
        ts = np.array([s["feedback_s"] for s in seq])
        q = np.array([s["joints"] for s in seq])
        xyz = np.array([s["tcp"]["xyz"] for s in seq])
        transient = (waiting and toggle == arm and seq[0]["mode"] == "holding"
                     and seq[-1]["mode"] in ("active","pausing"))
        if (len(seq)<2 or not np.isfinite(ts).all() or np.any(np.diff(ts)<=0)
                or not np.isfinite(q).all() or not np.isfinite(xyz).all()
                or not np.isfinite([s["raw"] for s in seq]).all()
                or np.any(np.diff([s["rx"] for s in seq])<=0)
                or (toggle is None and np.diff(ts).max()>.3)
                or (not transient and len({s["mode"] for s in seq}) != 1) or np.ptp(q,axis=0).max()>.2
                or np.linalg.norm(np.ptp(xyz,axis=0))>.002
                or (arm != toggle and np.ptp([s["raw"] for s in seq])>.08)):
            raise ValueError(f"{arm}: discontinuity or drift during acquisition")


def capture(root, station, *, frames=24):
    if frames not in (24, 60):
        raise ValueError("Unsupported burst length")
    world = StationWorld(station)
    if sha256((station/URDF).read_bytes()).hexdigest() != MODEL:
        raise ValueError("Unreviewed real arm model")
    root.mkdir(parents=True, exist_ok=False)
    _, first_id = rgb()
    trace = [state(station, world)]
    with ThreadPoolExecutor(1) as pool:
        job = pool.submit(depth.acquire, frames)
        while not job.done():
            time.sleep(.085)
            trace.append(state(station, world))
        p, stamps, mm = job.result()
    data, last_id = rgb()
    steady(trace)
    for arm in CHANNEL:
        if not trace[0][arm]["feedback_s"] < stamps[0,2]/1e9 < stamps[-1,2]/1e9 < trace[-1][arm]["feedback_s"]:
            raise ValueError("Depth outside measurement interval")
    if last_id <= first_id:
        raise ValueError("Stale RGB")
    info = dict(frames=frames, profile=p, world=world.evidence, model=MODEL, trace=trace, rgb_ids=[first_id,last_id],
                rgb_synchronized=False, monotonic_ns=time.monotonic_ns(), boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip())
    (root/"overview.jpg").write_bytes(data)
    np.savez_compressed(root/"burst.npz", stamps=stamps, mm=mm)
    save(root/"capture.json", info)
    return info, mm


def probe(root, station):
    info, mm = capture(root, station)
    p = info["profile"]
    a, b = depth.stable(mm[:12]), depth.stable(mm[12:])
    d = depth.stable(mm)
    np.save(root/"depth_m.npy", d)
    projected = depth.color_projection(d, p)
    np.save(root/"factory_projection_m.npy", projected)
    image = np.array(Image.open(root/"overview.jpg").convert("RGB"))
    large = maximum_filter(np.nan_to_num(projected, nan=2.), 3)
    image[(projected<1.) & (large-projected>.03)] = [255,235,0]
    Image.fromarray(image).save(root/"edges.png")
    masks = depth.changed(a, b)
    report = dict(accepted=False, phase="static_probe", frames=len(mm), serial=p["serial"],
                  stable_fraction=float(np.isfinite(d).mean()), depth_shape=list(d.shape),
                  raw_valid_fraction=float((mm>0).mean()), rgb_shape=list(image.shape[:2]),
                  difference_p95_mm=float(np.nanpercentile(abs(a-b),95)*1000),
                  changed_before=int(np.sum(abs(a-b)>.004)), supported=[int(m.sum()) for m in masks],
                  rgb_registration_verified=False, motion_commands=0)
    save(root/"probe.json", report)
    return report
