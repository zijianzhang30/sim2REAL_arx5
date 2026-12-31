"""Static Orbbec 0614 acquisition. All depths exposed to R5 are optical metres."""
import json
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy import ndimage

BINARY = Path(__file__).resolve().parents[2] / ".venv/bin/r5-overview"
SERIAL = "AY2R7630114"
SHAPE = (400, 640)
RECORD = np.dtype([("stamp", "<u8", (3,)), ("mm", "<u2", SHAPE)])


def intrinsics(profile):
    if (profile["serial"] != SERIAL or not profile["uri"].startswith("2bc5/0614@")
            or (profile["height"], profile["width"]) != SHAPE or profile["unit_mm"] != 1
            or profile["fps"] != 15 or profile["depth_D"] != [0]*5):
        raise ValueError("Unexpected overview sensor, depth mode or distortion")
    fx, fy, cx, cy = profile["depth"]
    if not (400 < fx < 550 and 400 < fy < 550 and 280 < cx < 360 and 160 < cy < 240):
        raise ValueError("Invalid native depth intrinsics")
    # OpenNI uses integer centres; r5_calibration.samples uses pixel corners.
    return np.array([[fx, 0, cx+.5], [0, fy, cy+.5], [0, 0, 1.]])


def parse(payload, count, start, end):
    header, data = payload.split(b"\n", 1)
    profile = json.loads(header)
    intrinsics(profile)
    if count < 2 or len(data) != RECORD.itemsize*count:
        raise ValueError("Incomplete OpenNI burst")
    frames = np.frombuffer(data, RECORD)
    stamps = frames["stamp"].astype(np.int64)
    delta = np.diff(stamps, axis=0)
    if (np.any(stamps <= 0) or np.any(delta <= 0) or delta[:, 0].max() > 250000
            or delta[:, 2].max() > 300_000_000 or stamps[0, 2] < start or stamps[-1, 2] > end
            or stamps[-1, 2]-stamps[0, 2] < (count-1)*40_000_000):
        raise ValueError("Stale, discontinuous or unbracketed depth")
    return profile, stamps, frames["mm"]


def acquire(count=24):
    # A device clock reset invalidates the entire burst. Do not splice streams.
    for attempt in range(2):
        start = time.monotonic_ns()
        p = subprocess.run([str(BINARY), str(count)], capture_output=True, timeout=12)
        if not p.returncode:
            return parse(p.stdout, count, start, time.monotonic_ns())
        error = p.stderr.decode(errors="replace")[-500:]
        if attempt or "stale frame" not in error:
            raise RuntimeError(error)
        import warnings
        warnings.warn("Dropped entire burst due to sensor clock reset, reacquiring")


def stable(mm):
    """Median inside a fully observed, low-spread burst. Never fill depth holes."""
    if mm.ndim != 3 or len(mm) < 10 or mm.shape[1:] != SHAPE or mm.dtype != np.uint16:
        raise ValueError("Invalid depth stack")
    q = np.sort(mm, axis=0)
    lo, hi = q[len(q)//5], q[-1-len(q)//5]
    ok = (q[0] >= 200) & (q[-1] <= 2000) & (hi-lo <= 12)
    d = (q[(len(q)-1)//2].astype(float)+q[len(q)//2])*.0005
    if ok.mean() < .4:
        raise ValueError("Insufficient valid depth")
    return np.where(ok, d, np.nan)


def sweep_depth(mm):
    """Retain repeatable depths. Preserve the legacy 24-frame median exactly."""
    if mm.shape not in ((24, *SHAPE), (60, *SHAPE)) or mm.dtype != np.uint16:
        raise ValueError("Expected 24 or 60 native depth frames")
    valid = (mm >= 200) & (mm <= 2000)
    q = np.sort(np.where(valid, mm, 65535), axis=0)
    n = valid.sum(axis=0)

    def pick(k):
        return np.take_along_axis(q, np.maximum(k, 0)[None], axis=0)[0].astype(float)

    median = .5*(pick((n-1)//2) + pick(n//2))
    residual = np.abs(mm-median)
    ok = (valid & (residual <= 6)).sum(axis=0) >= 2*len(mm)//3
    for half in np.split(valid & (residual <= 4), 2):
        ok &= half.sum(axis=0) >= len(mm)//4
    if ok.mean() < .4:
        raise ValueError("Insufficient repeatable depth")
    if len(mm) == 60:
        # Only average measured inliers. Do not spatially fill holes or use
        # long-range returns on the far side of the opening.
        measured = valid & (residual <= 6)
        total = np.sum(mm, axis=0, where=measured, dtype=np.float64)
        median = total / np.maximum(1, measured.sum(axis=0))
    return np.where(ok, median*.001, np.nan)


def occlusions(a, b):
    """Conservative foreground for this station only. Do not label the back wall."""
    masks = []
    for near, far in ((a, b), (b, a)):
        # Empty desk back edge ~1.09 m, wall behind fingers ~1.43 m.
        # Retain only the occluding surface, never interpolate a missing return.
        raw = (near < 1.2) & (far-near > .020)
        dense = raw & (ndimage.convolve(raw.astype(np.uint8), np.ones((3, 3)), mode="constant") >= 5)
        labels, _ = ndimage.label(dense)
        size = np.bincount(labels.ravel())
        masks.append((labels != 0) & (size[labels] >= 12))
    return masks


def changed(a, b):
    """Require spatial support of each sign before the frozen 4 mm test."""
    masks = []
    for delta in (b-a, a-b):
        raw = delta > .004
        dense = raw & (ndimage.convolve(raw.astype(np.uint8), np.ones((3, 3)), mode="constant") >= 5)
        labels, _ = ndimage.label(dense)
        size = np.bincount(labels.ravel())
        # A finger must occlude a more distant surface, not just flicker in place.
        seeds = np.bincount(labels[delta > .020], minlength=len(size))
        masks.append((labels != 0) & (size[labels] >= 12) & (seeds[labels] >= 8))
    return masks


def pair(a, b):
    masks = occlusions(a, b)
    keep = masks[0] | masks[1]
    y, x = np.nonzero(keep)
    if min(int(m.sum()) for m in masks) < 50:
        raise ValueError("No supported open/closed finger surfaces")
    if len(y) >= .04*a.size:
        raise ValueError("Scene moved during sweep")
    z = np.minimum(a[y, x], b[y, x])
    # Reject a second moving region before the simulator's median crop.
    if (np.ptp(x)*np.median(z)/475 > .20 or np.ptp(y)*np.median(z)/475 > .20
            or np.ptp(z) > .20):
        raise ValueError("Non-local scene change")
    return [np.where(keep, d, np.nan) for d in (a, b)]


def color_projection(d, p):
    """Factory D2C diagnostic only. Z-buffer in raw, distorted 640x480 RGB."""
    k = intrinsics(p)
    y, x = np.nonzero(np.isfinite(d) & (d > 0))
    points = (np.c_[x+.5, y+.5, np.ones_like(x)] @ np.linalg.inv(k).T)*d[y,x,None]
    rot = np.array(p["R"]).reshape(3, 3)
    if not np.allclose(rot.T@rot, np.eye(3), atol=1e-5) or np.linalg.det(rot) < .999:
        raise ValueError("Invalid D2C rotation")
    points = points @ rot.T + np.asarray(p["t_mm"])*.001
    u, v, z = points.T
    u, v = u/z, v/z
    # Orbbec ROS camera_info maps the native order to OpenCV [0,1,3,4,2].
    k1, k2, k3, p1, p2 = p["color_D"]
    r2 = u*u+v*v
    radial = 1+r2*(k1+r2*(k2+r2*k3))
    fx, fy, cx, cy = p["color"]
    x = np.rint(fx*(u*radial+2*p1*u*v+p2*(r2+2*u*u))+cx).astype(int)
    y = np.rint(fy*(v*radial+p1*(r2+2*v*v)+2*p2*u*v)+cy).astype(int)
    valid = (x>=0) & (x<640) & (y>=0) & (y<480) & (z>0)
    out = np.full((480, 640), np.inf)
    np.minimum.at(out, (y[valid], x[valid]), z[valid])
    out[~np.isfinite(out)] = np.nan
    return out
