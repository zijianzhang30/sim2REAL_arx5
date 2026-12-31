"""Static Gemini 305 registration evidence. No robot world transform or control transport."""
import argparse
import json
from pathlib import Path
import numpy as np
from simpleharness.perception.geometry import Camera
from simpleharness.perception.calibrated_views import View

SERIALS = {"left": "CV2C86100180", "right": "CV2C8610015R"}


def register_static(side, profile, rgb, raw):
    """Project factory rectified Z into undistorted RGB. Output frame is local to the camera."""
    import cv2
    if (side not in SERIALS or profile["serial"] != SERIALS[side] or profile["side"] != side
            or rgb.shape != (480,848,3) or rgb.dtype != np.uint8
            or raw.shape != (480,848) or raw.dtype != np.uint16):
        raise ValueError("Unexpected camera, image dimension or raw depth format")
    color, depth = profile["color"], profile["depth"]
    if color["model"].split(".")[-1] != "BROWN_CONRADY_K6" or np.any(depth["D"]):
        raise ValueError("Requires Brown-Conrady K6 RGB and rectified optical Z")
    kc, kd = (np.asarray(p["K"], dtype=float) for p in (color, depth))
    wc = Camera(kc, np.eye(4), 848, 480)
    dz = float(profile["scale_mm"]) * .001
    tf = np.eye(4)
    tf[:3,:3] = profile["R"]
    tf[:3,3] = np.array(profile["t_mm"]) * .001
    Camera(kd, tf, 848, 480)
    if not 0 < dz <= .01 or not np.isfinite(color["D"]).all():
        raise ValueError("Invalid depth scale or distortion")
    u8 = cv2.undistort(rgb, kc, np.asarray(color["D"], dtype=float), None, kc)
    y,x = np.nonzero((raw != 0) & (raw != 65535))
    rays = np.linalg.solve(kd, np.stack([x,y,np.ones_like(x)]))
    pts = tf[:3,:3] @ (rays * (raw[y,x]*dz)) + tf[:3,3:4]
    pts = pts[:,pts[2]>0]
    u,v = np.rint((kc @ pts)[:2] / pts[2]).astype(np.int64)
    keep = (u>=0)&(u<848)&(v>=0)&(v<480)
    z = np.full(raw.shape,np.inf,dtype=np.float32)
    np.minimum.at(z, (v[keep],u[keep]), pts[2,keep])
    z[~np.isfinite(z)] = np.nan
    if not np.isfinite(z).any():
        raise ValueError("No usable optical depth")
    return View(wc,u8,profile["depth_system_s"],side+"_optical_static_only",depth=z)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args=parser.parse_args()
    for side in SERIALS:
        d=args.root/side
        p=json.loads((d/"profile.json").read_text())
        with np.load(d/"raw.npz",allow_pickle=False) as a:
            view=register_static(side,p,a["rgb"],a["depth"])
        with (d/"rectified.npz").open("xb") as f:
            np.savez_compressed(f,rgb=view.rgb,depth_m=view.depth,K=view.camera.intrinsics)
        print(side,view.source,round(np.isfinite(view.depth).mean(),4),float(np.nanmedian(view.depth)))


if __name__ == "__main__":
    main()
