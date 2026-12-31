"""Overview RGB-D observation adapter. No motion, enable, reset or SDK control calls."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.ndimage import map_coordinates
from simpleharness.perception.geometry import Camera

from . import overview_depth as sensor, r5_capture
from .v5_station import OVERVIEW, StationWorld, rigid

CAL = "calibration/arx_r5_real_station_20261208.json"


def calibration(station, world):
    raw = (station / CAL).read_bytes()
    if sha256(raw).hexdigest() != world.files[CAL]:
        raise ValueError("Station calibration changed")
    data = json.loads(raw)
    cam = data["overview_camera"]
    if (cam["image_size_wh"] != [640,480] or
            cam["distortion_order"] != ["k1","k2","p1","p2","k3"] or
            data["conventions"]["workbench_api_arm_by_overview_side"] != OVERVIEW):
        raise ValueError("Wrong camera model or mounting convention")
    # Calibration uses the left/right sides of the overview. Task roles are reversed.
    poses = [world.transforms[role] @ rigid(cam[side+"_base_from_camera"])
             for side,role in OVERVIEW.items()]
    if not np.allclose(*poses, rtol=0, atol=1e-6):
        raise ValueError("Independent base chains disagree")
    d = np.asarray(cam["distortion_coefficients"],float)
    if d.shape != (5,) or not np.isfinite(d).all():
        raise ValueError("Invalid RGB distortion")
    return Camera(cam["camera_matrix"],poses[0],640,480), d


def rectification(camera, distortion):
    """Destination pinhole centres -> source distorted RGB centres (OpenCV)."""
    v,u = np.indices((camera.height,camera.width), dtype=float)
    k = camera.intrinsics
    x,y = (u-k[0,2])/k[0,0], (v-k[1,2])/k[1,1]
    k1,k2,p1,p2,k3 = distortion
    r = x*x+y*y
    scale = 1+r*(k1+r*(k2+r*k3))
    col = k[0,0]*(x*scale+2*p1*x*y+p2*(r+2*x*x))+k[0,2]
    row = k[1,1]*(y*scale+p1*(r+2*y*y)+2*p2*x*y)+k[1,2]
    return np.stack([row,col])


def register(rgb, optical_m, profile, camera, grid):
    if (rgb.shape!=(480,640,3) or rgb.dtype!=np.uint8 or optical_m.shape!=sensor.SHAPE
            or grid.shape!=(2,480,640) or not np.isfinite(grid).all()
            or not np.issubdtype(optical_m.dtype,np.floating)):
        raise ValueError("Expected native RGB and metric optical depth")
    sensor.intrinsics(profile)
    for name, n in [('R',9),('t_mm',3),('color_D',5),('color',4)]:
        values=np.asarray(profile[name],float)
        if values.shape!=(n,) or not np.isfinite(values).all():
            raise ValueError("Invalid device registration")
    if min(profile["color"][:2])<=0:
        raise ValueError("Invalid color intrinsics")
    # First use the device D2C model to reach raw RGB pixels (nearest positive Z).
    # The station survey describes those pixels, not the native depth raster.
    raw = sensor.color_projection(optical_m,profile)
    image = np.stack([map_coordinates(c,grid,order=1,mode="constant",cval=0)
                      for c in rgb.transpose(2,0,1)],axis=2)
    depth = map_coordinates(raw,grid,order=0,mode="constant",cval=np.nan).astype(np.float32)
    depth[~np.isfinite(depth)|(depth<=0)] = np.nan
    if not np.isfinite(depth).any():
        raise ValueError("No registered depth")
    meta = dict(intrinsic_matrix=camera.intrinsics.tolist(),distortion=[0.]*5,
                extrinsic_matrix=(camera.camera_to_world @ np.diag([1,-1,-1,1])).tolist())
    return image,depth,meta


class Overview:
    def __init__(self,station,world):
        self.station,self.world = station,world
        self.camera,d = calibration(station,world)
        self.grid = rectification(self.camera,d)
        self.identity = self.last_stamp = None
        self.seen = set()

    def capture(self, packet, folder):
        root = folder/"rgbd"
        root.mkdir()
        token = packet["observation_id"]
        if token in self.seen or not 0 <= time.time()-packet["timestamp_s"] < 5:
            raise ValueError("Reused or late RGB-D observation")
        self.seen.add(token)
        if StationWorld(self.station).files!=self.world.files:
            raise ValueError("Changed calibration")
        before,first = r5_capture.rgb()
        trace = [r5_capture.state(self.station,self.world)]
        with ThreadPoolExecutor(1) as pool:
            job = pool.submit(sensor.acquire,12)
            while not job.done():
                time.sleep(.085)
                trace.append(r5_capture.state(self.station,self.world))
            profile, stamps, mm = job.result()
        after,last = r5_capture.rgb()
        r5_capture.steady(trace)
        if (last<=first or any(not trace[0][a]["feedback_s"] < stamps[0,2]/1e9
                < stamps[-1,2]/1e9 < trace[-1][a]["feedback_s"] for a in OVERVIEW)
                or self.last_stamp is not None and stamps[0,2]<=self.last_stamp
                or time.monotonic_ns()-stamps[-1,2] > 500_000_000):
            raise ValueError("Unbracketed or stale RGB-D pair")
        self.last_stamp=int(stamps[-1,2])
        if self.identity is not None and profile!=self.identity:
            raise ValueError("Depth profile changed")
        self.identity=profile
        for arm in OVERVIEW:
            if max(abs(np.array(trace[0][arm]["joints"])-packet["state"][arm]["joints_deg"]))>.2:
                raise ValueError("Arm changed between host and RGB-D captures")
        # Use the host observation's exact RGB for the Cell and check the bracketing
        # frames. Do not associate a burst with a different view or moving scene.
        with Image.open(packet["images"]["overview"]) as im:
            rgb=np.array(im.convert("RGB"))
        for buf in (before,after):
            with Image.open(BytesIO(buf)) as im:
                other=np.asarray(im.convert("RGB"),dtype=float)
            if other.shape!=rgb.shape:
                raise ValueError("RGB dimensions changed")
            block=np.abs(other-rgb).reshape(30,16,40,16,3).mean(axis=(1,3,4))
            if block.max()>24 or block.mean()>4:
                raise ValueError("Overview scene changed during depth capture")
        image,depth,meta=register(rgb,sensor.stable(mm),profile,self.camera,self.grid)
        record=dict(observation_id=token,rgb_ids=[first,last],depth_stamps=stamps.tolist(),
                    camera_meta=meta,profile=profile,calibration_sha256=self.world.files[CAL],
                    hardware_sync=False,source="station_survey_and_factory_d2c",
                    valid_fraction=float(np.isfinite(depth).mean()))
        Image.fromarray(image).save(root/"overview.png")
        np.save(root/"depth_m.npy",depth)
        (root/"metadata.json").write_text(json.dumps(record,indent=2,allow_nan=False))
        return image,depth,meta


def table_check(camera, depth):
    """Station-specific diagnostic. A flat table is necessary but not proof of XY accuracy."""
    v,u=np.indices(depth.shape)
    mask=(u>=70)&(u<570)&(v>=330)&(v<445)&np.isfinite(depth)&(depth>.45)&(depth<1.10)
    if mask.sum()<5000:
        raise ValueError("Insufficient visible table")
    rays=np.c_[u[mask],v[mask],np.ones(mask.sum())]@np.linalg.inv(camera.intrinsics).T
    xyz=rays*depth[mask,None]@camera.camera_to_world[:3,:3].T+camera.camera_to_world[:3,3]
    # Estimate the table plane while rejecting objects standing on it.
    keep=np.ones(len(xyz),dtype=bool)
    for width in (.04,.015,.008,.005):
        if keep.sum()<max(5000,len(xyz)*.5):
            raise ValueError("Insufficient table inliers")
        X=np.c_[xyz[keep,:2],np.ones(keep.sum())]
        plane=np.linalg.lstsq(X,xyz[keep,2],rcond=None)[0]
        keep=abs(xyz[:,2]-xyz[:,:2]@plane[:2]-plane[2])<width
    if keep.sum()<max(5000,len(xyz)*.5):
        raise ValueError("Table fit inconclusive")
    z=xyz[keep,2]
    p90=float(np.percentile(abs(z-np.median(z)),90)*1000)
    return dict(table_points=int(len(z)),median_world_z_m=float(np.median(z)),
                tilt_deg=float(np.degrees(np.arctan(np.linalg.norm(plane[:2])))),
                horizontal_p90_mm=p90,within_5mm=p90<=5,independent_xy_verified=False)


class DepthAccess:
    """One immutable aligned view per host observation, never a cached previous step."""
    def __init__(self, source):
        self.source=source
        self.token=None

    def update(self, packet, folder):
        self.token=None
        rgb,z,meta=self.source.capture(packet,folder)
        report=table_check(self.source.camera,z)
        (folder/'rgbd'/'table.json').write_text(json.dumps(report,indent=2))
        if not report['within_5mm']:
            raise ValueError("Registered table exceeds 5 mm horizontal consistency tolerance")
        self.rgb,self.depth,self.meta=rgb,z,meta
        self.token=packet["observation_id"]

    def read(self, token, op, name):
        if name!="overview" or self.token is None or token!=self.token:
            raise ValueError("Only the current overview observation has RGB-D")
        return {"image":self.rgb,"depth":self.depth,"camera_meta":self.meta}[op]


def validate_landmarks(camera, profile, world, record):
    """Independent surveyed targets, not an in-sample reprojection round trip."""
    if (record.get("station_files") != world.files or record.get("profile") != profile
            or record.get("independent") is not True or record.get("synthetic") is not False):
        raise ValueError("No matching independent RGB-D validation")
    points = np.asarray(record["points"],float)
    # row, col, registered depth in m, independently measured world X,Y,Z in m
    if (points.ndim!=2 or points.shape[1]!=6 or len(points)<3 or not np.isfinite(points).all()
            or np.linalg.matrix_rank(points[:,3:5]-points[:1,3:5])<2):
        raise ValueError("Expected non-collinear surveyed world targets")
    xyz=np.array([camera.back_project((r,c),d) for r,c,d in points[:,:3]])
    peak=float(np.max(np.linalg.norm(xyz-points[:,3:],axis=1))*1000)
    if not np.isfinite(peak) or peak>5:
        raise ValueError("Independent RGB-D validation exceeds 5 mm")
    return peak


def diagnose(station, out, capture=None, *, for_trial=False):
    """Static capture or archived replay. No Host or model requests."""
    world=StationWorld(station)
    view=Overview(station,world)
    out.mkdir(parents=True,exist_ok=False)
    if capture is None:
        capture=out/'capture'
        info,mm=r5_capture.capture(capture,station)
    else:
        if for_trial:
            raise ValueError("An archive cannot authorize a live observation")
        info=json.loads((capture/'capture.json').read_bytes())
        with np.load(capture/'burst.npz',allow_pickle=False) as archive:
            mm=archive['mm']
    if info['world']!=world.evidence or info['model']!=r5_capture.MODEL:
        raise ValueError("Different capture geometry")
    with Image.open(capture/'overview.jpg') as im:
        rgb=np.asarray(im.convert('RGB'))
    image,z,meta=register(rgb,sensor.stable(mm),info['profile'],view.camera,view.grid)
    Image.fromarray(image).save(out/'overview.png')
    np.save(out/'depth_m.npy',z)
    report=dict(table_check(view.camera,z),camera_meta=meta,station_files=world.files,
                profile=info['profile'],valid_fraction=float(np.isfinite(z).mean()),
                hardware_sync=False,motion_enabled=False)
    path=station/'analysis/biforge/overview_validation.json'
    if path.is_file():
        try:
            report['landmark_peak_mm']=validate_landmarks(view.camera,info['profile'],world,
                                                           json.loads(path.read_bytes()))
            report['independent_xy_verified']=True
        except (ValueError,KeyError,TypeError) as exc:
            report['landmark_error']=str(exc)
    report['checks_passed']=report['within_5mm'] and report['independent_xy_verified']
    (out/'report.json').write_text(json.dumps(report,allow_nan=False,indent=2))
    if for_trial and not report['checks_passed']:
        raise ValueError(f"全局深度未通过 5 mm 桌面及独立点验证，详见 {out/'report.json'}")
    return report


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--station',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--capture',type=Path,help='Replay a saved R5 burst without hardware access')
    args=parser.parse_args()
    result=diagnose(args.station,args.output,args.capture)
    print(json.dumps({k:result[k] for k in ('tilt_deg','horizontal_p90_mm','independent_xy_verified','checks_passed')}))
    raise SystemExit(0 if result['checks_passed'] else 2)
