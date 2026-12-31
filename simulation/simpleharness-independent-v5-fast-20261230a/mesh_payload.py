"""Support vertices of the active L1-04 and L3-02 collision meshes.
Only for the carried-object guard. No change to the simulation or robot API.
"""
import hashlib,json,os
from pathlib import Path
import numpy as np
from robot_tasks.robots.transforms import pose_transform

VERSION='payload_mesh_v1'
BASE_SHA='476be8a2e554cf3ef7b49d16a9b3e39d65694fd268ec7533bb4a270d6835af22'
SPECS={'L1-04':{'lower_cup':(49,480),'upper_cup':(49,480)},
       'L3-02':{'anchor':(1,250754),'nut':(1,80256)}}

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def transform(T,v):return v@T[:3,:3].T+T[:3,3]
def support(task,key,parts):
    vertices=np.concatenate(parts)
    if (len(parts),len(vertices))!=SPECS[task][key] or not np.isfinite(vertices).all():
        raise ValueError(f'Unexpected collision mesh for {task}/{key}')
    if task=='L1-04':return np.unique(vertices,axis=0)
    # For plane contact in every possible orientation, the minimum and
    # maximum projections occur at convex hull vertices. Keep real vertices
    # only. Never construct new contact faces or change PhysX collision shapes.
    from scipy.spatial import ConvexHull
    return vertices[ConvexHull(vertices).vertices]

def mesh_points(stage,paths,task):
    from pxr import Usd,UsdGeom,UsdPhysics
    if set(paths)!=set(SPECS[task]):raise ValueError('Unexpected tracked bodies')
    cache=UsdGeom.XformCache()
    def mat(pm):return np.asarray(cache.GetLocalToWorldTransform(pm)).T
    result={}
    for key,path in paths.items():
        pm=stage.GetPrimAtPath(path)
        inv=np.linalg.inv(mat(pm));parts=[]
        for child in Usd.PrimRange(pm):
            if not child.HasAPI(UsdPhysics.CollisionAPI):continue
            if not UsdPhysics.CollisionAPI(child).GetCollisionEnabledAttr().Get():continue
            if child.GetTypeName()!='Mesh':raise ValueError('Expected only mesh colliders')
            v=UsdGeom.Mesh(child).GetPointsAttr().Get()
            parts.append(transform(inv@mat(child),np.asarray(v,dtype=np.float64)))
        result[key]=support(task,key,parts)
    return result

def payloads(scene):
    out={arm:[] for arm in scene.config.arms}
    for key,row in scene.measure().items():
        if key in scene.fixed_names:continue
        for arm,entries in out.items():
            if min(row['fingers'][arm])>.05:
                pts=transform(pose_transform(row['pose']),scene._mesh_support[key])
                entries.append(dict(surface_points_world=pts.tolist(),source='measured collider support vertices; collision only'))
    return out

def install(task,out):
    if task not in SPECS:return
    from robot_tasks.tasks.bench import delivered_scene
    if sha(delivered_scene.__file__)!=BASE_SHA:raise RuntimeError('Changed delivered scene')
    cls=delivered_scene.DeliveredScene
    if hasattr(cls,'_mesh_install'):raise RuntimeError('Duplicate mesh hook')
    original,start=cls.planning_payloads,cls.__init__
    path=Path(out).with_suffix('.mesh.json')
    def record(scene):
        tmp=path.with_suffix('.tmp'+str(os.getpid()))
        tmp.write_text(json.dumps(scene._mesh_info,sort_keys=True)+'\n')
        tmp.replace(path)
    def init(scene,*args,**kwargs):
        start(scene,*args,**kwargs)
        if scene.config.task_id!=task:return
        scene._mesh_support=mesh_points(scene.stage,scene.paths,task)
        scene._mesh_info=dict(revision=VERSION,digest=sha(__file__),native=BASE_SHA,task=task,
                              counts={k:len(v) for k,v in scene._mesh_support.items()},used=[],queried=False)
        record(scene)
    def updated(scene):
        if scene.config.task_id!=task:return original(scene)
        value=payloads(scene)
        r=scene._mesh_info
        counts={len(row['surface_points_world']) for entries in value.values() for row in entries}
        if not r['queried'] or counts-set(r['used']):
            r.update(queried=True,used=sorted(counts|set(r['used'])))
            record(scene)
        return value
    cls._mesh_install=VERSION
    cls.planning_payloads=updated
    cls.__init__=init
