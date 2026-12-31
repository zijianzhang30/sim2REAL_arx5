"""One-turn L3-02. Read the recorded collision meshes, in the local rigid frames."""
import ctypes as ct
import hashlib
import math
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from functools import lru_cache

if __package__:
    from .physical_v2 import axes, require
else:
    from physical_v2 import axes, require

EXPECTED = ('75fb1e99459292244ed8e7df6bf113d9a1a320688f87479b1bae3dc3300388c6',
            '2dabab51dbeb0109a4cf4c057572f45ec3d049585adde239b8934ea2aaeff342')
KEYS = (b'xformOp', b'contactOffset', b'restOffset', b'point3f[] points =',
        b'faceVertexCounts =', b'faceVertexIndices =', b'physics:approximation =', b'sdfResolution')
# Post-hoc study tolerance based on the two contact offsets, not a solver error bound.
BAND_MM = .020 + .020
_CACHE = {}


def read_meshes(scene_path):
    raw = Path(scene_path).read_bytes()
    start = raw.index(b'def Xform "AnchorBody"')
    body = raw[start:raw.index(b'def Mesh "SteppedMoldedShell"', start)]
    meshes = body.split(b'def Mesh ')[1:3]
    require(len(meshes) == 2, 'Missing L3-02 meshes')
    for i, block in enumerate(meshes):
        lines = [l.strip() for l in block.split(b'def ')[0].splitlines()
                 if any(k in l for k in KEYS)]
        digest = hashlib.sha256(b'\n'.join(lines)).hexdigest()
        require(digest == EXPECTED[i], 'Unvalidated mesh or collision settings')
        if digest not in _CACHE:
            _CACHE[digest] = parse_mesh(i, lines)
    return tuple(_CACHE[h] for h in EXPECTED)


def parse_mesh(i, lines):
    def arr(key, dtype):
        ln = next(l for l in lines if key in l)
        buf = ln.split(b'= [')[1].split(b']')[0].replace(b'(', b'').replace(b')', b'')
        return np.fromstring(buf.decode('ascii'), sep=',', dtype=dtype)
    pts = arr(b'point3f[] points =', np.float64).reshape((-1, 3))*1000
    counts = arr(b'faceVertexCounts =', np.int64)
    ids = arr(b'faceVertexIndices =', np.int64)
    require(counts.min() >= 3 and counts.sum() == len(ids) and ids.min() >= 0 and
            ids.max() < len(pts) and np.isfinite(pts).all(), 'Invalid surface')
    offsets = np.cumsum(counts)-counts
    ts = []
    for j in range(1, int(counts.max())-1):
        k = offsets[counts > j+1]
        ts.append(np.stack([ids[k], ids[k+j], ids[k+j+1]], axis=1))
    faces = np.concatenate(ts)
    z = pts[faces, 2]
    # Only discard faces provably outside the interaction zone (guard in obstruction).
    sel = faces[(z.max(axis=1) >= 116.) if i == 0 else (z.min(axis=1) <= 4.)]
    used, inv = np.unique(sel.ravel(), return_inverse=True)
    return np.ascontiguousarray(pts[used]), np.ascontiguousarray(inv.reshape(-1, 3), dtype=np.int64)


@lru_cache(maxsize=1)
def kernel():
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp)/'sweep.so'
        subprocess.run(['cc', '-std=c99', '-O3', '-shared', '-fPIC',
                        str(Path(__file__).with_name('sweep.c')), '-o', str(lib), '-lm'], check=True)
        f = ct.CDLL(str(lib)).sweep
        f.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_int]*2
        f.restype = ct.c_double
        return f


def projected_overlap(a, t, b, u):
    for p, tri in ((a, t), (b, u)):
        require(p.ndim == tri.ndim == 2 and p.shape[1] == tri.shape[1] == 3
                and p.dtype == np.float64 and tri.dtype == np.int64
                and p.flags.c_contiguous and tri.flags.c_contiguous
                and np.isfinite(p).all() and 0 < len(tri) < 2**29
                and 0 <= tri.min() and tri.max() < len(p), 'Invalid geometry input')
    z = kernel()(a.ctypes.data, t.ctypes.data, len(t), b.ctypes.data, u.ctypes.data, len(u))
    require(math.isfinite(z), 'Invalid sweep')
    return max(0., z)


def obstruction(meshes, anchor, nut):
    """Largest axial obstruction in mm when sliding straight out at fixed attitude.
    This is a geometric diagnostic, not penetration depth or a dynamics replay.
    """
    (a, t), (b, u) = meshes
    x, y = np.array(axes(anchor)), np.array(axes(nut))
    offset = 1000*(np.array(nut[:3])-np.array(anchor[:3]))
    cos = float(np.clip(x[2] @ y[2], -1., 1.))
    low = float(offset @ x[2])-10.001*math.sqrt(1.-cos*cos)
    require(cos > 0 and low > 116. and low+4*cos > 120.,
            'Pose outside verified one-turn end region, manual review required')
    q = np.ascontiguousarray((b @ y + offset) @ x.T)
    return projected_overlap(a, t, q, u)

