"""Offline sensitivity study for the empty workbench. Never writes a camera pose."""
from dataclasses import replace

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import differential_evolution, least_squares
from scipy.spatial.transform import Rotation

from simpleharness.adapters.llm4robot import r5_calibration as r5
from simpleharness.adapters.llm4robot.r5_kinematics import forward

from . import overview_depth as depth


def desk_plane(z, k):
    """This station only. Use the visible desk away from grippers, wall and wiring."""
    if z.shape != depth.SHAPE:
        raise ValueError("Unexpected native depth grid")
    y, x = np.indices(z.shape)
    keep = (x > 50) & (x < 590) & (y > 288) & (y < 375) & (z > .4) & (z < 1.1)
    pts = np.c_[x[keep]+.5, y[keep]+.5, np.ones(keep.sum())] @ np.linalg.inv(k).T * z[keep, None]
    valid = np.ones(len(pts), bool)
    for limit in (.020, .009, .006, .005):
        if valid.sum() < 30000:
            raise ValueError("Insufficient unobstructed desk")
        selected = pts[valid]
        center = selected.mean(0)
        cov = (selected-center).T @ (selected-center)
        normal = np.linalg.eigh(cov)[1][:, 0]
        if normal[1] > 0:
            normal = -normal
        offset = -center @ normal
        errors = abs(pts @ normal + offset)
        valid = errors < limit
    if normal[1] > -.7 or valid.mean() < .85 or offset <= 0:
        raise ValueError("Inconsistent table region")
    return normal, float(offset), float(np.quantile(errors, .90)*1000)


def compare_stroke(model, views, normal, height):
    """Fix roll/pitch by desk normal, allowing an unknown base height and yaw.

    Indices 0 and 1 set the parameters. Index 2 is only a diagnostic comparison.
    Use the mesh distance grid for initialization, then the original surface metric.
    """
    if (len(views) != 12 or any(v.split != 'fit' or v.index not in (0, 1, 2) for v in views)):
        raise ValueError("Expected the first three training pairs per arm")
    u = np.array([1., 0, 0])
    u -= u.dot(normal)*normal
    u /= np.linalg.norm(u)
    basis = np.stack([u, np.cross(normal, u), normal])
    pivot = np.array([0., .07, .78])
    start = np.array([.19, 1.33, .89+height+pivot @ normal])

    def transform(par):
        r = Rotation.from_euler('z', par[0], degrees=True).as_matrix() @ basis
        return r, start+par[1:4]*.001-r @ pivot

    shift = np.array([105, 95, 85])
    grids = []
    for tree, _ in model.trees:
        mask = np.ones((161, 191, 171), bool)
        mask[tuple(np.rint(tree.data*1000+shift).astype(int).T)] = False
        grids.append(distance_transform_edt(mask).astype('f'))
    train = [v for v in views if v.index in (0, 1)]
    subset = [replace(v, points=v.points[::max(1, len(v.points)//40)][:40]) for v in train]
    opens = np.concatenate([np.full(len(v.points), v.opening) for v in subset])

    def loss(par):
        r, t = transform(par)
        local = np.concatenate([((v.points @ r.T+t-v.position) @ v.axes)*1000 for v in subset])
        distances = []
        for sign, grid in zip((1, -1), grids, strict=True):
            arr = local + shift
            arr[:, 1] -= sign*par[4]*opens
            distances.append(map_coordinates(grid, arr.T, order=1, mode='constant', cval=60))
        return np.log1p((np.minimum(*distances)/3)**2).mean()

    def exact(par, samples):
        r, t = transform(par)
        # Scaling applies to this numerical copy only. Never map this into a motor command.
        return [r5.residuals(model, replace(v, opening=v.opening*par[4]/35), r, t)[1]*1000
                for v in samples]

    cases = []
    for fixed in (35, 40, 44, None):
        limits = [(-12, 12), (-80, 80), (-90, 100), (-55, 30),
                  (27, 44) if fixed is None else (fixed, fixed)]
        seed = differential_evolution(loss, limits, tol=.0002, maxiter=55, popsize=9, seed=4)
        bounds = limits if fixed is None else limits[:4]

        def full(q):
            return q if fixed is None else np.r_[q, fixed]

        def refine(q):
            return np.concatenate(exact(full(q), train))

        result = least_squares(refine, seed.x[:len(bounds)], bounds=np.array(bounds).T,
                               loss='cauchy', f_scale=3, max_nfev=80)
        q = full(result.x)
        rows = []
        for v, d in zip(views, exact(q, views), strict=True):
            rows.append(dict(arm=v.arm, index=v.index, opening=v.opening, n=len(d),
                             diagnostic_holdout=v.index == 2, surface_p90_mm=float(np.quantile(d, .9)),
                             surface_median_mm=float(np.median(d)), within_2mm=float(np.mean(d < 2))))
        cases.append(dict(fixed=fixed is not None, stroke_mm=float(q[4]), converged=bool(result.success),
                          diagnostic_max_p90_mm=max(r["surface_p90_mm"] for r in rows if r["diagnostic_holdout"]),
                          stats=rows))
    return cases


def assess(root, meshes):
    from .real_calibration import combine, diagnose, load_shot
    # Reuse the acquisition, identity, distinct pose, timing and mesh checks.
    diag = diagnose(root, meshes)
    rows, views, normals, offsets, fk = [], [], [], [], []
    for arm in ("left", "right"):
        for index in range(3):
            folder = root/f"{arm}-{index}"
            shots = [load_shot(folder/s) for s in ("first", "second")]
            _, _, pair = combine(arm, index, shots)
            views.extend(pair)
            for (info, z), view in zip(shots, pair, strict=True):
                n, h, err = desk_plane(z, depth.intrinsics(info["profile"]))
                normals.append(n)
                offsets.append(h)
                state = info["trace"][len(info["trace"])//2][arm]
                base = np.array(info["world"]["world_from_base"][arm])
                sim, _ = forward(np.deg2rad(state["joints"]))
                fk.append(float(np.linalg.norm(base[:3, :3] @ sim + base[:3, 3]-view.position)*1000))
                rows.append(dict(arm=arm, index=index, opening=view.opening,
                                 normal=n.tolist(), camera_height_mm=h*1000, plane_p90_mm=err))
    up = np.mean(normals, axis=0)
    up /= np.linalg.norm(up)
    spread = float(np.degrees(np.arccos(np.clip(np.array(normals) @ up, -1, 1))).max())
    if spread > .5 or np.ptp(offsets) > .005:
        raise ValueError("Inconsistent table planes, inspect scene")
    model = r5.Fingers(meshes)
    original = r5.fit(model, views)
    tilt = float(np.degrees(np.arccos(np.clip(up @ original[2, :3], -1, 1))))
    return dict(accepted=False, deployable=False, training_only=True, scope="first three fit pairs per arm",
                audited_training_poses=diag["fit_positions"], desk=rows, max_desk_angle_from_mean_deg=spread,
                original_fit_vs_desk_deg=tilt, initial_fk_difference_mm=[min(fk), max(fk)],
                stroke_comparison=compare_stroke(model, views, up, np.mean(offsets)))
