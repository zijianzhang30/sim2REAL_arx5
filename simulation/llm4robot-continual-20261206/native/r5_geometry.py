"""World geometry from one public, natively paired R5 RGB-D frame."""

from __future__ import annotations

from numbers import Integral

import numpy as np

from robot_tasks.cameras.depth import depth_array, resolve_depth_queries
from robot_tasks.robots.transforms import finite_vector, pose_transform
from robot_tasks.types import DepthQuery, RGBFrame


MAX_PIXELS = 50  # Official PyRUA-Lean RoboCasa back_project_batch limit.


def _calibration(frame: RGBFrame):
    if frame.calibration is None:
        raise ValueError(f'{frame.camera}: camera calibration is unavailable')
    calibration = frame.calibration
    intrinsics = finite_vector(calibration.get('intrinsics_fx_fy_cx_cy', ()), 4, 'Camera intrinsics')
    if min(intrinsics[:2]) <= 0:
        raise ValueError(f'{frame.camera}: camera focal lengths must be positive')
    coefficients = calibration.get('distortion', ())
    if len(coefficients) not in {0, 4, 5, 8}:
        raise ValueError(f'{frame.camera}: invalid OpenCV distortion coefficients')
    distortion = finite_vector(coefficients, len(coefficients), 'Camera distortion')
    transform = pose_transform(calibration.get('T_world_camera_pose_wxyz', ()))
    return intrinsics, distortion, transform


def camera_meta(frame: RGBFrame) -> dict:
    """Return native camera geometry in the public PyRUA-Lean metadata shape."""
    intrinsics, distortion, transform = _calibration(frame)
    fx, fy, cx, cy = intrinsics.tolist()
    return {
        'shape': [frame.height, frame.width, 3],
        'intrinsic_matrix': [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
        'extrinsic_matrix': transform.tolist(),  # Camera to world: USD -Z forward, +Y up.
        'has_depth': frame.depth is not None,
        'distortion': distortion.tolist(),
    }


def _paired_geometry(frame: RGBFrame):
    depth = depth_array(frame)
    intrinsics, distortion, transform = _calibration(frame)
    if np.any(distortion):
        raise ValueError(f'{frame.camera}: R5 maps and batch projection require rectified RGB-D')
    return depth, intrinsics, transform


def _project(depth, rows, cols, intrinsics, transform, dtype):
    """Map native optical-axis depth to world coordinates with USD axes."""
    fx, fy, cx, cy = intrinsics
    x_ray, y_ray = (cols - cx) / fx, (rows - cy) / fy
    # Broadcasting shares one implementation across sparse and full-frame queries.
    # Compute one dense channel at a time instead of allocating H×W×3 ray and pose arrays.
    world = np.empty((*depth.shape, 3), dtype=dtype)
    for axis, (rx, ry, rz, translation) in enumerate(transform[:3]):
        world[..., axis] = depth * (rx * x_ray - ry * y_ray - rz) + translation
    return world


def _is_index(value) -> bool:
    return isinstance(value, Integral) and not isinstance(value, (bool, np.bool_))


def _pixel(row, col) -> tuple[int, int]:
    if not _is_index(row) or not _is_index(col):
        raise ValueError('Pixel indices must be integer (row, col).')
    return int(row), int(col)


def _pixels(pixels) -> list[tuple[int, int]]:
    try:
        count = len(pixels)
    except TypeError as exc:
        raise ValueError('Expected a (row, col) pair or a sequence of such pairs.') from exc
    if not 1 <= count <= MAX_PIXELS:
        raise ValueError(f'Expected between 1 and {MAX_PIXELS} pixel pairs.')
    if count == 2 and all(_is_index(value) for value in pixels):
        return [_pixel(*pixels)]
    try:
        return [_pixel(*value) for value in pixels]
    except TypeError as exc:
        raise ValueError('Every pixel must be an integer (row, col) pair.') from exc


def _sparse(frame: RGBFrame, pixels: list[tuple[int, int]]):
    """Project valid pixel depths together, preserving per-point errors and input order."""
    depth, intrinsics, transform = _paired_geometry(frame)
    results = []
    indices, rows, cols = [], [], []
    for index, (row, col) in enumerate(pixels):
        result = {'pixel': (row, col), 'world_xyz': None, 'depth_m': None, 'error': None}
        results.append(result)
        if not (0 <= row < frame.height and 0 <= col < frame.width):
            result['error'] = 'pixel out of bounds'
        elif not np.isfinite(depth[row, col]):
            result['error'] = 'no valid depth at pixel'
        else:
            result['depth_m'] = float(depth[row, col])
            indices.append(index)
            rows.append(row)
            cols.append(col)

    if indices:
        xyz = _project(depth[rows, cols], np.asarray(rows), np.asarray(cols), intrinsics, transform, np.float64)
        for index, point in zip(indices, xyz.tolist()):
            results[index]['world_xyz'] = tuple(point)
        median_xyz = tuple(np.median(xyz, axis=0).tolist())
    else:
        median_xyz = None
    return results, {'median_xyz': median_xyz, 'valid_count': len(indices), 'total_count': len(results)}


def back_project(frame: RGBFrame, row: int, col: int, *, camera: str | None = None,
                 resolution: str = 'high', step: int = -1) -> dict:
    """Return the visible surface point at (row, col), or raise for unavailable depth."""
    row, col = _pixel(row, col)
    if not (0 <= row < frame.height and 0 <= col < frame.width):
        raise ValueError(f'{frame.camera}: pixel out of bounds: {(row, col)}')
    query = DepthQuery(frame.camera, col, row, frame.width, frame.height)
    point, = resolve_depth_queries((frame,), (query,))
    if point['point_world_m'] is None:
        raise ValueError(f'{frame.camera}: no valid depth at pixel {(row, col)}')
    return {'pixel': (row, col), 'world_xyz': tuple(point['point_world_m']), 'depth_m': point['depth_z_m'],
            'camera': camera or frame.camera, 'resolution': resolution, 'step': step,
            'image_size': (frame.height, frame.width)}


def back_project_batch(frame: RGBFrame, pixels, *, camera: str | None = None,
                       resolution: str = 'high', step: int = -1) -> dict:
    """Project 1–50 pixels from one frame; invalid depth is local to the affected point."""
    results, summary = _sparse(frame, _pixels(pixels))
    return {'results': results, 'summary': summary, 'camera': camera or frame.camera,
            'resolution': resolution, 'step': step}


def world_map(frame: RGBFrame) -> np.ndarray:
    """Return native H×W×3 float32 world metres, with NaN at missing pixels."""
    depth, intrinsics, transform = _paired_geometry(frame)
    rows = np.arange(frame.height)[:, None]
    cols = np.arange(frame.width)[None, :]
    return _project(depth, rows, cols, intrinsics, transform, np.float32)
