"""Focused checks against the benchmark's public native RGB-D projection."""

from dataclasses import replace
import math
import unittest
from unittest.mock import patch

import numpy as np

from sim.pyrualean import r5_geometry
from robot_tasks.cameras.depth import depth_array, resolve_depth_queries
from robot_tasks.types import DepthFrame, DepthQuery, RGBFrame


def make_frame(values, pose=(1, 2, 3, math.sqrt(0.5), 0, 0, math.sqrt(0.5))):
    depth = np.asarray(values, dtype='<f4')
    height, width = depth.shape
    return RGBFrame(
        'overview', 7.5, width, height, bytes(3 * width * height),
        {
            'intrinsics_fx_fy_cx_cy': [9, 7, 2, 1],
            'distortion': [0.0] * 5,
            'resolution': [width, height],
            'T_world_camera_pose_wxyz': pose,
            'capture_id': 13,
            'simulation_time_s': 7.5,
        },
        DepthFrame('overview', 7.5, width, height, depth.tobytes(), 13),
    )


class NativeProjectionTest(unittest.TestCase):
    def setUp(self):
        self.frame = make_frame([[2, 3, np.nan, 3], [4, 3, 2, 1]])

    def test_single_and_dense_map_agree_with_native_projection(self):
        frame = self.frame
        dense = r5_geometry.world_map(frame)
        self.assertEqual(dense.shape, (frame.height, frame.width, 3))
        self.assertEqual(dense.dtype, np.float32)
        pixels = [(row, col) for row in range(frame.height) for col in range(frame.width)]
        expected = resolve_depth_queries((frame,), tuple(
            DepthQuery(frame.camera, col, row, frame.width, frame.height) for row, col in pixels))
        for (row, col), native in zip(pixels, expected):
            if native['status'] == 'no_depth':
                self.assertTrue(np.isnan(dense[row, col]).all())
                with self.assertRaisesRegex(ValueError, 'no valid depth'):
                    r5_geometry.back_project(frame, row, col)
                continue
            with self.subTest(row=row, col=col):
                point = r5_geometry.back_project(frame, row, col, camera='cam_head', step=43)
                self.assertEqual(point['pixel'], (row, col))
                self.assertEqual(point['image_size'], (frame.height, frame.width))
                self.assertEqual((point['camera'], point['step']), ('cam_head', 43))
                self.assertEqual(point['depth_m'], native['depth_z_m'])
                np.testing.assert_allclose(point['world_xyz'], native['point_world_m'], atol=1e-12)
                np.testing.assert_allclose(dense[row, col], native['point_world_m'], atol=1e-6)

    def test_invalid_is_nan_even_when_world_origin_is_a_valid_point(self):
        frame = make_frame([[np.nan, 1, 1], [1, 1, 2]], pose=(0, 0, 2, 1, 0, 0, 0))
        dense = r5_geometry.world_map(frame)
        np.testing.assert_array_equal(dense[1, 2], (0, 0, 0))
        self.assertTrue(np.isnan(dense[0, 0]).all())
        self.assertEqual(r5_geometry.back_project(frame, 1, 2)['world_xyz'], (0, 0, 0))

    def test_batch_validates_depth_once_and_keeps_order_missing_points_and_duplicates(self):
        pixels = [(1, 2), (0, 2), (0, 1), (2, 0), (1, 2)]
        with patch.object(r5_geometry, 'depth_array', wraps=depth_array) as validated:
            output = r5_geometry.back_project_batch(self.frame, pixels)
            validated.assert_called_once_with(self.frame)
        points = output['results']
        self.assertEqual([point['pixel'] for point in points], pixels)
        self.assertEqual([point['error'] for point in points],
                         [None, 'no valid depth at pixel', None, 'pixel out of bounds', None])
        self.assertEqual(points[0], points[-1])
        self.assertIsNone(points[1]['world_xyz'])
        self.assertIsNone(points[3]['depth_m'])
        summary = output['summary']
        self.assertEqual((summary['valid_count'], summary['total_count']), (3, 5))
        np.testing.assert_allclose(summary['median_xyz'], points[0]['world_xyz'])
        empty = r5_geometry.back_project_batch(self.frame, [(0, 2), (-1, 0)])['summary']
        self.assertEqual(empty, {'valid_count': 0, 'total_count': 2, 'median_xyz': None})

    def test_pixel_and_frame_validation(self):
        frame = self.frame
        self.assertEqual(r5_geometry.back_project_batch(frame, np.array([1, 2]))['summary']['valid_count'], 1)
        for invalid in (None, [], [True, 0], [0.5, 1], [(0, 1, 2)], [(0, 0)] * 51):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                r5_geometry.back_project_batch(frame, invalid)
        with self.assertRaisesRegex(ValueError, 'out of bounds'):
            r5_geometry.back_project(frame, 0, frame.width)
        stale = replace(frame, depth=replace(frame.depth, capture_id=12))
        with self.assertRaisesRegex(ValueError, 'capture or calibration disagree'):
            r5_geometry.world_map(stale)
        distorted = replace(frame, calibration={**frame.calibration, 'distortion': [0.1, 0, 0, 0]})
        query = DepthQuery(frame.camera, 0, 1, frame.width, frame.height)
        expected, = resolve_depth_queries((distorted,), (query,))
        np.testing.assert_allclose(r5_geometry.back_project(distorted, 1, 0)['world_xyz'], expected['point_world_m'])
        with self.assertRaisesRegex(ValueError, 'rectified RGB-D'):
            r5_geometry.world_map(distorted)

    def test_camera_meta_uses_native_intrinsics_and_camera_to_world_axes(self):
        metadata = r5_geometry.camera_meta(self.frame)
        self.assertEqual(metadata['shape'], [2, 4, 3])
        self.assertTrue(metadata['has_depth'])
        self.assertEqual(metadata['intrinsic_matrix'], [[9, 0, 2], [0, 7, 1], [0, 0, 1]])
        transform = np.asarray(metadata['extrinsic_matrix'])
        np.testing.assert_allclose(transform @ [0, 0, -2, 1], [1, 2, 1, 1], atol=1e-12)
        np.testing.assert_allclose(transform[:3, :3] @ [0, 1, 0], [-1, 0, 0], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
