import json
import math
import unittest

from sim.pyrualean.r5_motion_result import assess_motion_arrival
from robot_tasks.types import ArmCommand, ArmState, Feedback


def pose(x=0, y=0, angle=0):
    return x, y, 0, math.cos(angle / 2), 0, 0, math.sin(angle / 2)


class R5MotionArrivalTests(unittest.TestCase):
    def assess(self, commands, measured, status='completed', tolerance=0.005):
        return assess_motion_arrival(
            commands, measured, Feedback(status), cartesian_tolerance_m=tolerance,
        )

    def test_cartesian_error_uses_metres_and_shortest_rotation_in_radians(self):
        target = ArmCommand('left', 'cartesian_pose', pose(angle=math.pi - 0.005))
        observed = ArmState(tcp_pose_world_wxyz=pose(0.003, 0.002, -math.pi + 0.005))
        result = self.assess([target], {'left': observed})
        self.assertTrue(result['reached'])
        self.assertAlmostEqual(result['position_error_m'], math.hypot(0.003, 0.002))
        self.assertAlmostEqual(result['orientation_error_rad'], 0.01)
        self.assertIsNone(result['joint_error_rad'])
        json.dumps(result, allow_nan=False)

    def test_opposite_quaternion_signs_represent_the_same_pose(self):
        target = ArmCommand('left', 'cartesian_pose', pose(0.3, angle=1.3))
        observed = ArmState(tcp_pose_world_wxyz=target.values[:3] + tuple(-v for v in target.values[3:]))
        result = self.assess([target], {'left': observed})
        self.assertTrue(result['reached'])
        self.assertAlmostEqual(result['orientation_error_rad'], 0.0)

    def test_completed_status_cannot_mask_a_pose_miss(self):
        target = ArmCommand('left', 'cartesian_pose', pose())
        for observed in (pose(x=0.006), pose(angle=0.021)):
            with self.subTest(observed=observed):
                result = self.assess([target], {'left': ArmState(tcp_pose_world_wxyz=observed)})
                self.assertFalse(result['reached'])
                self.assertFalse(result['arrival_by_arm']['left']['within_tolerance'])

    def test_position_tolerance_comes_from_effective_native_settings(self):
        target = ArmCommand('left', 'cartesian_pose', pose())
        measured = {'left': ArmState(tcp_pose_world_wxyz=pose(x=0.002))}
        self.assertFalse(self.assess([target], measured, tolerance=0.001)['reached'])
        self.assertTrue(self.assess([target], measured, tolerance=0.005)['reached'])

    def test_feedback_failure_stays_failed_with_valid_endpoint_measurements(self):
        target = ArmCommand('left', 'cartesian_pose', pose())
        measured = {'left': ArmState(tcp_pose_world_wxyz=pose())}
        for status in ('rejected', 'collision_blocked', 'action_timeout', 'error'):
            with self.subTest(status=status):
                result = self.assess([target], measured, status=status)
                self.assertFalse(result['reached'])
                self.assertTrue(result['arrival_by_arm']['left']['within_tolerance'])
        self.assertTrue(self.assess([target], measured, status='executing')['reached'])

    def test_joint_targets_use_maximum_measured_error_without_wrapping(self):
        target = ArmCommand('right', 'joint_position', (0.0,) * 6)
        near = {'right': ArmState(joint_positions_rad=(0.01, -0.014, 0.009, 0.0, 0.0, 0.0))}
        result = self.assess([target], near)
        self.assertTrue(result['reached'])
        self.assertAlmostEqual(result['joint_error_rad'], 0.014)
        self.assertIsNone(result['position_error_m'])

        wrong = {'right': ArmState(joint_positions_rad=(0.0, 0.0, 0.0, 2 * math.pi, 0.0, 0.0))}
        self.assertFalse(self.assess([target], wrong)['reached'])

    def test_synchronized_move_requires_both_arms(self):
        targets = [ArmCommand(side, 'cartesian_pose', pose()) for side in ('left', 'right')]
        measured = {'left': ArmState(tcp_pose_world_wxyz=pose(x=0.001)),
                    'right': ArmState(tcp_pose_world_wxyz=pose(x=0.006))}
        result = self.assess(targets, measured)
        self.assertFalse(result['reached'])
        self.assertTrue(result['arrival_by_arm']['left']['reached'])
        self.assertFalse(result['arrival_by_arm']['right']['reached'])
        self.assertAlmostEqual(result['position_error_m'], 0.006)

    def test_missing_or_invalid_measurement_is_unknown(self):
        target = ArmCommand('left', 'cartesian_pose', pose())
        for observed in (None, (0.0,) * 7, (math.nan,) + pose()[1:]):
            with self.subTest(observed=observed):
                result = self.assess([target], {'left': ArmState(tcp_pose_world_wxyz=observed)})
                self.assertFalse(result['reached'])
                self.assertIsNone(result['position_error_m'])
                self.assertIsNone(result['arrival_by_arm']['left']['within_tolerance'])
                json.dumps(result, allow_nan=False)

    def test_gripper_only_has_no_motion_assessment(self):
        result = self.assess([ArmCommand('left', 'gripper', (0.0,))], {})
        self.assertFalse(result['reached'])
        self.assertEqual(result['arrival_by_arm'], {})


if __name__ == '__main__':
    unittest.main()
