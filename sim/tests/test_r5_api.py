"""CPU-only tests for the R5 policy API and the official cells toolkit.

Run with the adapter, native benchmark and official PyRUA-Lean on PYTHONPATH.
"""

from dataclasses import replace
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np
from PIL import Image

from harness_v1.pyrua_lean.episode_metrics import EpisodeMetrics
from pyrualean._backend import ToolError
from pyrualean.arms import ArmToolkit
from robot_tasks.types import ArmState, DepthFrame, Feedback, Observation, RGBFrame
from sim.pyrualean.run_pyrualean_r5 import LoggedToolkit, R5Backend, R5Robot, make_prompt


IDENTITY = (1.0, 0.0, 0.0, 0.0)
RGB_VALUES = {'overview': 40, 'left_wrist': 70, 'right_wrist': 100}


class SyncSimulator:
    def call(self, function, *args):
        return function(*args)


class FakeHost:
    def __init__(self, max_steps=0):
        self.config = SimpleNamespace(
            raw={'simulation': {'environment': 'tuojing_lab_v4'}},
            robot=SimpleNamespace(gripper=SimpleNamespace(width_limits_m=(0.01, 0.10))),
            arm_roles={'left': 'manipulation', 'right': 'manipulation'},
            arms=('left', 'right'), max_steps=max_steps, control_dt_s=0.1,
            instruction='Move the block.',
        )
        self.robot = self.backend = self
        self.tcp = (0.0, 0.0, 0.0, *IDENTITY)
        self.states = {
            side: ArmState(joint_positions_rad=(0.0,) * 6, gripper_width_m=0.1,
                           tcp_pose_world_wxyz=self.tcp)
            for side in self.config.arms
        }
        self.cartesian_completion_tolerance_m = 0.005
        self.limit = None
        self.assessment = SimpleNamespace(status='running')
        self.ticks = self.decisions = 0
        self.feedback = Feedback('completed')
        self.actions = []
        self.gripper_outcomes = []
        self.observation = None

    def state(self):
        return self.states.copy()

    def check_success(self):
        return False

    def time_s(self):
        return self.ticks * self.config.control_dt_s

    def record_assessment(self):
        pass

    def observe(self):
        if self.observation is None:
            depth = np.array([[2, 2, 2], [2, 2, np.nan]], dtype='<f4').tobytes()
            calibration = {
                'intrinsics_fx_fy_cx_cy': (2, 2, 1, 0),
                'T_world_camera_pose_wxyz': (1, 2, 3, *IDENTITY),
                'distortion': (), 'resolution': (3, 2),
                'simulation_time_s': self.time_s(), 'capture_id': self.ticks,
            }
            frames = tuple(
                RGBFrame(name, self.time_s(), 3, 2, bytes([value]) * 18, calibration,
                         DepthFrame(name, self.time_s(), 3, 2, depth, self.ticks))
                for name, value in RGB_VALUES.items()
            )
            self.observation = Observation(self.time_s(), frames, self.state(), self.feedback)
        return self.observation

    def execute(self, action):
        self.actions.append(action)
        self.decisions += 1
        self.observation = None
        self.ticks += 1
        (command,) = action.commands
        current = self.states[command.arm]
        if command.kind == 'cartesian_pose':
            if command.values[0] < 0:
                self.feedback = Feedback('rejected', 'Test planner rejects negative x')
                return self.feedback
            self.states[command.arm] = replace(current, tcp_pose_world_wxyz=command.values)
            self.feedback = Feedback('completed')
        elif command.kind == 'gripper':
            if self.gripper_outcomes:
                measured_width, details = self.gripper_outcomes.pop(0)
            else:
                measured_width, details = command.values[0], {'gripper_reached': True}
            self.states[command.arm] = replace(current, gripper_width_m=measured_width)
            self.feedback = Feedback('completed', 'Test gripper feedback', {'arms': {command.arm: details}})
        else:
            self.states[command.arm] = replace(current, joint_positions_rad=command.values)
            self.feedback = Feedback('completed')
        return self.feedback


class FakeSam3:
    def segment(self, rgb, height, width, text_prompt, point, min_score):
        self.request = (rgb, height, width, text_prompt, point, min_score)
        if min_score > 0.8:
            return {'found': False}
        return {'found': True, 'centroid': [0, 1], 'area_px': 2, 'score': 0.8, 'box': [0, 0, 2, 1]}


class R5ApiTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.host = FakeHost()
        self.backend = R5Backend(self.host, SyncSimulator(), self.host.config.instruction, 'L2-02', 60)
        self.robot = R5Robot(self.backend)
        self.toolkit = LoggedToolkit(self.robot, arm='cells', workspace=self.directory / 'cells',
                                     images='on-demand', feedback='rich', metrics=EpisodeMetrics(self.directory))

    def cell(self, code):
        result = self.toolkit.execute_tool('python', {'code': code})
        self.assertNotIn('exception', result.result, result.result)
        return result

    def test_official_toolkit_persists_helpers_and_retries_inside_a_cell(self):
        self.assertIsInstance(self.toolkit, ArmToolkit)
        self.assertIs(self.toolkit.robo, self.robot)
        self.assertEqual(self.toolkit.images, 'on-demand')
        self.assertEqual(self.toolkit.feedback, 'rich')
        self.cell('def approach(x):\n    return robo.move_to((x, 0, 0))')
        result = self.cell('''
for x in (-0.01, 0.025):
    attempted = approach(x)
    if attempted.reached:
        grip = robo.set_gripper('right', robo.CLOSE)
        break
(attempted.reached, grip.commanded)
''')
        self.assertEqual(result.result['value'], "(True, 'closed')")
        self.assertEqual([item['reached'] for item in result.result['primitive_calls']], [False, True, True])
        self.assertEqual([action.commands[0].kind for action in self.host.actions],
                         ['cartesian_pose', 'cartesian_pose', 'gripper'])
        self.assertFalse(result.images)
        self.assertEqual(self.cell('(attempted.start_xyz, attempted.final_xyz)').result['value'],
                         '((0.0, 0.0, 0.0), (0.025, 0.0, 0.0))')

    def test_cell_cannot_exceed_native_motion_decision_limit(self):
        self.backend.limit = 1
        result = self.cell('robo.move_to((0.01, 0, 0))\nrobo.move_to((0.02, 0, 0))')
        self.assertEqual(result.result['episode_finished'], 'truncated')
        self.assertEqual(len(self.host.actions), 1)

    def test_mcp_python_description_matches_on_demand_images(self):
        specs = {item['name']: item for item in self.toolkit.get_tools_spec()}
        self.assertEqual(set(specs), {'python', 'finish'})
        self.assertEqual(specs['python']['input_schema']['required'], ['code'])
        description = specs['python']['description']
        self.assertIn('persist between calls', description)
        self.assertIn('robo.show(camera)', description)
        self.assertIn('display(image)', description)
        self.assertNotIn('whenever the robot moved', description)

    def test_image_show_and_state_aliases_use_measured_data(self):
        image = self.robot.image()
        self.assertEqual((image.shape, image.dtype), ((2, 3, 3), np.dtype('uint8')))
        np.testing.assert_array_equal(image, self.robot.image('head'))
        np.testing.assert_array_equal(image, self.robot.image('overview'))
        self.assertEqual(int(self.robot.image('cam_left_wrist')[0, 0, 0]), RGB_VALUES['left_wrist'])
        self.assertEqual(int(self.robot.image('cam_right_wrist')[0, 0, 0]), RGB_VALUES['right_wrist'])
        result = self.cell("robo.show()\nrobo.show('overview')\nrobo.show('cam_right_wrist')")
        self.assertEqual(result.result['images'], ['overview.png', 'right_wrist.png'])
        self.assertEqual([Image.open(BytesIO(item)).getpixel((0, 0))[0] for item in result.images], [40, 100])
        state = self.robot.state()
        self.assertEqual(state.arm('right'), state.right)
        self.assertEqual(state.left.tcp_pos, state.tcp['left']['xyz'])
        self.assertEqual(state.right.tcp_quat_wxyz, IDENTITY)
        self.assertEqual(state.right.joints, (0.0,) * 6)
        self.assertEqual(state.right.gripper, 1.0)
        self.assertEqual(self.host.decisions, 0)

    def test_canonical_and_legacy_tcp_targets_preserve_role_and_quaternion(self):
        quat = (0.0, 0.0, 0.0, 1.0)
        legacy = self.robot.move_to('right', (0.01, 0, 0), quat)
        latest = self.robot.move_to((0.02, 0, 0))
        current = self.robot.move_to((0.03, 0, 0), arm='left', quat_wxyz=IDENTITY)
        self.assertTrue(all(move.reached for move in (legacy, latest, current)))
        self.assertEqual([a.commands[0].arm for a in self.host.actions], ['right', 'right', 'left'])
        self.assertEqual(self.host.actions[1].commands[0].values[3:], quat)
        self.assertEqual((latest.start_xyz, latest.target_xyz, latest.final_xyz),
                         ((0.01, 0, 0), (0.02, 0, 0), (0.02, 0, 0)))
        self.assertAlmostEqual(latest.orientation_error_deg, 0.0)

    def test_set_gripper_reports_native_target_and_unknown_grasp(self):
        self.host.config.max_steps = 200
        self.host.gripper_outcomes = [
            (0.035, {'gripper_reached': False, 'gripper_state': 'closing_obstructed_or_stalled'}),
            (0.010, {'gripper_reached': True, 'empty_grasp_suspected': True}),
            (0.045, {'gripper_reached': True}),
        ]
        obstructed = self.robot.set_gripper('right', self.robot.CLOSE)
        empty = self.robot.set_gripper('right', self.robot.CLOSE)
        partial = self.robot.set_gripper('right', self.robot.OPEN, opening=0.4)
        self.assertEqual(obstructed.status, 'completed')
        self.assertFalse(obstructed.reached)
        self.assertIsNone(obstructed.holding)
        self.assertEqual(obstructed.width_m, 0.035)
        self.assertEqual((obstructed.steps_used, obstructed.step, obstructed.step_limit), (1, 1, 200))
        self.assertTrue(empty.reached)
        self.assertIs(empty.holding, False)
        self.assertEqual(partial.commanded, 'open')
        self.assertIsNone(partial.width_m)
        self.assertAlmostEqual(partial.opening, (0.045 - 0.01) / (0.10 - 0.01))
        self.assertAlmostEqual(self.host.actions[-1].commands[0].values[0], 0.046)

    def test_invalid_gripper_commands_do_not_reach_simulator(self):
        for args in (('right', True), ('right', self.robot.KEEP), ('other', self.robot.OPEN),
                     ('right', self.robot.OPEN, 0), ('right', self.robot.OPEN, 1.01),
                     ('right', self.robot.CLOSE, 0.4)):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    self.robot.set_gripper(*args)
        self.assertEqual(self.host.actions, [])

    def test_perception_uses_current_rgbd_and_sdk_types(self):
        with self.assertRaises(ToolError):
            self.robot.segment('block')
        self.backend.sam3 = FakeSam3()
        segment = self.robot.segment('block')
        self.assertEqual(self.backend.sam3.request[1:], (2, 3, 'block', None, 0.2))
        self.assertTrue(segment.found)
        self.assertEqual(segment.centroid, (0, 1))
        point = self.robot.back_project(*segment.centroid, camera=segment.camera)
        self.assertEqual((point.pixel, point.world_xyz, point.depth_m, point.step), ((0, 1), (1, 2, 1), 2, 0))
        np.testing.assert_array_equal(self.robot.world_map('overview')[0, 1], point.world_xyz)
        self.assertTrue(np.isnan(self.robot.world_map()[1, 2]).all())
        self.assertEqual(self.robot.camera_meta()['shape'], [2, 3, 3])
        self.assertTrue(self.robot.segment(point=(0, 1)).found)
        self.assertFalse(self.robot.segment('block', min_score=0.95).found)
        with self.assertRaises(ToolError):
            self.robot.back_project(1, 2)
        with self.assertRaises(ToolError):
            self.robot.segment(point=(20, 1))
        with self.assertRaises(ValueError):
            self.robot.world_map(step=0)
        with self.assertRaises(ValueError):
            self.robot.segment('block', point=(0, 1))
        self.assertEqual(self.host.decisions, 0)

    def test_prompt_matches_limited_and_unlimited_native_budgets(self):
        args = SimpleNamespace(output=self.directory, task='L2-02', seed=0, max_decisions=60,
                               budget_s=5400, use_remaining_budget=False, skill=None, sam3_checkpoint=None)
        for max_steps in (0, 80):
            with self.subTest(max_steps=max_steps):
                self.host.config.max_steps = max_steps
                prompt, images = make_prompt(args, self.host.config, self.backend)
                self.assertEqual({Path(name).name for name in images}, {f'{camera}.png' for camera in RGB_VALUES})
                self.assertIn('Motion decision limit', prompt)
                self.assertIn('in-code checks', prompt)
                self.assertIn('result.reached', prompt)
                self.assertNotIn('segment, back_project, gripper opening, Move.reached', prompt)
                self.assertNotIn('simulator step budget: 0', prompt)
                self.assertNotIn('or 0 simulator steps', prompt)
                expected = 'unlimited' if max_steps == 0 else '80'
                self.assertIn(f'simulator step budget: {expected}', prompt)
                self.assertIn('SAM3: unavailable in this episode', prompt)
        args.sam3_checkpoint = self.directory / 'sam3.pt'
        prompt, _ = make_prompt(args, self.host.config, self.backend)
        self.assertIn('SAM3: configured for this episode', prompt)


if __name__ == '__main__':
    unittest.main()
