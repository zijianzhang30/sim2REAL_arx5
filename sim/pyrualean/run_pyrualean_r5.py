"""Run PyRUA-Lean Cells on the native LLM4Robot-Bench R5 host (API v0)."""

from __future__ import annotations

import argparse
from concurrent.futures import Future
from dataclasses import asdict, dataclass, replace
import hashlib
import io
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import signal
import subprocess
from threading import Event, Thread
import time
import traceback
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from PIL import Image

from harness_v1.pyrua_lean.episode_metrics import EpisodeMetrics, summarize_codex
from pyrualean import __file__ as upstream_module_file
from pyrualean._backend import EpisodeFinished, Ledger, ToolError
from pyrualean._robot import RobotBase
from pyrualean.arms import ArmToolkit, arm_contract, robot_words
from pyrualean.prompt import TaskCard, api_reference
from pyrualean.robocasa import BackProjection, Point
from pyrualean.robodojo import Segment, WorldPoint as RoboDojoWorldPoint
from sim.pyrualean.r5_geometry import back_project, back_project_batch, camera_meta, world_map
from harness_v1.aspire.r5_host import R5Host, TERMINAL
from sim.pyrualean.r5_motion_result import assess_motion_arrival
from sim.pyrualean.r5_sam3 import Sam3Worker
from robot_tasks.backends.settings import SimulationSettings
from robot_tasks.cameras.depth import depth_array, resolve_depth_queries
from robot_tasks.registry import resolve_task
from robot_tasks.robot_roles import arm_identities
from robot_tasks.robots.control import normalized_to_width, width_to_normalized
from robot_tasks.runner import EpisodeLimit
from robot_tasks.types import Action, ArmCommand, DepthQuery

CAMERAS = ('overview', 'left_wrist', 'right_wrist')
CAMERA_ALIASES = {'cam_head': 'overview', 'head': 'overview', 'agentview': 'overview',
                  'cam_left_wrist': 'left_wrist', 'cam_right_wrist': 'right_wrist'}
API_PROFILE = 'pyrualean-r5-api-v0'
MOTION_TOOLS = ('move_to', 'move_joints', 'gripper', 'set_gripper', 'move_synchronized')
SKILL_MAX_BYTES = 64 * 1024


class TimedHost(R5Host):
    def __init__(self, config, spec, output, metrics, deadline):
        super().__init__(config, spec, output)
        self.metrics = metrics
        self.deadline = deadline
        self.limit = None

    def _check_budget(self):
        try:
            super()._check_budget()
            if time.perf_counter() >= self.deadline:
                raise EpisodeLimit('process_wall_time_limit')
        except EpisodeLimit as exc:
            self.limit = str(exc)
            raise

    def observe(self):
        observation = super().observe()
        self.metrics.frame(observation.time_s)
        if self.metrics.last_assessment is None:
            self.record_assessment()
        return observation

    def _evaluate(self):
        super()._evaluate()
        if self.assessment.status in TERMINAL and self.metrics.first_frame is not None:
            self.record_assessment()

    def record_assessment(self):
        self.metrics.assessment(asdict(self.assessment), self.backend.time_s(), self.ticks)


class SimDispatcher:
    """Run simulator primitives on the owning thread; model and cell loops can wait elsewhere."""

    def __init__(self):
        self.queue = Queue()
        self.stopped = Event()

    def call(self, fn, *args):
        if self.stopped.is_set():
            raise EpisodeFinished('cancelled')
        result = Future()
        self.queue.put((result, fn, args))
        return result.result()

    def poll(self):
        try:
            result, fn, args = self.queue.get(timeout=0.05)
        except Empty:
            return
        try:
            result.set_result(fn(*args))
        except BaseException as exc:
            result.set_exception(exc)


@dataclass(frozen=True)
class ArmState:
    """Measured TCP in R5 world metres, WXYZ orientation, joints in rad and opening in [0, 1]."""

    tcp_pos: tuple[float, float, float]
    tcp_quat_wxyz: tuple[float, float, float, float]
    joints: tuple[float, ...]
    gripper: float


@dataclass(frozen=True)
class State:
    """Measured per-arm state. `step` is a native control tick. Use `arm(name)` to select a side."""

    task: str
    tcp: dict
    joints_rad: dict
    opening: dict
    time_s: float
    step: int
    decisions: int
    terminated: bool
    truncated: bool

    def arm(self, name: str) -> ArmState:
        """Select the measured state for `left` or `right` in task-role naming."""
        if name not in self.tcp:
            raise ValueError(f'Arm must be one of {tuple(self.tcp)}')
        pose = self.tcp[name]
        return ArmState(pose['xyz'], pose['quat_wxyz'], self.joints_rad[name], self.opening[name])

    @property
    def left(self) -> ArmState:
        """Measured state of the task's left arm."""
        return self.arm('left')

    @property
    def right(self) -> ArmState:
        """Measured state of the task's right arm."""
        return self.arm('right')


@dataclass(frozen=True)
class Move:
    """Native result. `reached` checks an accepted command against measured arrival.

    `ok` is legacy completion/task-success status. `terminated` is task success.
    Cartesian errors use metres and degrees. Unavailable measurements are None.
    `arrival_by_arm` reports separate errors for synchronized actions.
    """

    ok: bool
    status: str
    message: str
    steps_used: int
    terminated: bool
    reached: bool
    truncated: bool
    blocked: bool
    arrival_by_arm: dict
    arm: str | None = None
    target_xyz: tuple[float, float, float] | None = None
    start_xyz: tuple[float, float, float] | None = None
    final_xyz: tuple[float, float, float] | None = None
    dist_to_target_m: float | None = None
    orientation_error_deg: float | None = None
    joint_error_rad: float | None = None


@dataclass(frozen=True)
class Gripper:
    """Measured opening after a native command. `holding` is None when unconfirmed.

    `width_m` is the measured gap after a close when available. `reached` is
    target-width arrival. Fingers can stop on an obstruction without reaching it.
    """

    arm: str
    commanded: str
    opening: float
    holding: bool | None
    width_m: float | None
    steps_used: int
    step: int
    step_limit: int | None
    truncated: bool
    reached: bool
    status: str
    message: str


@dataclass(frozen=True)
class WorldPoint(RoboDojoWorldPoint):
    """Visible surface in world metres. `depth_m` is optical-axis depth.

    `pixel` is (row, col), `image_size` is (height, width), and `step` is
    the native control tick for this current capture.
    """

    resolution: str
    step: int
    image_size: tuple[int, int]

    @property
    def world_xyz(self) -> tuple[float, float, float]:
        """The same world coordinate as `xyz`."""
        return self.xyz


class R5Backend:
    def __init__(self, host, sim, instruction, task, limit, sam3=None):
        self.host = host
        self.sim = sim
        self.instruction = instruction
        self.task = task
        self.limit = limit
        self.sam3 = sam3
        self.cancelled = Event()
        identities = arm_identities(host.config)
        self.arms = {role['prompt_arm']: arm for arm, role in identities.items()}
        self.cameras = {'overview': 'overview', **{
            f'{side}_wrist': identities[arm]['wrist_camera'] for side, arm in self.arms.items()
        }}
        self.png = {}
        self.png_observation = None

    def solved(self):
        return self.host.check_success()

    def env_steps(self):
        return self.host.ticks

    def cancel(self):
        self.cancelled.set()

    def episode_over(self):
        return (self.cancelled.is_set() or self.host.limit is not None
                or self.host.assessment.status in TERMINAL or self.host.decisions >= self.limit)

    def _state(self, samples=None):
        if samples is None:
            samples = self.host.robot.state()
        state = {side: samples[arm] for side, arm in self.arms.items()}
        return dict(
            task=self.instruction,
            tcp={side: dict(xyz=tuple(map(float, s.tcp_pose_world_wxyz[:3])),
                            quat_wxyz=tuple(map(float, s.tcp_pose_world_wxyz[3:])))
                 for side, s in state.items()},
            joints_rad={side: tuple(map(float, s.joint_positions_rad)) for side, s in state.items()},
            opening={side: float(np.clip(width_to_normalized(self.host.config.robot, s.gripper_width_m), 0, 1))
                     for side, s in state.items()},
            time_s=self.host.backend.time_s(), step=self.host.ticks, decisions=self.host.decisions,
            terminated=self.solved(), truncated=(self.episode_over() and not self.solved()),
        )

    def _image_frame(self, camera):
        canonical = CAMERA_ALIASES.get(camera, camera)
        if canonical not in self.cameras:
            raise ValueError(f'Unknown R5 camera {camera!r}')
        native_name = self.cameras[canonical]
        observation = self.host.observe()
        return next(frame for frame in observation.rgb if frame.camera == native_name)

    def artifact(self, name, step=-1):
        if step != -1 or name not in {f'{camera}.png' for camera in self.cameras}:
            raise ValueError('Use a named camera and the latest observation (step=-1).')
        return self.sim.call(self.initial_png, name.removesuffix('.png'))

    def initial_png(self, camera):
        observation = self.host.observe()
        if observation is not self.png_observation:
            self.png.clear()
            self.png_observation = observation
        if camera not in self.png:
            frame = self._image_frame(camera)
            array = np.frombuffer(frame.data, dtype=np.uint8).reshape(frame.height, frame.width, 3)
            file = io.BytesIO()
            Image.fromarray(array).save(file, format='PNG')
            self.png[camera] = file.getvalue()
        return self.png[camera]

    def execute_tool(self, name, args):
        if name == 'segment':
            # Capture on Isaac's thread and run SAM3 outside it.
            if self.sam3 is None:
                raise ToolError(name, 'SAM3 requires a configured policy interpreter and local checkpoint')
            frame = self.sim.call(self._image_frame, args['camera'])
            point = args['point']
            if point is not None and (not 0 <= point[0] < frame.height or not 0 <= point[1] < frame.width):
                raise ToolError(name, f'Pixel {point} is outside the image shape {(frame.height, frame.width)}')
            try:
                return self.sam3.segment(frame.data, frame.height, frame.width, args['text_prompt'],
                                         point, args['min_score'])
            except RuntimeError as exc:
                raise ToolError(name, str(exc)) from exc
        return self.sim.call(self._execute_tool, name, args)

    def _execute_tool(self, name, args):
        if name == 'view_env_state':
            if args['step'] != -1:
                raise ValueError('Only the latest measured state is available (step=-1).')
            return {'state': self._state()}
        if name == 'pixel_to_world':
            frame = self._image_frame(args['camera'])
            query = DepthQuery(frame.camera, args['u'], args['v'], frame.width, frame.height)
            return {'point': resolve_depth_queries((frame,), (query,))[0].get('point_world_m')}
        if name == 'depth':
            return {'depth': np.nan_to_num(depth_array(self._image_frame(args['camera'])).copy(), nan=0.0)}
        if name in ('back_project', 'back_project_batch', 'world_map', 'camera_meta'):
            try:
                frame = self._image_frame(args['camera'])
                if name == 'back_project':
                    result = back_project(frame, args['row'], args['col'], camera=args['camera'])
                    return {**result, 'step': self.host.ticks}
                if name == 'back_project_batch':
                    result = back_project_batch(frame, args['pixels'], camera=args['camera'])
                    return {**result, 'step': self.host.ticks}
                if name == 'world_map':
                    return {'array': world_map(frame)}
                return {'calibration': camera_meta(frame)}
            except (KeyError, ValueError) as exc:
                raise ToolError(name, str(exc)) from exc
        if name not in MOTION_TOOLS:
            raise ValueError(f'Unknown primitive: {name}')
        if self.episode_over():
            raise EpisodeFinished('terminated' if self.solved() else 'truncated')
        before = self.host.ticks
        start = self.host.robot.state() if name == 'move_to' else None
        if name == 'move_synchronized':
            if self.task != 'L3-03':
                raise ValueError('Synchronized two-arm goals are available for L3-03 only.')
            commands = tuple(self._pose(side, *args[side]) for side in ('left', 'right'))
        elif name == 'move_to':
            arm = args['arm']
            quat = args['quat_wxyz']
            if quat is None:
                quat = start[self.arms[arm]].tcp_pose_world_wxyz[3:]
            commands = (self._pose(arm, args['xyz'], quat),)
        elif name == 'move_joints':
            commands = (ArmCommand(self.arms[args['arm']], 'joint_position', self._values(args['joints_rad'], 6)),)
        else:
            opening = float(args['opening'])
            if not 0 <= opening <= 1:
                raise ValueError('Gripper opening is normalized to [0, 1].')
            width = normalized_to_width(self.host.config.robot, opening)
            commands = (ArmCommand(self.arms[args['arm']], 'gripper', (width,)),)
        try:
            feedback = self.host.execute(Action(commands, self.host.config.control_dt_s))
        except EpisodeLimit as exc:
            raise EpisodeFinished('truncated') from exc
        finally:
            self.host.record_assessment()
        measured = self.host.robot.state()
        state = self._state(measured)
        result = dict(ok=feedback.status == 'completed' or state['terminated'], status=feedback.status,
                      message=feedback.message or '', steps_used=self.host.ticks - before,
                      terminated=state['terminated'], truncated=state['truncated'],
                      blocked=feedback.status == 'collision_blocked', arm=args.get('arm'))
        if name in ('gripper', 'set_gripper'):
            native = commands[0].arm
            details = feedback.metrics.get('arms', {}).get(native, {})
            result.update(reached=(feedback.status in ('executing', 'completed')
                                   and details.get('gripper_reached') is True), arrival_by_arm={})
            if name == 'set_gripper':
                closed = args['opening'] == 0
                empty = details.get('empty_grasp_suspected') is True
                return dict(state=state, log={'result': dict(
                    arm=result['arm'], commanded='closed' if closed else 'open',
                    opening=state['opening'][result['arm']], holding=False if closed and empty else None,
                    width_m=measured[native].gripper_width_m if closed else None,
                    steps_used=result['steps_used'], step=state['step'],
                    step_limit=self.host.config.max_steps or None, truncated=result['truncated'],
                    reached=result['reached'], status=result['status'], message=result['message'],
                )})
        else:
            arrival = assess_motion_arrival(commands, measured, feedback,
                                            cartesian_tolerance_m=self.host.robot.cartesian_completion_tolerance_m)
            result.update(reached=arrival['reached'], dist_to_target_m=arrival['position_error_m'],
                          orientation_error_deg=(math.degrees(arrival['orientation_error_rad'])
                                                 if arrival['orientation_error_rad'] is not None else None),
                          joint_error_rad=arrival['joint_error_rad'],
                          arrival_by_arm={side: arrival['arrival_by_arm'][native]
                                          for side, native in self.arms.items() if native in arrival['arrival_by_arm']})
            if name == 'move_to':
                command = commands[0]
                result.update(target_xyz=command.values[:3], start_xyz=start[command.arm].tcp_pose_world_wxyz[:3],
                              final_xyz=measured[command.arm].tcp_pose_world_wxyz[:3])
        return dict(state=state, log={'result': result})

    @staticmethod
    def _values(value, length):
        items = tuple(float(x) for x in value)
        if len(items) != length or not np.isfinite(items).all():
            raise ValueError(f'Expected {length} finite numbers.')
        return items

    def _pose(self, arm, xyz, quat_wxyz):
        return ArmCommand(self.arms[arm], 'cartesian_pose',
                          self._values(xyz, 3) + self._values(quat_wxyz, 4))


class R5Robot(RobotBase):
    """R5 dual-arm simulator with public RGB-D cameras and world-frame TCP goals."""

    CAMERAS = CAMERAS
    IMAGE_ARTIFACTS = {(camera, 'high'): f'{camera}.png' for camera in CAMERAS}
    ON_MOTION_IMAGES = ()
    CLOSE = 1
    OPEN = -1
    KEEP = 0
    RESULT_TYPES = (State, ArmState, Move, Gripper, Segment, WorldPoint, BackProjection, Point)
    SUMMARY_KEYS = ('ok', 'status', 'message', 'steps_used', 'terminated', 'reached', 'blocked', 'truncated',
                    'dist_to_target_m', 'orientation_error_deg', 'joint_error_rad', 'arrival_by_arm',
                    'found', 'camera', 'centroid', 'score', 'area_px', 'pixel', 'world_xyz', 'depth_m', 'summary')

    def _state_from_envelope(self, envelope):
        return State(**envelope['state'])

    def _summary_dict(self):
        return asdict(self._current_state())

    def state(self, step: int = -1) -> State:
        """Read the latest measured state. R5 supports `step=-1` only."""
        return super().state(step)

    def image(self, camera: str = 'cam_head', *, resolution: str = 'high', step: int = -1) -> np.ndarray:
        """Latest native RGB8 image as (height, width, 3). Use `high` and `step=-1`.

        Use `(row, col)` pixel indices. `cam_head` is the `overview` camera.
        `cam_left_wrist` and `cam_right_wrist` alias the corresponding R5 wrist cameras.
        """
        return super().image(CAMERA_ALIASES.get(camera, camera), resolution=resolution, step=step)

    def show(self, camera: str = 'cam_head') -> None:
        """Request one RGB image of this camera at Cell end, deduplicated by camera."""
        super().show(CAMERA_ALIASES.get(camera, camera))

    def artifact(self, name: str, *, step: int = -1) -> bytes:
        """Raw latest RGB PNG bytes. Names are the R5 camera names plus `.png`.

        RoboDojo camera aliases are also accepted. Only `step=-1` is supported.
        """
        stem, extension = os.path.splitext(name)
        return super().artifact(CAMERA_ALIASES.get(stem, stem) + extension, step=step)

    def depth(self, camera: str):
        """Return current public camera depth in metres as a 2-D numpy array; zero is missing."""
        return self._readonly('depth', {'camera': camera})['depth']

    def pixel_to_world(self, camera: str, u: int, v: int):
        """Legacy R5 API. Project (column u, row v) to world XYZ in metres, or return None for no depth."""
        return self._readonly('pixel_to_world', dict(camera=camera, u=int(u), v=int(v)))['point']

    @staticmethod
    def _latest_view(step: int, resolution: str = 'high') -> None:
        if step != -1 or resolution != 'high':
            raise ValueError('R5 camera APIs require step=-1 (latest) and resolution="high" (native)')

    def back_project(self, row: int, col: int, camera: str = 'cam_head', *,
                     resolution: str = 'high', step: int = -1) -> WorldPoint:
        """Project a current RGB pixel to the first visible surface in R5 world metres.

        `row` increases down, `col` increases right. Invalid depth or pixels raise `ToolError`.
        `depth_m` is depth along the optical axis. Use native `high` and `step=-1`.
        """
        self._latest_view(step, resolution)
        p = self._readonly('back_project', dict(camera=camera, row=row, col=col))
        return WorldPoint(pixel=p['pixel'], xyz=p['world_xyz'], depth_m=p['depth_m'], camera=p['camera'],
                          resolution=p['resolution'], step=p['step'], image_size=p['image_size'])

    def back_project_batch(self, pixels, *, camera: str = 'cam_head', resolution: str = 'high',
                           step: int = -1) -> BackProjection:
        """Project 1 to 50 `(row, col)` pairs, in order, from a single current capture.

        Individual invalid pixels have no coordinate and carry an error. The median uses valid points only.
        The current frame must be rectified.
        """
        self._latest_view(step, resolution)
        p = self._readonly('back_project_batch', dict(camera=camera, pixels=pixels))
        return BackProjection(
            points=tuple(Point(r['pixel'], r['world_xyz'], r['error']) for r in p['results']),
            median_xyz=p['summary']['median_xyz'], valid_count=p['summary']['valid_count'],
            total_count=p['summary']['total_count'], camera=p['camera'], resolution=p['resolution'], step=p['step'],
        )

    def world_map(self, camera: str = 'cam_head', *, resolution: str = 'high', step: int = -1) -> np.ndarray:
        """Per-pixel visible surface XYZ in R5 world metres as (height, width, 3).

        Invalid depth is NaN. Use rectified native `high` and `step=-1`.
        """
        self._latest_view(step, resolution)
        return self._readonly('world_map', {'camera': camera})['array']

    def camera_meta(self, camera: str = 'cam_head', *, step: int = -1) -> dict:
        """Latest camera shape, 3x3 RGB intrinsics and 4x4 camera-to-world transform.

        The extrinsic uses camera -Z forward and +Y up. Wrist calibration follows the arm.
        """
        self._latest_view(step)
        return self._readonly('camera_meta', {'camera': camera})['calibration']

    def segment(self, text_prompt: str | None = None, camera: str = 'cam_head', min_score: float = 0.2, *,
                point: tuple[int, int] | None = None) -> Segment:
        """Run official SAM3 on the current public RGB. Pass a text prompt or one positive `(row, col)` pixel.

        Check `found` and use its `centroid` with `back_project` on the same camera. No accepted mask
        returns `found=False`. Unavailable SAM3 or an out-of-bounds point raises `ToolError`.
        """
        if text_prompt is not None and (not isinstance(text_prompt, str) or not text_prompt.strip()):
            raise ValueError('text_prompt must be nonempty text')
        if (text_prompt is None) == (point is None):
            raise ValueError('Provide exactly one of text_prompt or point')
        if point is not None:
            if (not isinstance(point, (tuple, list, np.ndarray)) or np.shape(point) != (2,)
                    or any(isinstance(i, bool) or not isinstance(i, (int, np.integer)) for i in point)):
                raise ValueError('point must contain integer (row, col) coordinates')
            point = tuple(map(int, point))
        try:
            score = float(min_score)
        except (TypeError, ValueError) as exc:
            raise ValueError('min_score must be in [0, 1]') from exc
        if not 0 <= score <= 1:
            raise ValueError('min_score must be in [0, 1]')
        p = self._readonly('segment', dict(camera=camera, text_prompt=text_prompt, point=point, min_score=score))
        if not p['found']:
            return Segment(False, None, 0, None, None, camera)
        return Segment(True, tuple(p['centroid']), p['area_px'], p['score'], p['box'], camera)

    def _check_arm(self, arm: str) -> None:
        if arm not in ('left', 'right'):
            raise ValueError('arm must be "left" or "right" in task-role naming')

    def move_to(self, xyz, arm: str = 'right', quat_wxyz=None) -> Move:
        """Plan an absolute world-frame TCP target in metres. Omit WXYZ to keep the current orientation.

        R5 accepts the legacy positional order `(arm, xyz, quat_wxyz)` too. Use a separate
        `set_gripper` if needed. `reached` checks the measured pose against native tolerances.
        """
        if isinstance(xyz, str):
            xyz, arm = arm, xyz
        self._check_arm(arm)
        return self._stateful('move_to', dict(arm=arm, xyz=xyz, quat_wxyz=quat_wxyz), lambda d: Move(**d))

    def move_joints(self, arm: str, joints_rad) -> Move:
        """Move to six absolute joint angles in radians through the native motion planner."""
        self._check_arm(arm)
        return self._stateful('move_joints', dict(arm=arm, joints_rad=joints_rad), lambda d: Move(**d))

    def gripper(self, arm: str, opening: float) -> Move:
        """Set normalized gripper opening. 0 is closed and 1 is open; check the resulting grasp separately."""
        self._check_arm(arm)
        return self._stateful('gripper', dict(arm=arm, opening=opening), lambda d: Move(**d))

    def set_gripper(self, arm: str, gripper: int, opening: float | None = None) -> Gripper:
        """Use `robo.CLOSE` (1) or `robo.OPEN` (-1) for a native R5 gripper command.

        Optional `opening` in (0, 1] is for `OPEN` only. `holding=None` means the
        native controller has no grasp confirmation. Inspect images and object motion.
        """
        self._check_arm(arm)
        if isinstance(gripper, bool) or gripper not in (self.CLOSE, self.OPEN):
            raise ValueError('gripper must be robo.CLOSE (1) or robo.OPEN (-1)')
        if opening is not None:
            try:
                opening = float(opening)
            except (TypeError, ValueError) as exc:
                raise ValueError('opening must be a number in (0, 1]') from exc
            if gripper != self.OPEN or not 0 < opening <= 1:
                raise ValueError('opening requires robo.OPEN and must be in (0, 1]')
        target = (0.0 if gripper == self.CLOSE else 1.0) if opening is None else opening
        return self._stateful('set_gripper', dict(arm=arm, opening=target), lambda d: Gripper(**d))

    def move_synchronized(self, left, right) -> Move:
        """For L3-03 only, send left and right (xyz, quat_wxyz) pairs as one native bimanual action."""
        return self._stateful('move_synchronized', dict(left=left, right=right), lambda d: Move(**d))


class LoggedToolkit(ArmToolkit):
    def __init__(self, *args, metrics, **kwargs):
        super().__init__(*args, **kwargs)
        self.metrics = metrics
        self.active = Event()

    def get_tools_spec(self):
        specs = super().get_tools_spec()
        if self.arm == 'cells' and self.images == 'on-demand':
            specs[0]['description'] = specs[0]['description'].replace(
                'and the current camera images whenever the robot moved.',
                'and images explicitly requested with robo.show(camera) or display(image).',
            )
        return specs

    def execute_tool(self, name, input_dict):
        self.active.set()
        try:
            with self.metrics.tool(name, input_dict) as measurement:
                output = super().execute_tool(name, input_dict)
                measurement['tool_ok'] = not ('error' in output.result or 'exception' in output.result)
                return output
        finally:
            self.active.clear()


def configure(args):
    benchmark_task = f'{args.task}_v3' if args.layout == 'l2_p01' else args.task
    spec, config = resolve_task(benchmark_task, getattr(args, 'config', None), depth=True)
    instruction = config.raw['task']['instruction']
    config = spec.factory.prepare_config(config)
    runtime = {**config.raw['runtime'], 'seed': args.seed}
    raw = {**config.raw, 'runtime': runtime}
    overrides = {}
    if args.task in ('L3-01', 'L3-04'):
        raw['simulation'] = {**raw['simulation'], 'robot_gravity_compensation': True}
    if args.native_wall_s is not None:
        runtime['max_wall_time_s'] = args.native_wall_s
        overrides['max_wall_time_s'] = args.native_wall_s
    return spec, replace(config, instruction=instruction, seed=args.seed, raw=raw, **overrides)


@dataclass(frozen=True)
class PriorSkill:
    task: str
    provenance: str
    development_seeds: tuple[int, ...]
    guidance: str
    source_bytes: bytes
    source_name: str

    def save_snapshot(self, output):
        snapshot = 'skill_input.md'
        (output / snapshot).write_bytes(self.source_bytes)
        metadata = {
            'task': self.task,
            'provenance': self.provenance,
            'development_seeds': list(self.development_seeds),
            'sha256': hashlib.sha256(self.source_bytes).hexdigest(),
            'snapshot': snapshot,
            'source_name': self.source_name,
        }
        (output / 'skill_input.json').write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        return metadata


def load_skill(path, task, seed):
    """Load task guidance from a UTF-8 Markdown file with JSON front matter."""
    if not path.is_file():
        raise ValueError(f'Expected a regular file: {path}')
    with path.open('rb') as stream:
        data = stream.read(SKILL_MAX_BYTES + 1)
    if len(data) > SKILL_MAX_BYTES:
        raise ValueError(f'Skill file must be at most {SKILL_MAX_BYTES} bytes.')
    lines = data.decode('utf-8').splitlines()
    if not lines or lines[0] != '---' or '---' not in lines[1:]:
        raise ValueError('Expected JSON front matter between opening and closing --- lines.')
    end = lines.index('---', 1)

    def unique_keys(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError('Skill metadata must not contain duplicate keys.')
        return result

    metadata = json.loads('\n'.join(lines[1:end]), object_pairs_hook=unique_keys)
    if not isinstance(metadata, dict) or metadata.keys() != {'task', 'provenance', 'development_seeds'}:
        raise ValueError('Skill metadata must contain exactly task, provenance, and development_seeds.')
    if metadata['task'] != task:
        raise ValueError(f'Skill task {metadata["task"]!r} does not match episode task {task!r}.')
    provenance = metadata['provenance']
    if not isinstance(provenance, str) or not provenance.strip():
        raise ValueError('Skill provenance must be a nonempty string.')
    provenance.encode('utf-8')
    development = metadata['development_seeds']
    if (not isinstance(development, list) or not development
            or any(type(item) is not int for item in development) or len(set(development)) != len(development)):
        raise ValueError('Skill development_seeds must be a nonempty list of unique integers.')
    if seed in development:
        raise ValueError(f'Episode seed {seed} occurs in the skill development_seeds.')
    guidance = '\n'.join(lines[end + 1:]).strip()
    if not guidance:
        raise ValueError('Skill guidance must not be empty.')
    return PriorSkill(task, provenance, tuple(development), guidance, data, path.name)


def make_prompt(args, config, backend):
    images = {}
    for camera in backend.cameras:
        path = args.output / 'initial' / f'{camera}.png'
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(backend.initial_png(camera))
        images[camera] = str(path)
    facts = {
        'Initial measured state': backend._state(),
        'Motion decision limit': args.max_decisions,
        'Manipulation arms': ', '.join(side for side, arm in backend.arms.items() if arm in config.arms),
        'SAM3': 'configured for this episode' if getattr(args, 'sam3_checkpoint', None) else 'unavailable in this episode',
    }
    if getattr(config, 'max_wall_time_s', 0) > 0:
        facts['Native wall-clock limit in seconds'] = config.max_wall_time_s
    card = TaskCard('LLM4Robot-Bench', args.task, args.seed, config.instruction, [], robot='r5', images=images,
                    max_env_steps=config.max_steps, facts=facts)
    (args.output / 'task_card.json').write_text(card.to_json())
    reference = api_reference(R5Robot).replace(' (e.g. a planar move over 0.30 m)', '')
    contract = arm_contract('cells', budget_s=int(args.budget_s), max_env_steps=config.max_steps,
                            max_programs=None, images='on-demand', feedback='rich', robot=robot_words(SimpleNamespace(
                                robot_cls=R5Robot, blurb='the LLM4Robot-Bench R5 simulation robot',
                                show_examples="`robo.show('overview')` or `robo.show('right_wrist')`")))
    contract = contract.replace(
        'in-code checks (segment, back_project, gripper opening, Move.reached)',
        'in-code checks (for example, inspect `result.reached` on a returned `Move` '
        'and read gripper openings from `robo.state().opening`)',
    )
    task_card = card.render().replace('They are step 0 of your run,', 'They show the prepared initial scene,')
    if config.max_steps == 0:
        contract = contract.replace(
            '  included) or 0 simulator steps; that counts as a failure.',
            '  included). The motion decision limit also applies. There is no simulator-step limit.',
        )
        task_card = task_card.replace('- simulator step budget: 0\n', '- simulator step budget: unlimited\n')
    prompt = '\n\n'.join((contract, reference, task_card,
        'The three images are native-size RGB. For a visible surface, use `robo.back_project(row, col, camera).xyz`. '
        'Read `robo.state().arm(side).tcp_quat_wxyz` for the measured TCP orientation. '
        'The native planner may decline or time out a move. Inspect `Move.status` and `Move.reached` before continuing. '
        'For contact-rich actions work in small increments and inspect the object response. '
        'Issue independent motions within a single cell when checks permit. Always use the provided Python tool.'))
    if getattr(args, 'sam3_checkpoint', None):
        prompt += (
            '\n\nSAM3 can suggest visible pixels. For example, `hit = robo.segment("the blue block")` '
            'returns a candidate mask summary. When `hit.found`, use '
            '`robo.back_project(*hit.centroid, camera=hit.camera)` on the same frame if the centroid lies on the object.'
        )
    if args.use_remaining_budget:
        prompt += (
            '\n\nIf the benchmark has not reported success, keep using the remaining motion budget '
            'while a feasible recovery or a different approach exists. After a failed action, use '
            'fresh observations and change the approach instead of repeating the same motion. '
            'Finish when native success is reported, the budget is exhausted, or no feasible '
            'recovery remains.'
        )
    if args.skill is not None:
        prompt += (
            '\n\n# Task skill guidance from prior development episodes\n\n'
            'Use the following guidance to inform your initial plan. Adapt it to the current observations, '
            'measured robot state, and native action feedback. Check contact and task progress during execution. '
            'The task instruction and native success checks still apply.\n\n'
            + args.skill.guidance
        )
    (args.output / 'prompt.txt').write_text(prompt)
    return prompt, list(images.values())


def run_codex(args, toolkit, backend, workspace, prompt, images, deadline):
    from harness_v1.pyrua_lean.codex_telemetry import collect, summarize
    from pyrualean.mcp_server import ArmMcpServer
    from pyrualean.play import _agent_environment, _audit_events, _codex_argv, _usage_from_rollouts

    server = ArmMcpServer(toolkit, annotations={'readOnlyHint': False, 'destructiveHint': False, 'openWorldHint': False})
    try:
        url = server.start()
        codex_home = (os.environ.get('PYRUALEAN_CODEX_HOME') or os.environ.get('CODEX_HOME')
                      or str(Path.home() / '.codex'))
        env = _agent_environment(codex_home=codex_home, api_key_env=args.api_key_env)
        argv = _codex_argv(codex_bin=args.codex_bin, model=args.model, reasoning_effort=args.reasoning,
                          mcp_url=url, workspace=workspace, last_message=workspace / 'last_message.md',
                          images=images, base_url=args.base_url, api_key_env=args.api_key_env)
        argv[2:2] = ['-c', 'mcp_servers.pyrualean.required=true']
        if os.environ.get('PYRUALEAN_ROBOT_TOOL_ONLY', '1') == '1':
            argv[2:2] = [
                '--disable', 'shell_tool', '--disable', 'plugins', '--disable', 'apps',
                '--disable', 'skill_search', '-c', 'web_search="disabled"',
            ]
        events = args.output / 'codex_events.jsonl'
        with collect(args.output) as telemetry_flags, events.open('wb') as stdout, (
                args.output / 'codex_stderr.txt').open('wb') as stderr:
            argv[2:2] = telemetry_flags
            with subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=stdout, stderr=stderr, env=env,
                                  start_new_session=True) as process:
                process.stdin.write(prompt.encode())
                process.stdin.close()
                while process.poll() is None and time.perf_counter() < deadline:
                    if not toolkit.active.is_set() and (backend.episode_over() or toolkit.finish is not None):
                        break
                    time.sleep(0.1)
                if process.poll() is None and toolkit.finish is not None:
                    try:
                        process.wait(timeout=min(10, max(0, deadline-time.perf_counter())))
                    except subprocess.TimeoutExpired:
                        pass
                reason = None
                if process.poll() is None:
                    if backend.episode_over():
                        reason = 'native_terminal_or_budget'
                    elif toolkit.finish is not None:
                        reason = 'agent_finish'
                    else:
                        reason = 'deadline'
                    backend.cancel()
                    try:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=3)
                    except ProcessLookupError:
                        pass
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
        generation = _audit_events(events)
        recovered = _usage_from_rollouts(codex_home, generation.get('thread_ids', [])) or {}
        for key, value in recovered.items():
            generation.setdefault(key, value)
        generation['model_telemetry'] = summarize(
            args.output, summarize_codex(codex_home, generation.get('thread_ids', [])))
        for key in ('input_tokens', 'output_tokens', 'cached_input_tokens', 'reasoning_output_tokens'):
            if generation['model_telemetry'].get(key) is None:
                generation['model_telemetry'][key] = generation.get(key)
        generation.update(runtime='codex', returncode=process.returncode, stop_reason=reason,
                          status='timeout' if reason == 'deadline' else 'completed' if reason or process.returncode == 0 else 'error')
        return generation
    finally:
        server.stop()


def run_fixed_program(args, toolkit):
    result = toolkit.execute_tool('run_program', {'code': args.fixed_source})
    payload = result.result
    (args.output / 'fixed_program_result.json').write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, default=str) + '\n', encoding='utf-8')
    if 'error' in payload or 'exception' in payload or payload.get('status') == 'error':
        status, reason = 'error', 'fixed_program_error'
    elif payload.get('status') == 'timeout':
        status, reason = 'timeout', 'fixed_program_timeout'
    else:
        status, reason = 'completed', 'fixed_program_completed'
    return {'status': status, 'stop_reason': reason}


def run_model(args, toolkit, backend, workspace, prompt, images, deadline):
    if args.smoke:
        arm = next(side for side, native in backend.arms.items() if native in backend.host.config.arms)
        first = toolkit.execute_tool('python', {'code': '\n'.join((
            "state = robo.state()",
            "rgb = robo.image('cam_head')",
            "depth = robo.depth('overview')",
            "assert rgb.shape[:2] == depth.shape",
            "rows = np.argwhere(depth > 0)",
            "row, col = map(int, rows[len(rows)//2])",
            "def at_pixel():",
            "    return robo.back_project(row, col)",
            "point = at_pixel()",
            "surface = robo.world_map()",
            "batch = robo.back_project_batch([(row, col), (-1, col)])",
            "meta = robo.camera_meta()",
            "assert np.allclose(surface[row, col], point.xyz, atol=1e-6)",
            "assert np.allclose(point.xyz, robo.pixel_to_world('overview', col, row), atol=1e-6)",
            "assert batch.valid_count == 1 and batch.points[1].error",
            "assert tuple(meta['shape'][:2]) == rgb.shape[:2] and meta['has_depth']",
            "print('metric projection agreement', point.pixel, point.xyz)",
        ))})
        if first.images or 'error' in first.result or 'exception' in first.result:
            raise RuntimeError(f'R5 observation and projection smoke failed: {first.result}')
        second_code = [
            "assert at_pixel().xyz == point.xyz",
            f"arm = {arm!r}",
            "target = np.asarray(state.arm(arm).tcp_pos) + [0, 0, 0.012]",
            "motion = robo.move_to(target, arm=arm)",
            "assert motion.reached, motion",
            "opening = max(0.05, state.arm(arm).gripper)",
            "grip = robo.set_gripper(arm, robo.OPEN, opening=opening)",
            "assert grip.reached, grip",
            "robo.show('cam_head')",
            "robo.show('overview')",
            "print('measured arrival', motion.dist_to_target_m, motion.orientation_error_deg, grip.status)",
        ]
        if args.sam3_checkpoint is not None:
            second_code[1:1] = [
                "mask = robo.segment(point=(row, col))",
                "assert (mask.found and mask.area_px > 0) or (not mask.found and mask.centroid is None)",
                "print('SAM3 point result', mask)",
            ]
        second = toolkit.execute_tool('python', {'code': '\n'.join(second_code)})
        (args.output / 'smoke_tool_result.json').write_text(json.dumps(
            {'cells': [first.result, second.result], 'images': [len(first.images), len(second.images)]},
            default=str, indent=2,
        ))
        if len(second.images) != 1 or 'error' in second.result or 'exception' in second.result:
            raise RuntimeError(f'R5 multi-cell, SAM3 and motion smoke failed: {second.result}')
        return {'runtime': 'none', 'status': 'engineering_check'}
    if args.runtime == 'codex':
        return run_codex(args, toolkit, backend, workspace, prompt, images, deadline)
    from pyrualean.openai_runtime import httpx_transport, run_openai_agent

    api_key = os.environ.get(args.api_key_env or 'OPENAI_API_KEY')
    return run_openai_agent(prompt, images, toolkit, model=args.model, base_url=args.base_url, api_key=api_key,
                           max_turns=None, budget_s=max(0, deadline - time.perf_counter()), out_dir=args.output,
                           max_tokens=None, extra_body={'reasoning_effort': args.reasoning} if args.reasoning else {},
                           transport=backend.host.metrics.model_transport(httpx_transport(api_key)),
                           on_timeout=lambda: toolkit.robo._stop_episode('timeout'), should_stop=backend.episode_over)


def arguments(*, hexa=False):
    parser = argparse.ArgumentParser(description=("Run a HexaShell R5 simulation episode." if hexa else __doc__))
    if hexa:
        parser.add_argument("--hexashell-source", type=Path, required=True, help="Upstream HexaShell checkout")
    parser.add_argument('--task', required=True)
    parser.add_argument('--config', type=Path, help='Override the benchmark task TOML for the selected task.')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model', help='Required for online and smoke runs.')
    parser.add_argument('--reasoning', default=os.environ.get('PYRUALEAN_REASONING', 'high'))
    if hexa:
        parser.add_argument('--base-url', default=os.environ.get('OPENAI_BASE_URL'))
        parser.set_defaults(runtime='openai', skill_file=None, fixed_program=None, use_remaining_budget=False)
    else:
        parser.add_argument('--runtime', choices=('codex', 'openai'), default=os.environ.get('PYRUALEAN_RUNTIME', 'codex'))
        parser.add_argument('--base-url', default=os.environ.get('PYRUALEAN_BASE_URL') or os.environ.get('OPENAI_BASE_URL'))
        parser.add_argument('--api-key-env', default=os.environ.get('PYRUALEAN_API_KEY_ENV'))
        parser.add_argument('--codex-bin', default=os.environ.get('PYRUALEAN_CODEX_BIN', 'codex'))
        parser.add_argument('--use-remaining-budget', action='store_true')
        parser.add_argument('--skill-file', type=Path, help='Optional task guidance with JSON front matter.')
        parser.add_argument('--fixed-program', type=Path,
                            help='Replay one Python program with run(robo) without a model session.')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--layout', choices=('baseline', 'l2_p01'), default='baseline',
                        help='Use the benchmark-reviewed L2-02 placement variant.')
    parser.add_argument('--max-decisions', type=int, default=60)
    parser.add_argument('--budget-s', type=float, default=5400)
    parser.add_argument('--native-wall-s', type=int)
    parser.add_argument('--sam3-python', type=Path, default=os.environ.get('PYRUALEAN_SAM3_PYTHON'))
    parser.add_argument('--sam3-checkpoint', type=Path, default=os.environ.get('PYRUALEAN_SAM3_CHECKPOINT'))
    parser.add_argument('--smoke', action='store_true')
    args = parser.parse_args()
    if args.layout != 'baseline' and args.task != 'L2-02':
        parser.error('The l2_p01 variant in this launcher is available for L2-02.')
    if hexa and not args.smoke and not os.environ.get("OPENAI_API_KEY", "").strip():
        parser.error("HexaShell online evaluation needs OPENAI_API_KEY.")
    args.fixed_source = None
    if args.fixed_program is not None:
        if args.skill_file is not None or args.smoke:
            parser.error('--fixed-program cannot be combined with --skill-file or --smoke.')
        try:
            if not args.fixed_program.is_file():
                raise ValueError('Expected a regular file.')
            args.fixed_source = args.fixed_program.read_bytes().decode('utf-8')
            if not args.fixed_source.strip():
                raise ValueError('Expected a nonempty program.')
        except (OSError, ValueError) as exc:
            parser.error(f'--fixed-program: {exc}')
    elif not args.model:
        parser.error('--model is required unless --fixed-program is provided.')
    if args.runtime == 'openai' and not args.base_url and not args.smoke and args.fixed_source is None:
        parser.error('The OpenAI-compatible runtime needs --base-url.')
    if args.budget_s <= 0 or args.max_decisions <= 0:
        parser.error('Wall budget and motion decision budget must be positive.')
    if (args.sam3_python is None) != (args.sam3_checkpoint is None):
        parser.error('Provide both --sam3-python and --sam3-checkpoint to enable SAM3.')
    if args.sam3_checkpoint is not None:
        if not args.sam3_python.is_file() or not os.access(args.sam3_python, os.X_OK):
            parser.error('--sam3-python must name an executable interpreter.')
        if not args.sam3_checkpoint.is_file():
            parser.error('--sam3-checkpoint must name a local checkpoint.')
        # Preserve the interpreter's venv symlink so the worker uses that environment.
        args.sam3_python = args.sam3_python.absolute()
        args.sam3_checkpoint = args.sam3_checkpoint.resolve()
    args.skill = None
    if args.skill_file is not None:
        try:
            args.skill = load_skill(args.skill_file, args.task, args.seed)
        except (OSError, ValueError) as exc:
            parser.error(f'--skill-file: {exc}')
    args.output = args.output.resolve()
    return args


def main(args=None, *, policy_fn=run_model):
    args = args or arguments()
    spec, config = configure(args)
    args.output.mkdir(parents=True, exist_ok=False)
    metrics = EpisodeMetrics(args.output)
    deadline = time.perf_counter() + args.budget_s
    host = TimedHost(config, spec, args.output, metrics, deadline)
    skill_metadata = args.skill.save_snapshot(args.output) if args.skill is not None else None
    original_config = SimulationSettings.application_config

    def application_config(self):
        settings = original_config(self)
        settings.update(active_gpu=int(os.environ.get('SWEEP_RTX_INDEX', '0')), physics_gpu=0, multi_gpu=False)
        settings['extra_args'].append('--allow-root')
        return settings

    sim = SimDispatcher()
    ledger = Ledger()
    toolkit = None
    sam3 = None
    if args.sam3_checkpoint is not None:
        sam3 = Sam3Worker(args.sam3_python, args.sam3_checkpoint,
                          Path(upstream_module_file).resolve().parents[1], args.output / 'sam3_worker.log')
    generation = {}
    fixed = args.fixed_source is not None
    if fixed:
        generation.update(runtime='fixed_program', model_telemetry={
            'model_telemetry_source': 'fixed_program_without_model',
            'gpt_request_attempts': 0, 'gpt_successful_responses': 0,
            'input_tokens': 0, 'output_tokens': 0, 'cached_input_tokens': 0, 'reasoning_output_tokens': 0,
            'model_request_wall_s': 0.0, 'model_request_latency_coverage': 0,
            'server_inference_time_s': None, 'server_inference_coverage': 0, 'model_compute_only_s': None,
        })
    status, reason, error = 'error', 'startup_error', None
    try:
        with patch.object(SimulationSettings, 'application_config', application_config):
            host.reset()
        backend = R5Backend(host, sim, config.instruction, args.task, args.max_decisions, sam3=sam3)
        workspace = args.output / 'workspace'
        workspace.mkdir()
        # HexaShell owns its task card, images, Cell kernel and transcript.
        prompt, images = make_prompt(args, config, backend) if policy_fn is run_model else (None, [])
        mode_options = {'max_programs': 1, 'program_timeout_s': max(0.001, deadline - time.perf_counter())} if fixed else {}
        toolkit = LoggedToolkit(R5Robot(backend, ledger=ledger), arm='program' if fixed else 'cells',
                                workspace=workspace, images='on-demand', feedback='rich', metrics=metrics,
                                **mode_options)
        result = Future()

        def policy():
            try:
                if fixed:
                    result.set_result(run_fixed_program(args, toolkit))
                else:
                    result.set_result(policy_fn(args, toolkit, backend, workspace, prompt, images, deadline))
            except BaseException as exc:
                result.set_exception(exc)

        worker = Thread(target=policy, daemon=True, name='r5-policy')
        worker.start()
        while not result.done() and time.perf_counter() < deadline + 12:
            sim.poll()
        if result.done():
            generation.update(result.result())
        else:
            backend.cancel()
            generation.update(runtime='fixed_program' if fixed else args.runtime, status='timeout',
                              stop_reason='runtime_shutdown_timeout')
        if generation['status'] == 'engineering_check':
            status, reason = 'engineering_check', generation.get('stop_reason') or 'observation_motion_smoke'
        elif host.assessment.status == 'invalid':
            status, reason = 'invalid', 'native_invalid'
        elif generation['status'] == 'error' and not host.check_success():
            status, reason = 'error', 'fixed_program_error' if fixed else 'model_runtime_error'
        elif host.executed == 0:
            status, reason = 'zero_actions', generation.get('stop_reason') or 'no_actions_applied'
        else:
            status = 'finished'
            reason = ('native_' + host.assessment.status if host.assessment.status in TERMINAL
                      else host.limit or ('motion_decision_limit' if host.decisions >= args.max_decisions else None)
                      or generation.get('stop_reason') or generation['status'])
    except BaseException as exc:
        error = f'{type(exc).__name__}: {exc}'
        traceback.print_exc()
    finally:
        sim.stopped.set()
        if sam3 is not None:
            sam3.close()
        metrics.mark_result()
        metrics.event('episode_outcome', status=status, reason=reason)
        metrics.agent_end = metrics.result_time
        sim_time = host.backend.time_s() if host._ready else None
        generation.update(model_requested=None if fixed else args.model, reasoning_effort=None if fixed else args.reasoning)
        generation.update(r5_api_profile=API_PROFILE, sam3_checkpoint=str(args.sam3_checkpoint) if sam3 else None)
        if fixed:
            snapshot = args.output / 'workspace' / 'program_01.py'
            generation['fixed_program'] = {
                'source_name': args.fixed_program.name,
                'sha256': hashlib.sha256(args.fixed_source.encode('utf-8')).hexdigest(),
                'snapshot': str(snapshot.relative_to(args.output)) if snapshot.is_file() else None,
            }
        if skill_metadata is not None:
            generation['stage2_skill'] = skill_metadata
        (args.output / 'generation.json').write_text(json.dumps(generation, ensure_ascii=False, indent=2, default=str))
        (args.output / 'tool_turns.json').write_text(json.dumps(toolkit.turns if toolkit else [], indent=2))
        ledger.write_jsonl(args.output / 'calls.jsonl')
        if host._ready:
            host.record_assessment()
        summary = metrics.finish(host_counts={
            'decisions': host.decisions, 'executed_actions': host.executed, 'rejected_actions': host.rejected,
            'action_timeouts': host.timeouts, 'simulation_steps': host.ticks,
            'python_cells': generation.get('python_cells', sum(turn['tool'] == 'python' for turn in toolkit.turns) if toolkit else 0),
        }, simulation_time_s=sim_time, status=status, model_telemetry=generation.get('model_telemetry'))
        summary['termination_reason'] = reason
        if skill_metadata is not None:
            summary['stage2_skill'] = skill_metadata
        if fixed:
            summary['fixed_program'] = generation['fixed_program']
            summary['actions']['fixed_program_calls'] = sum(
                turn['tool'] == 'run_program' for turn in toolkit.turns) if toolkit else 0
        (args.output / 'metrics.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=str))
        host.close(status=status, reason=reason, error=error)
    print(json.dumps({'task': args.task, 'status': status, 'reason': reason, 'error': error}))
    return 2 if status == 'error' else 0


if __name__ == '__main__':
    raise SystemExit(main())
