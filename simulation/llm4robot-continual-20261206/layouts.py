"""Preregister fresh, small LLM4Robot-Bench reset perturbations."""

from argparse import ArgumentParser
from contextlib import contextmanager
from dataclasses import replace
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
from random import Random
import sys
from unittest.mock import patch

import numpy as np


BASE = Path('/vepfs-C区/zijian')
ROOT = Path(__file__).resolve().parent
TASKS = ('L2-01', 'L2-02', 'L1-03', 'L2-05', 'L3-01', 'L3-03', 'L3-04', 'L3-02')
SPLITS = {'development': range(73000, 73010), 'heldout': range(73100, 73110)}
REFERENCE = BASE / 'EvoReuse/outputs/evoreuse_cell_library_expansion_20261201/layouts/library_holdout_layouts.py'


def load_module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def digest(value):
    return sha256(json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def poses(row):
    return {k: [round(float(x), 7) for x in v['pose']] for k, v in row['tracked'].items()}


def draw(task, seed, attempt):
    rng = Random(f'llm4robot-continual-v1/{task}/{seed}/{attempt}')
    dx, dy = (round(rng.uniform(-0.012, 0.012), 7) for _ in range(2))
    return {'variant': seed, 'translation': [dx, dy, 0.0],
            'offset_x': round(rng.uniform(0.006, 0.035), 7), 'yaw': 0.0}


@contextmanager
def drawer_layout(resolve, site, definition):
    from robot_tasks import initial_layout as native

    fallback = native.layout

    def choose(raw):
        if raw.get('initial_layout') != site:
            return fallback(raw)
        entry = {'schema_version': 1, 'name': site, 'task_id': 'L2-05',
                 'base_runtime_sha256': native.scenes()['L2-05']['runtime_sha256'],
                 'operations': [{'roots': ['/World/L2/organizer', '/World/L2/support_box'],
                                 'translation_world_m': definition['translation']}]}
        return entry | {'sha256': digest(entry)}

    def selected(task, **kwargs):
        spec, config = resolve(task, **kwargs)
        return spec, replace(config, raw=config.raw | {'task': config.raw['task'] | {'initial_layout': site}})

    with patch.object(native, 'layout', choose):
        yield selected


@contextmanager
def registered_layout(resolve, task, site, definition):
    if task == 'L2-05':
        with drawer_layout(resolve, site, definition) as selected:
            yield selected
        return
    ref = load_module(REFERENCE)
    hat = json.loads((REFERENCE.parent / 'cases.json').read_text())['hat_profile']
    if task == 'L1-03':
        variants = hat['tasks'][task]['variants']
        groups = [g | {'delta_m': definition['translation']} for g in variants[0]['groups']]
        variants.append({'variant': definition['variant'], 'seed': definition['variant'],
                         'sampling_attempt': 0, 'groups': groups, 'rotations': []})
    with patch.object(ref, 'case_id', lambda _: site), ref.raw_layout(
        resolve, task, {task: definition}, project=BASE / 'EvoReuse', hat_profile=hat,
    ) as selected:
        yield selected


def historic_poses(task):
    roots = (BASE / 'EvoHarness/runs/eval', BASE / 'pyrua_lean/runs/eval', BASE / 'PhysLadder/runs')
    found = set()
    for root in roots:
        for p in root.glob(f'{task}_*/scene.json'):
            try:
                rows = json.loads(p.read_text()).get('household', {}).get('initial_poses', {})
                if rows:
                    found.add(digest({k: [round(float(x), 7) for x in v] for k, v in rows.items()}))
            except (OSError, ValueError, TypeError):
                continue
    return found


def geometry_gate(config, before, after, old_design, new_design, definition):
    from robot_tasks.backends.scene_geometry import bench_geometry

    tools = load_module(BASE / 'EvoHarness/experiments/acquisition/development_layouts.py')
    old = tools.bounds_by_path(before)
    new = tools.bounds_by_path(after)
    if old.keys() != new.keys():
        raise ValueError('Scene object inventory changed')
    if old_design is not None:
        parameters = dict(new_design.parameters)
        frames = {}
        if config.task_id == 'L1-03':
            frames = {key: definition['translation'] for key in ('hook_start', 'hook_end')}
        elif config.task_id == 'L3-03':
            frames = {key: [definition['offset_x'], 0.0] for key in ('start_centre_xy', 'target_centre_xy')}
            for key in ('start_vertices', 'target_vertices'):
                if key in parameters:
                    frames[key] = 0.0
        for name, delta in frames.items():
            if name not in parameters:
                continue
            if not np.allclose(np.asarray(parameters[name]), np.asarray(old_design.parameters[name]) + delta,
                               atol=1e-8, rtol=0):
                raise ValueError(f'Scoring geometry changed shape or shifted unexpectedly: {name}')
            parameters[name] = old_design.parameters[name]
        tools.check_native_design(old_design, replace(new_design, parameters=parameters), after)
    bench = bench_geometry(config)
    midpoint, size = np.asarray(bench.centre), np.asarray(bench.size)
    lower, upper = midpoint - size / 2, midpoint + size / 2
    boxes_before, boxes_after = {}, {}
    for path, rec in old.items():
        if 'bounds' not in rec or 'bounds' not in new[path]:
            continue
        boxes_before[path] = tools.world_aabb(rec)
        boxes_after[path] = tools.world_aabb(new[path])
        a, b = boxes_before[path]
        c, d = boxes_after[path]
        if abs(c[2] - a[2]) >= 1e-7 or abs(d[2] - b[2]) >= 1e-7:
            raise ValueError(f'World height changed for {path}')
        old_margin = min((a - lower)[:2].min(), (upper - b)[:2].min())
        new_margin = min((c - lower)[:2].min(), (upper - d)[:2].min())
        if new_margin < min(0.0, old_margin) - 1e-8:
            raise ValueError('Placement worsens the native table overhang')
    paths = list(boxes_before)
    for i, path in enumerate(paths):
        for other in paths[i + 1:]:
            old_gap = tools.box_clearance(boxes_before[path], boxes_before[other])
            new_gap = tools.box_clearance(boxes_after[path], boxes_after[other])
            if old_gap > .003 and new_gap < .002:
                raise ValueError('Placement removes native clearance')


def freeze(task):
    from robot_tasks import initial_layout as native
    from robot_tasks.registry import resolve_task
    from robot_tasks.tasks.bench.arm_selection import resolve_bench_spec

    native_id = 'L3-04_v3' if task == 'L3-04' else task
    _, reference = resolve_task(native_id, depth=True)
    raw = reference.raw['task']
    original = native.scene_record(raw)
    design = resolve_bench_spec(raw, reference.robot) if task != 'L3-02' else None
    seen = historic_poses(task) | {digest(poses(original))}
    result = {'task': task, 'instruction': reference.instruction, 'native_registry_id': native_id}
    for partition, seeds in SPLITS.items():
        cases = []
        for seed in seeds:
            site = f'continual_{task.lower().replace("-", "_")}_{seed}'
            rejections = set()
            for index in range(96):
                params = draw(task, seed, index)
                with registered_layout(resolve_task, task, site, params) as selected:
                    spec, config = selected(task, depth=True)
                    settings = config.raw['task']
                    observed = native.scene_record(settings)
                    identity = digest(poses(observed))
                    if identity in seen:
                        continue
                    try:
                        candidate_design = resolve_bench_spec(settings, config.robot) if design is not None else None
                        geometry_gate(config, original, observed, design, candidate_design, params)
                    except (AssertionError, ValueError) as error:
                        rejections.add(str(error))
                        continue
                seen.add(identity)
                cases.append({'seed': seed, 'layout': site, 'definition': params, 'pose_sha256': identity,
                              'config_sha256': sha256(spec.default_config.read_bytes()).hexdigest(),
                              'runtime_sha256': observed['runtime_sha256']})
                break
            else:
                raise ValueError(f'Unable to register distinct geometrically valid reset for {task} seed {seed}: {sorted(rejections)}')
        result[partition] = cases
    return result


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('task', choices=TASKS)
    args = parser.parse_args()
    result = freeze(args.task)
    path = ROOT / 'layouts' / f'{args.task}.json'
    path.parent.mkdir(exist_ok=True)
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
    if path.is_file() and path.read_text() != encoded:
        sys.exit('Frozen layout differs from current preflight')
    path.write_text(encoded)
    print(args.task, '10 development + 10 held-out layouts registered', flush=True)
