"""Select the December resets or original release without changing the scorer."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

ref = Path(os.environ['R5_REFERENCE'])
sys.path.extend([str(ref), str(ref/'native'), os.environ['PYRUALEAN_JOB_ROOT']])
from layouts import digest, poses
from robot_tasks import initial_layout


from dataclasses import replace
from contextlib import contextmanager, ExitStack
from unittest.mock import patch
import tempfile


def original_config(resolve, args):
    """Use the release settings directly, including its per-task gravity setting."""
    root = ref.parent/'PhysLadder'
    entries = json.loads((root/'configs/benchmark/experiments.json').read_bytes())['experiments']
    entry, = (r for r in entries if r['id']==args.task and '_' not in r['id'])
    if (args.seed != int(os.environ['PYRUALEAN_SEED']) or args.layout != 'baseline' or
            args.native_wall_s != entry['wall_time_s'] or
            os.environ.get('R5_CONTACT_PROFILE') != 'stock' or
            os.environ.get('R5_NUT_START') != 'original'):
        raise ValueError('Expected original release settings')
    spec, config = resolve(args.task, depth=True)
    instruction = config.raw['task']['instruction']
    if (spec.default_config.resolve() != (root/entry['config']).resolve() or
            instruction.strip() != entry['instruction'].strip()):
        raise ValueError('Release configuration or instruction mismatch')
    config = spec.factory.prepare_config(config)
    runtime = dict(config.raw['runtime'], seed=args.seed, max_wall_time_s=args.native_wall_s)
    return spec, replace(config, instruction=instruction, seed=args.seed,
                         raw=dict(config.raw, runtime=runtime), max_wall_time_s=args.native_wall_s)


def main():
    task = sys.argv[sys.argv.index('--task')+1]
    import importlib.util
    spec = importlib.util.spec_from_file_location('native_r5', ref/'native/run_pyrualean_r5.py')
    native = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = native
    spec.loader.exec_module(native)
    if os.environ.get('R5_COLLECT') == '1':
        from collect_calibration import collect
        native.run_model = collect
    elif os.environ.get('R5_PAIR_CHECK') == '1':
        from check_pair import check
        native.run_model = check
    elif '--smoke' in sys.argv and os.environ.get('R5_GRIP_CHECK') == '1':
        from simpleharness.adapters.llm4robot.r5 import run_policy
        def check_grip(*args, **kwargs):
            result = run_policy(*args, **kwargs)
            if result['stop_reason'] != 'finish' or not result['grip_feedback']:
                raise RuntimeError('Incomplete gripper feedback smoke test')
            return dict(result, status='engineering_check', runtime='r5_grip_check')
        native.run_model = check_grip
    elif '--smoke' not in sys.argv:
        if os.environ.get('SH_HARNESS') == 'shared-v1':
            from simpleharness.adapters.llm4robot import policy
            from evoprofile import skill_for
            policy.load_skill = skill_for
            run_policy = policy.run_policy
        else:
            from simpleharness.adapters.llm4robot.r5 import run_policy
        native.run_model = run_policy
    from placement import aligned
    output=Path(sys.argv[sys.argv.index('--output')+1]).resolve()
    with aligned(native.resolve_task,task,int(os.environ['PYRUALEAN_SEED'])) as selected:
        def configured(args):
            spec, config=original_config(selected, args)
            selected.verify(config,output)
            return spec,config
        native.configure=configured
        return native.main()

if __name__=='__main__':
    raise SystemExit(main())
