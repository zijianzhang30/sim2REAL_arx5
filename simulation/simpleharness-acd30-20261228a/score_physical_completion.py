"""Offline secondary endpoint for LLM4Robot. Never mutate a rollout or its reward.

CLI examples from simpleharness:
  python tools/llm4robot/score_physical_completion.py path/to/result.json
  python tools/llm4robot/score_physical_completion.py --released runs/<study>
A released directory has results.json and one verified.json per published run.
The book score uses the final state and the native peak common turn, not the
largest individual rotation. This is a post hoc endpoint, not a simulated rerun.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

METRIC = 'physical_completion_v1'
NUT = 'L3-02'
BOOKS = 'L3-03'
BOOK_TOLERANCE_DEG = 10
MIN_COMMON_DEG = 360 - BOOK_TOLERANCE_DEG
MIN_TRANSFER_M = 0.003  # L3-03 scene push_translation_m


def flag(obj, key):
    value = obj[key]
    if type(value) is not bool:
        raise ValueError('Expected boolean for ' + key)
    return value


def number(obj, key):
    value = obj[key]
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('Expected finite number for ' + key)
    return value


def score(result):
    if (result['status'] != 'finished' or result['evaluation_validity'] != 'valid'
            or not flag(result, 'task_evaluated') or number(result, 'executed_actions') < 1):
        raise ValueError('Invalid or unfinished trial')
    native = flag(result, 'success')
    task = result['task_id']
    row = dict(metric=METRIC, task=task, native=native)
    if task == NUT:
        c = result['assessment']['metrics']['criteria']
        turn = flag(c, 'rotation_witness')
        off = flag(c, 'nut_detached')
        row.update(physical_completion=turn and off, rotation_witness=turn,
                   nut_detached=off, turn_deg=math.degrees(number(c, 'relative_turn_rad')),
                   rise_mm=1000 * number(c, 'relative_rise_m'))
    elif task == BOOKS:
        m = result['assessment']['metrics']
        c = m['criteria']
        angle = number(c, 'common_rotation_progress_deg')
        count = number(c, 'books_in_target')
        if (number(c, 'required_books') != 2 or number(c, 'required_rotation_deg') != 360
                or count not in (0, 1, 2) or angle < 0 or not flag(c, 'upper_book_containment_required')
                or not flag(c, 'both_arms_required') or flag(c, 'release_required')):
            raise ValueError('Unexpected L3-03 scoring profile')
        required = ('started_in_start_rectangle', 'lower_book_in_target',
                    'lower_book_table_supported', 'upper_book_supported_by_lower',
                    'both_arms_push_witness', 'simultaneous_push_witness')
        blocked = [k for k in required if not flag(c, k)]
        blocked += [k for k in ('lifted_now', 'grasped_now') if flag(c, k)]
        if count != 2:
            blocked.append('books_in_target')
        if number(c, 'transfer_distance_m') < MIN_TRANSFER_M:
            blocked.append('transfer_distance_m')
        if (not flag(m, 'process_constraints_satisfied') or c['constraint_violations'] != []
                or m['constraint_violations'] != []):
            blocked.append('process_constraints')
        row.update(common_deg=angle, books_in_target=count, other_gates_pass=not blocked,
                   unmet_other_gates=blocked, physical_completion=angle >= MIN_COMMON_DEG and not blocked)
    elif task in ('L1-04', 'L2-01', 'L2-02'):
        row['physical_completion'] = native
    else:
        raise ValueError('Unknown task ' + str(task))
    return row


def score_file(path):
    raw = Path(path).read_bytes()
    record = score(json.loads(raw))
    record['digest'] = hashlib.sha256(raw).hexdigest()
    return record


def annotate_released(directory, rows):
    """Only follow explicitly released and verified records, never scan for runs."""
    base = Path(directory)
    seen = set()
    for row in rows:
        name = row['run']
        if (not name.startswith(row['task'] + '_') or Path(name).name != name
                or name in seen):
            raise ValueError('Invalid or duplicate run')
        seen.add(name)
        receipt = json.loads((base / name / 'verified.json').read_bytes())
        for key in ('id', 'task', 'run', 'v', 'seed', 'phase', 'success'):
            if row[key] != receipt[key]:
                raise ValueError('Ledger mismatch ' + name + ' ' + key)
        a = score_file(base / name / 'result.json')
        if a['native'] != flag(row, 'success') or a['task'] != row['task']:
            raise ValueError('Native mismatch ' + name)
        if row['task'] == NUT and a['physical_completion'] != flag(row, 'rotation_and_detachment'):
            raise ValueError('Nut witness mismatch ' + name)
        row['physical_completion'] = a['physical_completion']
        row['physical_evidence'] = a
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('files', nargs='+', type=Path)
    p.add_argument('--released', action='store_true', help='Read only published results.json entries')
    args = p.parse_args()
    for path in args.files:
        if args.released:
            ledger = json.loads((path / 'results.json').read_bytes())
            for r in annotate_released(path, ledger):
                print(json.dumps(dict(run=r['run'], **r['physical_evidence'])))
        else:
            print(json.dumps(dict(source=str(path), **score_file(path))))


if __name__ == '__main__':
    main()
