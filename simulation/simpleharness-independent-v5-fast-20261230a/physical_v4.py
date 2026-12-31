"""Physical completion V4. Standalone evaluator, no writes to raw episodes."""
import json
import math
from pathlib import Path
if __package__:
    from . import physical_v3 as v3, geometry
else:
    import physical_v3 as v3
    import geometry

METRIC = 'physical_completion_v4'
NUT, require = v3.NUT, v3.require


def last_controlled(frames, ev):
    """The first separation closes the window. Never use a later regrasp."""
    witness = None
    off = ev['first_off_tick']
    for tick, time, m in frames:
        c = m['criteria']
        if off is None or tick > off:
            continue
        if tick == off and not ev['axial_observation']:
            # Lateral separation itself would trivially yield zero overlap.
            continue
        if v3.v1.flag(c, 'body_held') and v3.v1.flag(c, 'nut_held'):
            o = m['objects']
            witness = dict(tick=tick, time_s=time, anchor=o['anchor']['pose'], nut=o['nut']['pose'],
                           turn_deg=math.degrees(v3.v1.number(c, 'relative_turn_rad')),
                           rise_mm=1000*v3.v1.number(c, 'relative_rise_m'),
                           turned=v3.v1.flag(c, 'rotation_witness'))
    return witness


def decide(base, witness, mm):
    if not base:
        return False, 'v3_prerequisites_failed'
    if witness is None or not witness['turned']:
        return False, 'no_controlled_turn_rise'
    require(type(mm) in (int, float) and math.isfinite(mm) and mm >= 0, 'Missing axial sweep')
    if mm > geometry.BAND_MM:
        return False, 'blocked_at_last_control'
    return True, 'clear' if mm == 0. else 'contact_band'


def score_file(path, *, review=None):
    path = Path(path)
    out = v3.score_file(path, review=review)
    base = out['physical_completion']
    out.update(metric=METRIC, physical_v3=base, evidence_v4={'reason':'v3_unchanged'})
    if out['task'] != NUT:
        return out
    d = path.parent
    params = json.loads((d/'scene.json').read_bytes())['household']['parameters']
    tip = params['shaft_tip_z']
    require(abs(tip-.12)<1e-8 and abs(params['thread_pitch_m']-.0015)<1e-8
            and abs(tip-params['initial_nut_bottom_z']-.0015)<1e-8,
            'This evaluator is for the one-turn asset')
    meshes = geometry.read_meshes(d/'scene.usda')
    mm = w = None
    if base:
        data = {}
        w = last_controlled(v3.v2.trajectory(d/'episode.jsonl', data), out['evidence_v3'])
        require(data['episode_sha256'] == out['episode_sha256'], 'Trajectory changed during scoring')
        if w and w['turned']:
            mm = geometry.obstruction(meshes, w['anchor'], w['nut'])
    score, reason = decide(base, w, mm)
    out.update(physical_completion=score, timing_only=score,
               axial_sensitivity=score and out['evidence_v3'].get('axial_observation',False),
               evidence_v4=dict(reason=reason, last_controlled=w, obstruction_mm=mm,
                                tolerance_mm=geometry.BAND_MM, zero_tolerance=score and mm==0.,
                                mesh_hashes=geometry.EXPECTED))
    return out


if __name__ == '__main__':
    import sys
    if len(sys.argv)<2:
        raise SystemExit('Provide one or more original result.json paths')
    for path in sys.argv[1:]:
        print(json.dumps(score_file(path),allow_nan=False))

