"""Post-hoc endpoint for *completed* LLM4Robot trajectories.

All measurement rules are functions of the scene and time series. Admission,
pairing and previously reviewed interrupted receipts live outside these rules.
"""
import hashlib
import json
import math
from pathlib import Path

if __package__:
    from . import physical_v1 as v1, physical_v2 as v2
else:
    import physical_v1 as v1, physical_v2 as v2

METRIC = 'physical_completion_v3'
CUP, NUT, FLAGS = v2.CUP, v2.NUT, v2.FLAGS
CAP, BOOK, PUSH = 'L2-01', 'L2-02', 'L3-03'
require = v2.require
UPRIGHT_RAD = 0.22   # generic upright() tolerance in bench/evaluation.py
GAP_M = .002         # native cap clearance
BOOK_TOL_M = .002    # native travel tolerance


def held(obj, arm):
    pair = obj['fingers'][arm]
    require(len(pair) == 2 and all(map(math.isfinite, pair)), 'Invalid finger forces')
    return min(pair) > .05


class UprightCup:
    """Keep V2 nesting/support/settling. Its native shortcut also needs an upright base."""
    def __init__(self, p):
        self.monitor = v2.CupWindow(p)
        self.evidence = {}

    def observe(self, tick, time, m):
        self.monitor.observe(tick, time, m)
        axis = v2.axes(m['objects']['lower_cup']['pose'])[2]
        upright = axis[2] >= math.cos(UPRIGHT_RAD)
        self.evidence = dict(self.monitor.evidence, upright=upright,
                             base_tilt_deg=math.degrees(math.acos(max(-1., min(1., axis[2])))))


class CapRemoval:
    """A slip then a regrasp is not a pull. A genuine re-insertion allows a retry."""
    def __init__(self, p):
        self.p = p
        self.ready = False
        self.previous = None
        self.first = self.valid = self.last_capped = None

    def observe(self, tick, time, m):
        c, o = m['criteria'], m['objects']
        gap = v1.number(c, 'current_axial_gap_m')
        dual = held(o['body'], self.p['body_arm']) and held(o['cap'], self.p['cap_arm'])
        inserted = v1.flag(c, 'tip_in_cap_cavity')
        if inserted:
            require(gap < 0, 'Contradictory cap state')
            self.ready = True
            self.last_capped = tick
            self.valid = None
        if self.previous is not None and self.previous < GAP_M <= gap:
            if self.first is None:
                self.first = tick
            if self.ready and dual:
                self.valid = tick
            self.ready = False
        self.previous = gap
        self.evidence = dict(first_clear_tick=self.first, last_capped_tick=self.last_capped,
                             held_clear_tick=self.valid, final_gap_mm=gap*1000)


class BookExtraction:
    """Both grips must coincide with reaching the requested pull distance.

    The study's gross displacement guard uses one requested pull length in
    the table plane. It is deliberately independent of the 2 mm travel tolerance.
    Holding the top book's weight and correcting earlier slips are allowed.
    """
    def __init__(self, p):
        self.p = p
        self.length = v1.number(p, 'minimum_travel_m')
        require(self.length > BOOK_TOL_M and p['require_top_book_hold'], 'Unexpected book setup')
        self.start = p['initial_upper_xy']
        self.previous = None
        self.first = self.dual = self.valid = None
        self.at_first = self.at_valid = None
        self.peak = 0.

    def observe(self, tick, time, m):
        c, o = m['criteria'], m['objects']
        top = o['upper_book']
        travel = v1.number(c, 'outward_travel_m')
        shift = math.dist(self.start, top['pose'][:2])
        require(math.isfinite(shift), 'Invalid book pose')
        self.peak = max(self.peak, shift)
        limit = self.length - BOOK_TOL_M
        if travel < limit:
            self.valid = self.dual = self.at_valid = None
        if self.previous is not None and self.previous < limit <= travel:
            if self.first is None:
                self.first, self.at_first = tick, shift*1000
            if held(top, self.p['support_arm']) and held(o['middle_book'], self.p['manipulation_arm']):
                self.dual = tick
                if shift <= self.length:
                    self.valid, self.at_valid = tick, shift*1000
        self.previous = travel
        self.evidence = dict(first_pull_tick=self.first, dual_pull_tick=self.dual,
                             supported_pull_tick=self.valid, final_travel_mm=travel*1000,
                             top_first_mm=self.at_first, top_supported_mm=self.at_valid,
                             top_final_mm=shift*1000, top_max_mm=self.peak*1000,
                             top_limit_mm=self.length*1000, within_limit=shift<=self.length)


class NutEvidence:
    """V2 primary endpoint. Record an independent, more restrictive axial check.

    A lateral departure between samples cannot prove or disprove axial removal.
    This extra diagnostic is never used to selectively reject a success.
    """
    def __init__(self, p):
        self.order = v2.NutOrder()
        self.last_grip = self.last_t = None
        self.at_off = {}
        self.p = p

    def observe(self, tick, time, m):
        self.order.observe(tick, time, m)
        if self.order.off is None or self.order.off == tick:
            obj, c = m['objects'], m['criteria']
            b, u = obj['anchor'], obj['nut']
            if v1.flag(c, 'body_held') and v1.flag(c, 'nut_held'):
                self.last_grip, self.last_t = tick, time
            if self.order.off == tick:
                axes = v2.axes(b['pose'])
                xy = [tuple(v2.dot([x-y for x,y in zip(pt,b['pose'][:3])],a)
                            for a in axes[:2]) for pt in u['corners']]
                center = tuple(sum(p[i] for p in xy)/len(xy) for i in (0,1))
                side = math.hypot(*center)-max(math.dist(p,center) for p in xy)-.0095
                gap = v1.number(c,'tip_clearance_m')
                self.at_off = dict(off_axis_mm=gap*1000, off_side_mm=side*1000,
                    off_controlled_deg=math.degrees(c['relative_turn_rad']),
                    off_controlled_rise_mm=1000*c['relative_rise_m'],
                    off_last_dual_tick=self.last_grip,
                    off_since_dual_s=None if self.last_t is None else time-self.last_t,
                    axial_observation=(gap>.0003 and side<=.0003))
        self.evidence = dict(self.order.evidence, **self.at_off)


def evaluate(task, params, frames):
    monitors = {CUP:UprightCup, NUT:NutEvidence, CAP:CapRemoval, BOOK:BookExtraction}
    require(task in (*monitors, PUSH), 'Unknown task')
    monitor = monitors[task](params) if task != PUSH else None
    prev = None
    count = 0
    for tick,t,m in frames:
        require(type(tick) is int and math.isfinite(t), 'Invalid sample')
        if prev is not None:
            require(t>prev[1] and tick==prev[0]+1,'Discontinuous physics stream')
        if monitor is not None:
            monitor.observe(tick,t,m)
        prev=(tick,t)
        count+=1
    require(count>0,'Missing physics stream')
    return dict(monitor.evidence if monitor else {}, physics_samples=count,last_tick=prev[0])


def decision(task, baseline, evidence):
    old = v2.decision(task, baseline, evidence)
    if task == CUP:
        return old and evidence['upright']
    if task == CAP:
        return old and evidence['held_clear_tick'] is not None
    if task == BOOK:
        return old and evidence['supported_pull_tick'] is not None and evidence['within_limit']
    require(task in (NUT, PUSH), 'Unknown task')
    return old


def score_file(path, *, review=None):
    path = Path(path)
    d = path.parent
    raw = path.read_bytes() if path.exists() else None
    r = json.loads(raw) if raw is not None else {}
    digest = hashlib.sha256(raw).hexdigest() if raw is not None else None
    if review is None:
        require(raw is not None,'No terminal receipt')
        out = v1.score(r)
        task, baseline = out['task'], out['physical_completion']
    else:
        require(review['native'] is None and review['run']==d.name, 'Unapproved recovery')
        require(not r or r['evaluation_validity']=='not_evaluated', 'Unexpected result')
        task, baseline = review['task'], review['physical_completion']
        out = dict(task=task,native=None)
    scene = json.loads((d/'scene.json').read_bytes())['household']
    params = dict(scene['parameters'])
    if task == BOOK:
        params['initial_upper_xy'] = scene['initial_poses']['upper_book'][:2]
    data = {}
    ev = evaluate(task, params, v2.trajectory(d/'episode.jsonl',data))
    last = data['last']
    if r:
        require(last['metrics']['objects']==r['assessment']['metrics']['objects'],
                'Result and trace disagree at close')
    if review is not None:
        digest = digest or data['episode_sha256']
        require(digest==review['digest'], 'Recovery digest mismatch')
        if last['status'] in ('succeeded','failed'):
            require((last['status']=='succeeded')==baseline, 'Terminal review disagrees')
        else:
            require(task==NUT and not r and baseline is True and
                    last['status']=='running', 'Missing terminal decision')
    old = v2.decision(task, baseline, ev)
    score = decision(task, baseline, ev)
    out.update(metric=METRIC, digest=digest, episode_sha256=data['episode_sha256'],
               previous_physical=baseline, physical_v2=old, physical_completion=score,
               evidence_v3=ev, timing_only=(old and ev['dual_pull_tick'] is not None)
               if task == BOOK else score,
               axial_sensitivity=(score and ev.get('axial_observation',False))
               if task == NUT else score)
    return out


if __name__=='__main__':
    import sys
    if len(sys.argv)<2:
        raise SystemExit('Provide one or more original result.json paths')
    for path in sys.argv[1:]:
        print(json.dumps(score_file(path),allow_nan=False))
