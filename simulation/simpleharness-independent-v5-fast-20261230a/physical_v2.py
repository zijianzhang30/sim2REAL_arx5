"""Non-destructive trajectory scorer for the paired LLM4Robot study.

For new completed episodes call score_file(result_json). An old result without
its trajectory cannot establish the temporal conditions for L1-04 and L3-02.
Only the study importer may supply a digest-approved terminal recovery.
"""
from collections import deque
from pathlib import Path
import hashlib
import json
import math
import itertools

if __package__:
    from . import physical_v1 as original
else:
    import physical_v1 as original

METRIC = "physical_completion_v2"
CUP, NUT = 'L1-04', 'L3-02'
WINDOW = .5
MAX_GAP = .10
POS_TOL = .001
TILT_TOL = .02
MIN_SAMPLES = 7
FLAGS = {'left_cup_grasped_by_assigned_arm', 'left_cup_placed_at_centre',
         'right_cup_grasped_after_centre_placement'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def dot(a, b):
    return sum(x*y for x,y in zip(a,b))


def axes(pose):
    require(len(pose)==7 and all(map(math.isfinite,pose)), 'Invalid pose')
    w,x,y,z=pose[3:]
    norm=w*w+x*x+y*y+z*z
    require(abs(norm-1)<.001,'Non-unit orientation')
    k=2/norm
    return ((1-k*(y*y+z*z),k*(x*y+w*z),k*(x*z-w*y)),
            (k*(x*y-w*z),1-k*(x*x+z*z),k*(y*z+w*x)),
            (k*(x*z+w*y),k*(y*z-w*x),1-k*(x*x+y*y)))


def cup_pose(base, upper):
    frame=axes(base)
    axis=axes(upper)[2]
    relative=[a-b for a,b in zip(upper[:3],base[:3])]
    return ((base[:3],upper[:3],tuple(dot(v,relative) for v in frame)),
            (frame[2],axis,tuple(dot(v,axis) for v in frame)))


def released(o):
    return all(max(o['fingers'][hand])<.05 for hand in ['left','right'])


class CupWindow:
    """A second way to verify rest when instantaneous solver velocities disagree."""
    def __init__(self,params):
        self.p=params
        self.window=deque()
        self.evidence={}

    def observe(self,tick,t,metrics):
        p=self.p
        c=metrics['criteria']
        b=metrics['objects']['lower_cup']
        u=metrics['objects']['upper_cup']
        good=(metrics['process_constraints_satisfied'] is True and not metrics['constraint_violations']
              and FLAGS.issubset(metrics['process_flags'])
              and c['nested'] is True and c['cup_on_cup_support'] is True
              and c['collider_clearance_m']>=-p['cup_contact_tolerance']
              and math.dist(b['pose'][:2],p['centre_xy'])<=p['centre_tolerance_m']
              and released(b) and released(u)
              and u['pair_forces']['lower_cup']>p['min_pair_support_n']
              and b['bench_force_n']>p['min_bench_support_n'])
        self.evidence={'settled':False}
        if not good or (self.window and (tick!=self.window[-1][0]+1 or
                                         t-self.window[-1][1]>MAX_GAP)):
            self.window.clear()
        if not good:
            return
        self.window.append((tick,t,cup_pose(b['pose'],u['pose'])))
        while len(self.window)>MIN_SAMPLES and t-self.window[1][1]>=WINDOW-1e-8:
            self.window.popleft()
        dt=t-self.window[0][1]
        self.evidence.update(samples=len(self.window),seconds=dt,first_tick=self.window[0][0])
        if dt<WINDOW-1e-8 or len(self.window)<MIN_SAMPLES:
            return
        drift=tilt=0.
        for (_,_,(pa,za)),(_,_,(pb,zb)) in itertools.combinations(self.window,2):
            drift=max(drift,*(math.dist(a,b) for a,b in zip(pa,pb)))
            tilt=max(tilt,*(math.acos(max(-1.,min(1.,dot(a,b)))) for a,b in zip(za,zb)))
        self.evidence.update(settled=(drift<=POS_TOL and tilt<=TILT_TOL),
                             position_span_mm=drift*1e3,tilt_span_rad=tilt)


class NutOrder:
    """Final detachment needs controlled rotation and rise by the first separation."""
    def __init__(self):
        self.off=None
        self.witness=None
        self.pre=False
        self.evidence={}

    def observe(self,tick,t,metrics):
        c=metrics['criteria']
        turned=original.flag(c,'rotation_witness')
        require(turned==(original.number(c,'relative_turn_rad')>math.radians(2)
                         and original.number(c,'relative_rise_m')>.00005),'Inconsistent turn evidence')
        detached=original.flag(c,'nut_detached')
        if turned and self.witness is None:
            self.witness=tick
        if detached and self.off is None:
            self.off=tick
            self.pre=self.witness is not None
        self.evidence=dict(first_off_tick=self.off,first_turn_rise_tick=self.witness,
                           witnessed_before_or_at_off=self.pre,final_off=detached,final_turn=turned)


def evaluate(task,params,frames):
    """Consume only object measurements and constraint flags, without method metadata."""
    require(task in (CUP,NUT),'Wrong trajectory task')
    monitor=CupWindow(params) if task==CUP else NutOrder()
    prev=None
    count=0
    for tick,t,m in frames:
        require(type(tick) is int and math.isfinite(t),'Invalid sample')
        if prev is not None:
            require(t>prev[1] and tick==prev[0]+1,'Discontinuous physics stream')
        monitor.observe(tick,t,m)
        prev=(tick,t)
        count+=1
    require(count>0,'Missing physics stream')
    return dict(monitor.evidence,physics_samples=count,last_tick=prev[0])


def decision(task,baseline,evidence):
    require(type(baseline) is bool,'No validated physical baseline')
    if task==CUP:
        return baseline or evidence['settled']
    if task==NUT:
        require(baseline==(evidence['final_off'] and evidence['final_turn']),
                'Receipt does not match last physics sample')
        return baseline and evidence['witnessed_before_or_at_off']
    return baseline


def trajectory(path,metadata):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for line in stream:
            h.update(line)
            x=json.loads(line)
            if x.get('event')!='physics':
                continue
            a=x.get('evaluation') or {}
            m=a.get('metrics') or {}
            if not m.get('objects'):
                require('last' not in metadata,'Missing physics sample after execution began')
                continue
            metadata['last']=a
            yield x['tick'],x['time_s'],m
    metadata['episode_sha256']=h.hexdigest()


def score_file(path,*,review=None):
    path=Path(path)
    directory=path.parent
    raw=path.read_bytes() if path.exists() else None
    result=json.loads(raw) if raw is not None else {}
    digest=hashlib.sha256(raw).hexdigest() if raw is not None else None
    if review is None:
        require(raw is not None,'No terminal receipt')
        out=original.score(result)
        task=out['task']
        baseline=out['physical_completion']
    else:
        # Reuse only the reviewed, hash-bound exception list. Never turn an
        # arbitrary partial run into a scored episode by assuming its outcome.
        require(review['native'] is None and review['run']==directory.name,'Unapproved recovery')
        require(not result or result['evaluation_validity']=='not_evaluated','Unexpected result')
        task=review['task']
        baseline=review['physical_completion']
        out=dict(task=task,native=None)
    data={}
    evidence={}
    if task in (CUP,NUT) or review is not None:
        frames=trajectory(directory/'episode.jsonl',data)
        if task in (CUP,NUT):
            params=json.loads((directory/'scene.json').read_bytes())['household']['parameters']
            evidence=evaluate(task,params,frames)
        else:
            require(sum(1 for _ in frames)>0,'No terminal evidence')
        last=data['last']
        if result:
            require(last['metrics']['objects']==result['assessment']['metrics']['objects'],
                    'Result and trace disagree at close')
        if review is not None:
            digest=digest or data['episode_sha256']
            require(digest==review['digest'],'Recovery digest mismatch')
            if last['status'] in ('succeeded','failed'):
                require((last['status']=='succeeded')==baseline,'Terminal review disagrees')
            else:
                require(task==NUT and not result and baseline is True and
                        last['status']=='running','Missing terminal decision')
        out['episode_sha256']=data['episode_sha256']
    out.update(metric=METRIC,digest=digest,previous_physical=baseline,
               physical_completion=decision(task,baseline,evidence),evidence_v2=evidence)
    return out


if __name__=='__main__':
    import sys
    if len(sys.argv)<2:
        raise SystemExit("Provide one or more original result.json paths")
    for path in sys.argv[1:]:
        print(json.dumps(score_file(path),allow_nan=False))

