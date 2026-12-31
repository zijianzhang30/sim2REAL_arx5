import hashlib,json,os,re
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parent
TASKS=('L3-02','L3-03')
SEEDS=(73000, 73001, 73002, 73003, 73004, 73005, 73006, 73007, 73008, 73100, 73101)
def sha(b):return hashlib.sha256(b).hexdigest()
def require(test,msg):
    if not test:raise ValueError(msg)
def read(p):return json.loads(Path(p).read_bytes())
def profile(task,seed):
    require(task in TASKS and seed in SEEDS,'unregistered task or seed')
    return dict(R5_DEV_SEED=str(seed),R5_CONTACT_PROFILE='grip_v1' if task==TASKS[0] else 'stock',
        R5_NUT_START='one_turn' if task==TASKS[0] else 'original',R5_SUITE='december')
import ast,math
MODES={'F':'physical_only','G':'recovery_only','H':'helpers_only','S':'executable'}
FIELDS={'F':('physical',),'G':('recovery',),'H':('code',),'S':('procedure','physical','recovery','code')}
MODES['J']=MODES['S']
FIELDS['J']=FIELDS['S']
TITLES={'procedure':'Procedure','physical':'Physical Knowledge','recovery':'Recovery'}

# The learner can only compose vetted, pure geometry operations. The registry
# is not part of the policy prompt. Only selected helpers enter the isolated worker.
def axial_residual(shaft_point, exposed_end, nut_point):
    """Return the radial offset vector in metres from the observed shaft line to a nut point."""
    p=np.asarray(shaft_point,dtype=float)
    axis=np.asarray(exposed_end,dtype=float)-p
    along=nut_axial_position(shaft_point,exposed_end,nut_point)
    return np.asarray(nut_point,dtype=float)-p-along*axis/np.linalg.norm(axis)

def signed_axial_turn(axis, before, after):
    """Signed degrees of a directed feature about a measured outward axis. Inputs are XYZ vectors."""
    a,u,v=np.asarray([axis,before,after],dtype=float)
    if a.shape!=(3,) or not np.isfinite([a,u,v]).all() or np.linalg.norm(a)<1e-9:
        raise ValueError('Invalid XYZ or axis')
    a=a/np.linalg.norm(a)
    u=u-(u@a)*a
    v=v-(v@a)*a
    if min(np.linalg.norm(u),np.linalg.norm(v))<1e-9:
        raise ValueError('No transverse direction')
    return math.degrees(math.atan2(float(a@np.cross(u,v)),float(u@v)))

def axial_progress(shaft0, end0, nut0, shaft1, end1, nut1):
    """Compute signed outward nut travel between observations in metres using corresponding rod landmarks."""
    return nut_axial_position(shaft1,end1,nut1)-nut_axial_position(shaft0,end0,nut0)

def shared_turn(lower0, lower1, upper0, upper1):
    """Return conservative common signed degrees and layer mismatch from two pairs of directed XY vectors."""
    x=heading_increment_deg(lower0,lower1)
    y=heading_increment_deg(upper0,upper1)
    return (math.copysign(min(abs(x),abs(y)),x) if x*y>0 else 0.0, x-y)

def footprint_margin(xy_corners, target_center, target_heading, half_size):
    """Minimum signed edge margin for all observed XY corners inside an oriented rectangle in matching units."""
    p=np.asarray(xy_corners,dtype=float)
    c=np.asarray(target_center,dtype=float)
    h=np.asarray(target_heading,dtype=float)
    w=np.asarray(half_size,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not len(p) or any(x.shape!=(2,) for x in [c,h,w]):
        raise ValueError('Expected XY pairs')
    if not np.isfinite(p).all() or not np.isfinite([c,h,w]).all() or np.linalg.norm(h)<1e-9 or min(w)<=0:
        raise ValueError('Bad rectangle')
    a=h/np.linalg.norm(h)
    return float(np.min(w-np.abs((p-c)@np.array([[a[0],-a[1]],[a[1],a[0]]]))))

def stack_offset(lower_center, upper_center, lower_heading):
    """Upper center offset along and across the lower cover in measured XY units."""
    lower,upper,h=np.asarray([lower_center,upper_center,lower_heading],dtype=float)
    if lower.shape!=(2,) or not np.isfinite([lower,upper,h]).all() or np.linalg.norm(h)<1e-9:
        raise ValueError('Expected two finite XY centers and a directed XY heading')
    a=h/np.linalg.norm(h)
    delta=upper-lower
    return float(delta@a),float(a[0]*delta[1]-a[1]*delta[0])

REGISTRY={'L3-02':(axial_progress,axial_residual,signed_axial_turn),
          'L3-03':(shared_turn,footprint_margin,stack_offset)}
def candidates(t):
    return {f.__name__:f for f in REGISTRY[t]}
def spec(f):
    import inspect
    return (f.__name__,str(inspect.signature(f))[1:-1],f.__doc__)
def baseparts(task,arm):
    from simpleharness.core.skills import load_skill
    require(arm in MODES and task in TASKS,'unregistered')
    src=load_skill(task,MODES[arm])
    st={name:[row[2:] for row in next(sec for sec in src.sections if sec.startswith('## '+TITLES[name]+'\n')).splitlines() if row.startswith('- ')] for name in FIELDS[arm] if name!='code'}
    if 'code' in FIELDS[arm]:st['code']=[]
    return src,st
def load_parts(t,arm,k):
    src,original=baseparts(t,arm)
    if k=='baseline':return src,original,None
    require(re.fullmatch('[0-9a-f]{64}',k),'bad key')
    content=(ROOT/'evolution'/(k+'.json')).read_bytes()
    require(sha(content)==k,'candidate digest')
    x=json.loads(content); st=x['parts']
    require(x['task']==t and x['arm']==arm and x['version'] in range(1,8) and st.keys()==original.keys(),'bad scope')
    for key,lines in st.items():
        if key=='code':
            require(len(lines)==len(set(lines))<=len(candidates(t)) and set(lines)<=set(candidates(t)),'unapproved function')
        else:
            require(len(lines)==len(original[key]) and all(0<len(line)<=470 and not re.search(r'[\n\r#`]',line) for line in lines),'invalid section')
    return src,st,x
def skill_for(task,mode=None,key=None):
    import inspect
    arm=os.environ['R5_EVOLVE_ARM']
    require(mode is None or mode==MODES[arm],'component mismatch')
    if key is None:key=os.environ['R5_PROC_ID']
    src,st,x=load_parts(task,arm,key)
    if not x:return src
    sections=list(src.sections); markdown=src.markdown
    for i,old in enumerate(sections):
        name=next(n for n,h in TITLES.items() if old.startswith('## '+h+'\n'))
        sections[i]='## '+TITLES[name]+'\n\n'+'\n'.join('- '+line for line in st[name])
        markdown=markdown.replace(old,sections[i])
    extra=[candidates(task)[k] for k in st.get('code',[])]
    helpers=src.helpers+''.join('\n\n'+inspect.getsource(f) for f in extra)
    meta=dict(task=task,version=arm+str(x['version'])+'-'+key[:12],sources=x['sources'],parent=x['parent'],candidate=key,field=x['field'],language='en')
    return replace(src,sections=tuple(sections),markdown=markdown,metadata=meta,helpers=helpers,functions=src.functions+tuple(map(spec,extra)))
def check_case(task,seed):
    require(all(os.environ.get(k)==v for k,v in profile(task,seed).items()),'invalid case')
    require(os.environ['SH_SKILL_MODE']==MODES[os.environ['R5_EVOLVE_ARM']] and os.environ['SH_HARNESS']=='shared-v1','mode')
