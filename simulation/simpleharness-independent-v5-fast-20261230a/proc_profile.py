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
def skill_for(task,mode='procedure',key=None):
    from simpleharness.core.skills import load_skill
    require(task in TASKS and mode=='procedure','Procedure only')
    base=load_skill(task,mode)
    if key is None:key=os.environ['R5_PROC_ID']
    if key=='baseline':return base
    require(re.fullmatch('[0-9a-f]{64}',key),'bad key')
    data=(ROOT/'evolution'/(key+'.json')).read_bytes()
    require(sha(data)==key,'unsealed skill')
    x=json.loads(data)
    require(x['task']==task and x['version'] in (1,2,3,4) and len(x['steps'])==3,'bad candidate')
    require(all(s and '\n' not in s and s.isascii() and '#' not in s for s in x['steps']),'bad lines')
    procedure='## Procedure\n\n'+'\n'.join('- '+s for s in x['steps'])
    require(base.markdown.count(base.sections[0])==1,'base')
    return replace(base,sections=(procedure,),markdown=base.markdown.replace(base.sections[0],procedure),
        metadata=dict(task=task,version='candidate-'+str(x['version'])+'-'+key[:12],
                      language='en',sources=x['sources'],parent=x['parent'],candidate=key))
def check_case(task,seed):
    require(all(os.environ.get(k)==v for k,v in profile(task,seed).items()),'wrong scene flags')
    require(os.environ['SH_SKILL_MODE']=='procedure' and os.environ['SH_HARNESS']=='shared-v1','mode')
