from pathlib import Path
import hashlib, os, json, time, sys, subprocess
from evoprofile import flags,MODES,SEEDS,SERVICE,TASKS,GRIP,COMMON
D=Path(__file__).resolve().parent
HOST=int(sys.argv[1])
SLOTS={7803:8,17459:4}[HOST]
os.environ['ACD_HOST']=str(HOST)
CLIENT=D.parent/f'simpleharness-biforge-acd30-20261228a-{HOST}'
read=lambda p:json.loads(p.read_bytes())
sha=lambda b:hashlib.sha256(b).hexdigest()
def put(f,data):
    temp=f.with_suffix('.tmp'+str(os.getpid()))
    temp.write_text(json.dumps(data,ensure_ascii=False)+'\n')
    temp.replace(f)
def require(check,error):
    if not check:raise ValueError(error)
def plan():
    rows=[]
    for i,s in enumerate(SEEDS):
        for j in range(3):
            g='ACD'[(j+i)%3]
            h=17459 if j==0 else 7803
            for t in TASKS:
                rows.append(dict(id=f'{g.lower()}-{t[-1]}-{s}',task=t,seed=s,group=g,mode=MODES[g],host=h))
    assert len(rows)==len({x['id'] for x in rows})==30
    return rows
def client_env():
    env=dict(os.environ)
    for name in ('HTTP_PROXY','HTTPS_PROXY'):
        env[name]=env[name.lower()]='http://127.0.0.1:28330'
    env['NO_PROXY']=env['no_proxy']='localhost,127.0.0.1'
    return env
def config_for(x):
    return dict(flags(x['group'],x['task'],x['seed']),R5_OVERVIEW=str(CLIENT/'runs/r5-precision-20261218/overview_v2.json'))
def verify():
    assert sha((CLIENT/'source.sha256').read_bytes())=='da0812e70e6073327174ee046b51558ddafadfb95f9490d7410e459a01f412e9'
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=CLIENT,check=True)
    assert sha((CLIENT/'simpleharness/adapters/llm4robot/assets/r5_grip_v1.usda').read_bytes())==GRIP['asset_sha256']
    cfg=read(D/'config.json')
    assert cfg['service']==SERVICE and cfg['profile']=='tuojing' and cfg['modes']==MODES and cfg['nut']==GRIP
    assert cfg['layout_sequence']==list(SEEDS) and cfg['common']==COMMON
    scenes=read(D/'checks'/f'scenes-{HOST}.json')
    assert set(scenes)==set(cfg['scenes'])
    for k,v in scenes.items():
        assert v['pose']==cfg['scenes'][k]['pose'] and v.get('offset',v.get('layout'))==cfg['scenes'][k]['layout'],k
    return scenes
