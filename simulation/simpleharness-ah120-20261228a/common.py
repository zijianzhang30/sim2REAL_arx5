from pathlib import Path
import hashlib, os, json, time, sys, subprocess
from evoprofile import flags,MODES,SEEDS,SERVICE,TASKS,COMMON
D=Path(__file__).resolve().parent
HOST=int(sys.argv[1])
SLOTS={7803:8,17459:4}[HOST]
os.environ['AH_HOST']=str(HOST)
CLIENT=D.parent/f'simpleharness-biforge-ah120-20261228a-{HOST}'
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
        for j in range(8):
            for k,t in enumerate(TASKS):
                # Each group on each task. Each server sees all tasks and modes.
                g='ABCDEFGH'[(j+3*i+3*k)%8]
                h=17459 if k==(j+i)%3 else 7803
                rows.append(dict(id=f'{g.lower()}-{k+1}-{s}',task=t,seed=s,group=g,mode=MODES[g],host=h))
    assert len(rows)==len({x['id'] for x in rows})==len({(x['seed'],x['group'],x['task']) for x in rows})==120
    return rows
def client_env():
    env=dict(os.environ)
    for name in ('HTTP_PROXY','HTTPS_PROXY'):
        env[name]=env[name.lower()]='http://127.0.0.1:28332'
    env['NO_PROXY']=env['no_proxy']='localhost,127.0.0.1'
    return env
def config_for(x):
    return dict(flags(x['group'],x['task'],x['seed']),R5_OVERVIEW=str(CLIENT/'runs/r5-precision-20261218/overview_v2.json'))
def verify():
    assert sha((CLIENT/'source.sha256').read_bytes())==sha((D/'source.sha256').read_bytes())
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=CLIENT,check=True)
    cfg=read(D/'config.json')
    assert cfg['service']==SERVICE and cfg['profile']=='tuojing' and cfg['modes']==MODES
    assert cfg['layout_sequence']==list(SEEDS) and cfg['common']==COMMON and cfg['tasks']==list(TASKS)
    scenes=read(D/'checks'/f'scenes-{HOST}.json')
    assert scenes==cfg['scenes']==read(CLIENT/'ah_scenes.json')
    assert len(scenes)==15
    return scenes
