from pathlib import Path
import hashlib, os, json, time, sys, subprocess
from frozen_config import SERVICE,GRIP,COMMON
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
def client_env():
    env=dict(os.environ)
    for name in ('HTTP_PROXY','HTTPS_PROXY'):
        env[name]=env[name.lower()]='http://127.0.0.1:28338'
    env['NO_PROXY']=env['no_proxy']='localhost,127.0.0.1'
    return env
def verify():
    subprocess.run(['sha256sum','--quiet','-c','frozen.sha256'],cwd=D,check=True)
    assert sha((CLIENT/'source.sha256').read_bytes())=='da0812e70e6073327174ee046b51558ddafadfb95f9490d7410e459a01f412e9'
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=CLIENT,check=True)
    assert sha((CLIENT/'simpleharness/adapters/llm4robot/assets/r5_grip_v1.usda').read_bytes())==GRIP['asset_sha256']
    cfg=read(D/'config.json')
    assert cfg['service']==SERVICE and cfg['profile']=='tuojing' and cfg['nut']==GRIP and cfg['common']==COMMON
    assert sha((D/'mesh_payload.py').read_bytes())=='175f5fd17a6ace147603d51ff2fb66a4f7e02487beeca4d4a101bb39a09e4129'
    return True
