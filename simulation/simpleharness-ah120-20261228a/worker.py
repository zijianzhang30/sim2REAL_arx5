from common import *
from single_trial import SinglePlanner, trials, OUT
from simpleharness.adapters.llm4robot import policy
from simpleharness.core.episode import COMMON as PREFIX
from simpleharness.core.skills import load_skill
from score_physical_completion import score_file
from threading import Event
from PIL import Image
import types,io
cli=CLIENT.parent/'pyrua_lean/deps/codex-0.171.0/node_modules/.bin/codex'
assert cli.is_file()
def prompt_for(skill):
    guide=PREFIX+policy.r5.r5_ablation.guide('I',policy.r5.BASE_PROMPT)+policy.EXTRA
    guide=guide.replace('60 motion','120 motion').replace('900 seconds','4800 seconds')
    return skill.prompt(guide) if skill else guide
class Guard(SinglePlanner):
    def __init__(self,p,path):
        trials.FastPlanner.__init__(self,p,path)
        self.directory=path
        require(self.model==SERVICE['model'] and self.effort=='high','unexpected model')
    def __call__(self,snapshot,cancel,deadline):
        # Save precisely the public overview frames, never the native hidden state.
        if self.directory.name.startswith(('L1-','L2-')) and snapshot[1]:
            obs=json.loads(snapshot[0]); order=obs['camera_order']
            if 'overview' in order and order.index('overview')<len(snapshot[1]):
                img=Image.open(io.BytesIO(snapshot[1][order.index('overview')]))
                img.thumbnail((640,480))
                img.save(self.directory/('view-%03d.png'%obs['turn']))
        yield from super().__call__(snapshot,cancel,deadline)
def gate(d):
    require(read(d/'service.json')==SERVICE,'tier mismatch')
    log=(d/'account-check.jsonl').read_text().splitlines()
    require(log and all(json.loads(x)==dict(profile='tuojing',verified=True) for x in log),'account mismatch')
def local_batch(port):
    assert port in (7803,17459)
    for k in tuple(os.environ):
        if k.startswith('R5_'):del os.environ[k]
    os.environ.update(trials.SETTINGS,R5_KNOWN_HOSTS='/dev/null')
    root=CLIENT.resolve()
    src=root/'runs/llm4robot8-20261218'
    sys.path.insert(0,str(src))
    f=src/'batch.py'
    assert sha(f.read_bytes())=='14a7e1273ff1578b427a2aa8185b2a092f8ab5cd61ce15bc694ddc8a1de400f9'
    # The controller and simulator are on the same node. Use local pipes for the frozen trial loop.
    code=f.read_text()
    start=code.index("host_config =")
    end=code.index("tasks = [",start)
    code=code[:start]+"base = "+repr(str(root))+"\nssh=['bash','-c']\n"+code[end:]
    b=types.ModuleType('batch')
    b.__file__=str(f)
    exec(compile(code,str(f),'exec'),b.__dict__)
    b.root=D/'runs'
    b.planner=lambda d,model,guide:trials.CodexPlanner(guide,d/'workspace',model,client_env(),binary=str(cli),effort='high')
    return b
def probe(host):
    folder=D/'checks'/('probe-'+str(host)+'-'+str(int(time.time())))
    folder.mkdir()
    b=local_batch(host)
    p=Guard(b.planner(folder,SERVICE['model'],'Do not use any tools. Reply with OK only.'),folder)
    try:
        r=''.join(p(('Confirm.',[]),Event(),time.monotonic()+85)).strip()
        gate(folder)
        assert r=='OK' and SERVICE==dict(model='gpt-6.2-sol',reasoning_effort='high',service_tier='priority')
        receipt=dict(host=host,account='tuojing',received=read(folder/'service.json'),time=time.time(),folder=str(folder.name))
        put(D/'checks'/('ready-'+str(host)+'.json'),receipt)
        print(receipt)
    finally:p.close()
def check():
    scenes=verify()
    b=local_batch(HOST)
    worker=sha(policy.program().encode())
    assert worker=='b41bffcb9c477720b82ba69ea40926f39f528b190e2d6fa50df7371f32cdc9cc'
    rows=[]
    for t in TASKS:
        for g in MODES:
            skill=load_skill(t,MODES[g])
            guide=prompt_for(skill)
            digest=sha(guide.encode())
            names=['## Procedure','## Physical Knowledge','## Recovery','### Python Helpers']
            want=dict(A=[],B=[0],C=[0,1],D=[0,1,2],E=[0,1,2,3],F=[1],G=[2],H=[3])
            found=[i for i,n in enumerate(names) if '\n'+n+'\n' in guide]
            assert found==want[g],(t,g,found)
            script=skill.worker_program(policy.program()) if skill else policy.program()
            compile(script,'worker','exec')
            assert (sha(script.encode())!=worker)==(g in 'EH')
            rows.append(dict(task=t,group=g,prompt=digest,worker=sha(script.encode()),mode=MODES[g]))
        part=rows[-8:]
        assert len(set(x['prompt'] for x in part))==8
        assert part[4]['worker']==part[7]['worker']
    for x in plan():
        os.environ.update(config_for(x))
        import evoprofile
        evoprofile.check_case(x['task'],x['seed'])
        assert evoprofile.skill_for(x['task'],x['mode'])==load_skill(x['task'],x['mode'])
    put(D/'checks'/f'prompts-{HOST}.json',rows)
    print('verified',HOST,len(scenes),'layouts',len(plan()),'cases')
if __name__=='__main__':
    if sys.argv[2]=='check':check()
    if sys.argv[2]=='probe':probe(HOST)
