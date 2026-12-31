import os,sys,tempfile,json
from pathlib import Path
base=Path.cwd().parent
ref=base/'llm4robot-continual-20261206'
os.environ.update(PYRUALEAN_JOB_ROOT=str(Path.cwd()),R5_REFERENCE=str(ref),SH_SKILL_MODE='procedure',SH_HARNESS='shared-v1')
sys.path[:0]=[str(Path.cwd()/'tools/llm4robot'),str(base/'PhysLadder/src')]
from run_pyrualean_r5 import development_reset,digest,poses,initial_layout
from robot_tasks.registry import resolve_task
from evoprofile import *
allcases={}
for t in TASKS:
    seen=set()
    for seed in SEEDS:
        os.environ.update(flags('C',t,seed),PYRUALEAN_SEED=str(seed))
        with tempfile.TemporaryDirectory() as out,development_reset(resolve_task,t,Path(out)) as (resolve,contact):
            st,c=resolve(t,depth=True)
            c=st.factory.prepare_config(c)
            raw=c.raw['task']
            scene=initial_layout.scene_record(raw)
            ph=digest(poses(scene))
            assert ph not in seen
            seen.add(ph)
            row=dict(pose=ph,profile=contact)
            if t=='L3-02':
                layer=initial_layout.layout(raw)
                assert layer['nut_start']['engagement_m']==.0015
                row.update(layout=layer['sha256'],name=layer['name'])
            else:
                row['offset']=raw['stacked_book_offset_x_m']
            allcases[t+'-'+str(seed)]=row
    print(t,len(seen))
Path(sys.argv[1]).write_text(json.dumps(allcases,sort_keys=True,indent=2))
