import os,sys,tempfile,json
from pathlib import Path
from types import SimpleNamespace as NS
base=Path.cwd().parent
ref=base/'llm4robot-continual-20261206'
os.environ.update(PYRUALEAN_JOB_ROOT=str(Path.cwd()),R5_REFERENCE=str(ref))
sys.path[:0]=[str(Path.cwd()/'tools/llm4robot'),str(base/'PhysLadder/src')]
from run_pyrualean_r5 import original_config
from placement import aligned
from robot_tasks.registry import resolve_task
from evoprofile import *
allcases={}
for t in TASKS:
    seen=set()
    for seed in SEEDS:
        os.environ.update(flags('C',t,seed),PYRUALEAN_SEED=str(seed))
        with aligned(resolve_task,t,seed) as selected:
            st,c=original_config(selected,NS(task=t,seed=seed,layout='baseline',native_wall_s=0))
            record=selected.verify(c)
            assert record['pose'] not in seen
            seen.add(record['pose'])
            allcases[f'{t}-{seed}']=record
    print(t,len(seen),'distinct, verified resets')
Path(sys.argv[1]).write_text(json.dumps(allcases,sort_keys=True,indent=2))
