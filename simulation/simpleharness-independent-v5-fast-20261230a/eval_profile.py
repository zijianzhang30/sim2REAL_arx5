"""Only the archived skill and worker selected for a registered evaluation are available."""
from pathlib import Path
import os,json,hashlib
import proc_profile,multi_profile
from frozen_config import COMMON,SEEDS,TASKS,MODES
D=Path(__file__).resolve().parent
def check_case(task,seed):
    g=os.environ['R5_EVOLVE_ARM']
    assert task in TASKS and seed in SEEDS and g in ('B','F','G','H','S','J')
    assert all(os.environ[k]==v for k,v in COMMON.items())
    assert os.environ['SH_SKILL_MODE']==MODES['E' if g in 'SJ' else g]
    (proc_profile if g=='B' else multi_profile).check_case(task,seed)
def skill_for(task,mode=None,key=None):
    g=os.environ['R5_EVOLVE_ARM']
    actual=MODES['E' if g in 'SJ' else g]
    assert mode in (None,actual) and task in TASKS
    return (proc_profile if g=='B' else multi_profile).skill_for(task,actual,key)
