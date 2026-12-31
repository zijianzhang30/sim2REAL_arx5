"""Pin the original policy and launcher, apply a carried-object geometry fix."""
from pathlib import Path
import hashlib,sys,os,runpy
sys.path.insert(0,str(Path(__file__).resolve().parent))
from mesh_payload import install
import eval_profile as repair_profile
sys.modules['evoprofile']=repair_profile
task=sys.argv[sys.argv.index('--task')+1]
runner=Path(os.environ['PYRUALEAN_JOB_ROOT'])/'tools/llm4robot/run_pyrualean_r5.py'
expected={'L1-04':'f2984c801203340b3a0dd57c6def22dca516f503f409fbd57f6c3508e19508b7',
          'L3-02':'1d149e87d77fc83c934dfea56d61a51abe0375400deed88b6572ab60aefdf42d'}
assert task in ('L3-02','L3-03')
assert hashlib.sha256(runner.read_bytes()).hexdigest()==expected['L3-02']
if task=='L3-02':install(task,Path(sys.argv[sys.argv.index('--output')+1]))
else:
    from bootstrap_support import install as support
    support()
sys.path.insert(0,str(runner.parent))
runpy.run_path(str(runner),run_name='__main__')
