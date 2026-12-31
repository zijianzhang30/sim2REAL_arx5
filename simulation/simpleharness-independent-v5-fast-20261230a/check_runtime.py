"""Resolve actual layouts with the frozen runtime. No GPU or model invocation."""
from protocol import *
import tempfile
sys.modules['evoprofile']=eval_profile
os.environ.update(R5_REFERENCE=str(D.parent/'llm4robot-continual-20261206'),PYRUALEAN_JOB_ROOT=str(CLIENT))
sys.path[:0]=[str(CLIENT/'tools/llm4robot'),str(D.parent/'PhysLadder/src')]
from run_pyrualean_r5 import development_reset,digest,poses,initial_layout
from robot_tasks.registry import resolve_task
from robot_tasks.tasks.bench import delivered_scene
import mesh_payload,bootstrap_support
assert mesh_payload.sha(delivered_scene.__file__)==mesh_payload.BASE_SHA
assert bootstrap_support.install().SUPPORT_PROTOCOL=='book_support_v1'
visited=set()
for i,x in BY.items():
    t=x['task']
    if (t,x['seed']) in visited:continue
    os.environ.update(flags(x,'baseline'),PYRUALEAN_SEED=str(x['seed']))
    with tempfile.TemporaryDirectory() as dest,development_reset(resolve_task,t,Path(dest)) as (resolve,contact):
        st,c=resolve(t,depth=True)
        raw=st.factory.prepare_config(c).raw['task']
        assert digest(poses(initial_layout.scene_record(raw)))==x['old_pose'],i
        if t=='L3-02':
            layer=initial_layout.layout(raw)
            assert layer['sha256']==x['layout'] and layer['nut_start']['engagement_m']==.0015 and contact=='grip_v1'
        else:assert raw['stacked_book_offset_x_m']==x['layout'] and contact=='stock'
        visited.add((t,x['seed']))
assert len(visited)==22
print('22 unique task-layout pairs validated',HOST)
