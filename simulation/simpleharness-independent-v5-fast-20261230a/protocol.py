from worker import *
from frozen_config import TASKS,SEEDS
import eval_profile,numeric,re,math
CFG=read(D/'config.json')
SPEC=read(D/'manifest.json')
BY=SPEC['rows']
def case(i):return read(D/'tasks'/(i+'.json'))
def result_path(i):return D/'results'/(i+'.json')
def task_of(s):return 'L3-0'+s[-1]
def flags(x,key):
    nut=x['task']=='L3-02'
    return dict(COMMON,R5_DEV_SEED=str(x['seed']),R5_CONTACT_PROFILE='grip_v1' if nut else 'stock',R5_NUT_START='one_turn' if nut else 'original',SH_SKILL_MODE=x['mode'],R5_PROC_ID=key,R5_EVOLVE_ARM=x['group'],R5_OVERVIEW=str(CLIENT/'runs/r5-precision-20261218/overview_v2.json'))
def signature(skill):return sha(prompt_for(skill).encode()),sha(skill.worker_program(policy.program()).encode())
def version(s):
 f=D/'versions'/(s+'.json')
 if not f.is_file():return None
 v=read(f);t=task_of(s)
 assert v['task']==t and v['stage']==s and v['arm']==BY[t+'-73004']['group']
 if s in SPEC['roots']:assert v==SPEC['roots'][s]
 else:
  job=read(D/'plans'/(s+'.json'))
  assert v['parent']==job['parent_key'] and v['sources']==job['sources'] and v['strategy']==job['strategy']
 raw=(D/'evolution'/(v['key']+'.json')).read_bytes()
 assert sha(raw)==v['key']
 return v
def checked(v):
 t=v['task'];a=BY[t+'-73004']
 os.environ.update(flags(a,v['key']))
 eval_profile.check_case(t,73004)
 sk=eval_profile.skill_for(t,'executable',v['key'])
 assert signature(sk)==(v['prompt'],v['worker']),('unexpected injection',v['stage'],signature(sk))
 compile(sk.worker_program(policy.program()),'worker','exec')
 numeric.verify(t,sk)
 return sk
def native(a):return CLIENT/'runs/eval'/a['run']
def ticket(x,gpu,n):
 v=version(x['stage']);tag=f"ind5f-{x['id']}-n{n}"
 return dict(x,key=v['key'],prompt=v['prompt'],worker=v['worker'],host=HOST,gpu=gpu,attempt=n,tag=tag,run=x['task']+'_'+tag,start=time.time())

def audit_native(p,t,s,gen,score):
 import physical_v2 as v2
 assert score['metric']==CFG['score'] and read(p/'manifest.json')['seed']==s
 assert (gen['policy_turns'],gen['max_decisions'],gen['policy_budget_s'])==(40,120,4800)
 assert gen['core_sha256']=='ba6a0d0f7f390a19a9e942cfa4ec059a3810dd766dd70aeb56d1e57bae158bc5'
 assert gen['adapter_sha256']=='7ad3b53c4036f6dfdafb6a1a4aeafd671c52da7bc4907e8a8bc0aeacc1fdfe01'
 assert read(p/'asset_source.lock.json')['commit']=='74386441845f12af4da203843b6400951d6c5530'
 args=read(p/'scene.json')['household']
 p0=args['parameters']
 meta={};gap=0;peak=0.;lost=0;prev=None;n=0
 if t=='L3-03':
  sys.path.insert(0,str(D.parent/'PhysLadder/src'))
  from robot_tasks.video_delivery import scenes
  sc=scenes()['L3-03']
  dx=SPEC['scenes'][f'{t}-{s}']['offset']
  target=[[i+dx,j] for i,j in sc['target_vertices_world']]
  u,v,w,z=target
  cx,cy=[sum(axis)*.25 for axis in zip(*target)]
  phi=math.atan2(v[1]-u[1],v[0]-u[0]);co,si=math.cos(phi),math.sin(phi)
  W,H=math.dist(u,v)/2,math.dist(u,z)/2
  assert abs(sc['start_centre_xy'][0]+dx-p0['start_centre_xy'][0])<1e-8
 for tick,sec,m in v2.trajectory(p/'episode.jsonl',meta):
  c,o=m['criteria'],m['objects'];n+=1
  names=('anchor','nut') if t=='L3-02' else ('lower_book','upper_book')
  for k in names:
   v2.axes(o[k]['pose'])
   assert all(math.isfinite(x) for pt in o[k]['corners'] for x in pt)
  if t=='L3-03':
   support=o['lower_book']['bench_force_n']>.005
   assert c['lower_book_table_supported']==support
   lost+=int(not support)
   for k in names:
    pts=[(x-cx,y-cy)for x,y,_ in o[k]['corners']]
    dist=min(W-max(abs(i*co+j*si)for i,j in pts),H-max(abs(j*co-i*si)for i,j in pts))
    peak=max(peak,abs(dist-c['footprint_boundary_margin_m'][k]))
    assert (dist>=-1e-9)==(c['footprint_boundary_margin_m'][k]>=-1e-9)
  else:
   b,a=o['anchor'],o['nut']
   assert (min(a['fingers'][p0['nut_arm']])>.005)==c['nut_held']
   assert (min(b['fingers'][p0['body_arm']])>.005)==c['body_held']
   axis=v2.axes(b['pose'])[2]
   clearance=min(v2.dot([x-y for x,y in zip(pt,b['pose'][:3])],axis) for pt in a['corners'])-p0['shaft_tip_z']
   peak=max(peak,abs(clearance-c['tip_clearance_m']))
 assert n>0 and meta['episode_sha256']==score['episode_sha256'] and peak<1e-6,(n,peak)
 return dict(samples=n,max_geometry_error_m=peak,lost_support_samples=lost,asset_lock=sha((p/'asset_source.lock.json').read_bytes()),scene=sha(json.dumps(args['initial_poses'],sort_keys=True).encode()))
