"""Transfer immutable results once and keep active simulation slots reserved until released."""
from protocol import *
import fcntl,shutil
from contextlib import contextmanager
OLD=D.parent/'simpleharness-independent-v5-20261230a'
ORIGINAL='2a14fe196ea1d852edfa9c989edf872ec3f74af6bb7b1663f9c66c06d2006ed1'
FIRST=Path(read(OLD/'live')['old'])
PREV=dict(SERVICE, service_tier='ultrafast')
@contextmanager
def locked_old():
 with open(OLD/'pool.lock','r') as lock:
  fcntl.flock(lock,fcntl.LOCK_SH)
  assert read(OLD/'STOP')['successor']==D.name
  yield
def copy(f,d):
 if d.exists():assert d.read_bytes()==f.read_bytes(),d
 else:shutil.copyfile(f,d)
def historical_service(src,h):
 assert read(src/'service.json')==PREV
 accounts=(src/'account-check.jsonl').read_text().splitlines()
 assert accounts and all(json.loads(z)==dict(profile='tuojing',verified=True) for z in accounts)
 threads=[json.loads(s) for s in (src/'ultra-threads.jsonl').read_text().splitlines()]
 assert threads and all(a['tier']=='ultrafast' and a['host']==h and a['model']==PREV['model'] for a in threads)
def install():
 assert not (D/'live').exists()
 assert read(OLD/'live')['frozen']==sha((OLD/'frozen.sha256').read_bytes())==ORIGINAL
 assert SPEC==read(OLD/'manifest.json') and dict(CFG,service=PREV)==read(OLD/'config.json')
 subprocess.run(['sha256sum','--quiet','-c','frozen.sha256'],cwd=OLD,check=True)
 verify()
 changes={'episode.py','protocol.py','schedule.py','learn.py','worker.py','migrate.py','tier.py','frozen_config.py','config.json'}
 for l in (OLD/'frozen.sha256').read_text().splitlines():
  h,n=l.split()
  if n not in changes:assert sha((D/n).read_bytes())==h,n
 with locked_old():
  assert not list((OLD/'awaiting').glob('*.json')) and not list((OLD/'claims').glob('learn-*.json'))
  for k in ['evolution','versions','plans','tasks','aliases','decisions']:
   for f in (OLD/k).glob('*.json'):copy(f,D/k/f.name)
  for f in (OLD/'inherited').glob('*.json'):
   if (OLD/'versions'/f.name).exists():copy(f,D/'inherited'/f.name)
  for f in (OLD/'claims').glob('*.json'):
   assert (D/'tasks'/f.name).exists()
   put(D/'awaiting'/f.name,dict(id=f.stem,old=str(OLD/'results'/f.name)))
  completed=[f.stem for f in (OLD/'results').glob('*.json')]
  for f in (OLD/'review').glob('*.json'):
   put(D/'review'/f.name,dict(id=f.stem,source=str(f)))
 for f in (D/'versions').glob('*.json'):
  v=version(f.stem);checked(v)
  if v['source']=='learner':
   assert v['account']=='tuojing' and v['service']==PREV
   origin=FIRST if (OLD/'inherited'/f.name).exists() else OLD
   src=origin/'training'/f.stem
   # Replayed generations used the publishing host for v.host. Verify the
   # original response hash and the original inference host in that case.
   attempt=src/v['trial']
   hosts={json.loads(line)['host'] for line in (attempt/'ultra-threads.jsonl').read_text().splitlines()}
   assert len(hosts)==1 and hosts<={7803,17459}
   model_host,=hosts
   if model_host!=v['host']:
    assert origin==FIRST
    proof=read(origin/'learner-fix-01'/f.name)
    assert proof['recovered']==v['trial'] and proof['digest']==sha((attempt/'response.txt').read_bytes())
    assert proof['original']==read(src/'inputs.json')
    put(D/'inherited'/('replayed-'+f.name),dict(stage=f.stem,inference=model_host,published=v['host'],digest=proof['digest']))
   historical_service(attempt,model_host)
   dest=D/'training'/f.stem
   if not dest.exists():dest.symlink_to(src,target_is_directory=True)
   assert dest.resolve()==src.resolve()
 for i in completed:
  if not result_path(i).exists():transfer(i)
  assert read(result_path(i))==read(OLD/'results'/(i+'.json'))
  (D/'awaiting'/(i+'.json')).unlink(missing_ok=True)
 assert len({read(p)['run'] for p in (D/'results').glob('*.json')})==len(completed)
def transfer(i):
 f=OLD/'results'/(i+'.json');r=read(f);x=case(i);v=version(x['stage'])
 assert all(r[k]==value for k,value in x.items()) and r['status']=='verified' and r['metric']==CFG['score']
 assert r['id']==i and all(r[k]==v[k] for k in ('key','prompt','worker'))
 n=Path(r['native_dir']);src=OLD/'runs'/r['run']
 if not src.is_dir():src=FIRST/'runs'/r['run']
 assert n.name==r['run'] and read(src/'verified.json')==r
 assert read(n/'effective_config.json')['runtime']['seed']==x['seed']
 assert r['digest']==sha((n/'result.json').read_bytes())
 gen=read(n/'generation.json')
 assert (gen['guide_sha256'],gen['worker_sha256'])==(r['prompt'],r['worker'])
 if r.get('origin')=='prior_development':
  assert i.startswith('d1-3-') and r['health']['all_samples_supported']
 else:
  assert r['account']=='tuojing' and r['service']==PREV and r['health']['samples']>0
  assert r['pose']==x['old_pose'] and r['version_digest']==sha((D/'versions'/(x['stage']+'.json')).read_bytes())
  historical_service(src,r['host'])
  if x['task']=='L3-02':
   assert r['mesh_collision']['revision']=='payload_mesh_v1' and gen['contact_sha256']==GRIP['asset_sha256']
  else:assert r['support_protocol']=='book_support_v1'
 h=hashlib.sha256()
 with (n/'episode.jsonl').open('rb') as hist:
  for b in iter(lambda:hist.read(1024*1024),b''):h.update(b)
 assert r['episode_sha256']==h.hexdigest()
 if x['phase'].startswith('dev'):assert (src/'turns.jsonl').is_file() and len(list(src.glob('view-*.png')))>=3
 dest=D/'runs'/r['run']
 if not dest.exists():dest.symlink_to(src,target_is_directory=True)
 assert dest.resolve()==src.resolve()
 put(D/'audit'/(i+'.json'),dict(original=str(f),receipt_sha256=sha(f.read_bytes()),digest=r['digest'],trace=r['episode_sha256'],service=r.get('service'),time=time.time()))
 put(result_path(i),r)
def collect():
 with locked_old():
  assert (OLD/'STOP').is_file()
  for f in list((D/'awaiting').glob('*.json')):
   i=f.stem
   if (OLD/'results'/f.name).exists():
    if not result_path(i).exists():transfer(i)
    f.rename(D/'inherited'/('done-'+f.name))
   elif not (OLD/'claims'/f.name).exists():
    if (OLD/'review'/f.name).exists():
     put(D/'review'/f.name,dict(id=i,source=str(OLD/'review'/f.name)))
    else:assert (OLD/'retries'/f.name).exists()
    f.rename(D/'inherited'/('retry-'+f.name))
def reserved_old():
 with locked_old():
  rows=[read(f)for f in (OLD/'claims').glob('*.json')]
  return {x['gpu']for x in rows if x['host']==HOST and x['gpu']is not None}
if __name__=='__main__':
 install()
 collect()
 print('verified',len(list((D/'results').glob('*.json'))),'draining',len(list((D/'awaiting').glob('*.json'))))
