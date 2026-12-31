import subprocess,hashlib,time,json,datetime,sys,os,shutil
from pathlib import Path
expected="c5f1cf2f8eb0be57e0f4c2f9e054a73fd323e4aa0fa46ce479faec89e10a5428"
binary=str(Path.cwd().parent/'pyrua_lean/deps/codex-0.171.0/node_modules/.bin/codex')
if not binary:print("Codex CLI unavailable");sys.exit(0)
p=subprocess.Popen([binary,"app-server","-c","mcp_servers={}","-c","project_doc_max_bytes=0"],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
def query(idx,name,params):
 msg={'method':name,'params':params}
 if idx:msg['id']=idx
 print(json.dumps(msg),file=p.stdin,flush=True)
 if not idx:return
 for line in p.stdout:
  r=json.loads(line)
  if r.get('id')!=idx:continue
  if r.get('error'):
   print(name,'error',r['error'].get('code'),[k for k in ['timeout','timed out','connection','status','auth','login','unauthorized','403','401','dns','expired','refresh','rate limit','network','backend','invalid','token','request','send','blocked','error'] if k in str(r['error']).lower()])
   sys.exit(2)
  return r['result']
 raise RuntimeError('app-server disconnected')
def fmt(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat(timespec='seconds') if t else None
try:
 query(1,'initialize',{'clientInfo':{'name':'simpleharness','title':'Experiment allowance','version':'1.0'}})
 query(None,'initialized',{})
 acct=query(2,'account/read',{'refreshToken':False}).get('account') or {}
 if not acct.get('email') or hashlib.sha256(acct['email'].strip().casefold().encode()).hexdigest()!=expected:
  print('no matching login');sys.exit(0)
 print('verified tuojing',flush=True)
 limits=query(3,'account/rateLimits/read',{})
 print(fmt(time.time()),'allowed',limits.get('ordinaryUsageAllowed'))
 for k,v in {'default':limits.get('rateLimits'),**(limits.get('rateLimitsByLimitId') or {})}.items():
  if not v: continue
  print(k,v.get('limitId'),v.get('planType'),v.get('rateLimitReachedType'))
  for name in ('primary','secondary'):
   a=v.get(name)
   if a:print(name,a.get('usedPercent'),'used',a.get('windowDurationMins'),'minutes','reset',fmt(a.get('resetsAt')))
  if v.get('credits'):print('credits',{k:v['credits'].get(k) for k in ('hasCredits','unlimited','balance')})
finally:
 p.terminate()
 try:p.wait(timeout=3)
 except subprocess.TimeoutExpired:p.kill()
