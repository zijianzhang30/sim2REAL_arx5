"""Require the server's priority response before any model turn."""
import json,os,time
def env():
 e=dict(os.environ)
 for k in ('ALL_PROXY','all_proxy'):e.pop(k,None)
 for k in ('HTTP_PROXY','HTTPS_PROXY'):e[k]=e[k.lower()]='http://127.0.0.1:17890'
 e['NO_PROXY']=e['no_proxy']='localhost,127.0.0.1'
 return e
def evidence(d,reply,host,service):
 if reply.get('serviceTier')!='priority' or service['service_tier']!='priority' or reply.get('model')!=service['model']:
  raise RuntimeError('Fast tier mismatch')
 with (d/'fast-threads.jsonl').open('a') as out:
  print(json.dumps(dict(time=time.time(),tier=reply['serviceTier'],model=reply['model'],host=host)),file=out)
def verify_service(d,service,host):
 assert service['service_tier']=='priority' and json.loads((d/'service.json').read_bytes())==service,'tier mismatch'
 rows=[json.loads(s) for s in (d/'fast-threads.jsonl').read_text().splitlines()]
 assert rows and all(r['tier']=='priority' and r['host']==host and r['model']==service['model'] for r in rows),'Fast tier mismatch'
