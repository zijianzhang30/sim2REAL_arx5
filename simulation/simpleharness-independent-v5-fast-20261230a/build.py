"""Make the Fast continuation from the previous sealed sources. Do not change the old queue."""
from pathlib import Path as P
import json,hashlib
old=P('../simpleharness-independent-v5-20261230a')
if not old.is_dir():old=P('../independent5/frozen')
sha=lambda b:hashlib.sha256(b).hexdigest()
assert not P('live').exists() and sha((old/'frozen.sha256').read_bytes())=='2a14fe196ea1d852edfa9c989edf872ec3f74af6bb7b1663f9c66c06d2006ed1'
for s in (old/'frozen.sha256').read_text().splitlines():
 h,f=s.split()
 b=(old/f).read_bytes()
 assert h==sha(b),f
 if f not in ('migrate.py','tier.py'):P(f).write_bytes(b)
def edit(f,a,b):
 s=P(f).read_text()
 assert a in s, (f,a)
 P(f).write_text(s.replace(a,b))
edit('config.json','"ultrafast"','"priority"')
edit('frozen_config.py',"'ultrafast'","'priority'")
for f in ('protocol.py','episode.py'):edit(f,'ind5-','ind5f-')
for f in ('episode.py','schedule.py','learn.py'):edit(f,'ultra-threads.jsonl','fast-threads.jsonl')
edit('schedule.py',"'ultra fast mismatch'","'fast tier mismatch'")
edit('worker.py',"'ultrafast'","'priority'")
q=P('worker.py')
s=q.read_text().split('\nimport tier\n')[0]
s=s.replace('class Guard(SinglePlanner):','''from tier import env as client_env, evidence, verify_service
class Guard(SinglePlanner):
    def _rpc(self,method,params):
        reply=super()._rpc(method,params)
        if method=='thread/start':evidence(self.directory,reply,HOST,SERVICE)
        return reply''')
s=s.replace("    require(read(d/'service.json')==SERVICE,'tier mismatch')","    verify_service(d,SERVICE,HOST)")
q.write_text(s+'''
if __name__=='__main__':
    assert sys.argv[2]=='probe'
    verify()
    probe(HOST)
''')
for k in ('audit','logs','evolution','tickets','plans','results','tasks','review','inherited','decisions','aliases','runs','checks','versions','training','retries','claims','awaiting'):
 P(k).mkdir(exist_ok=True)
for h in (7803,17459):
 f=P('checks/scenes-'+str(h)+'.json')
 b=(old/f).read_bytes()
 assert json.loads(b)==json.loads(P('manifest.json').read_bytes())['scenes']
 f.write_bytes(b)
P('pool.lock').touch()
