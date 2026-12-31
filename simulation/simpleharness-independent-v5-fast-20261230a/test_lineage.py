"""Simulate all generations without a GPU, network request or production result."""
import unittest, tempfile, sys, types,json,hashlib
from pathlib import Path
from unittest.mock import patch
from collections import Counter
def rd(f):return json.loads(f.read_bytes())
def dump(f,x):f.write_text(json.dumps(x))
def sh(b):return hashlib.sha256(b).hexdigest()
cfg=rd(Path(__file__).with_name('config.json'))
class Lineage(unittest.TestCase):
 def run_plan(self,t,test):
  with tempfile.TemporaryDirectory()as d:
   root=Path(d)
   for k in ('tasks','plans','results','decisions','aliases'):(root/k).mkdir()
   n=t[-1];anchor='root'+n;K=cfg['strategies']
   seeds=cfg['learning']+cfg['validation']+cfg['layout_sequence']
   rows={t+'-'+str(s):dict(task=t,seed=s)for s in seeds}
   def profile(stage,parent,gen):
    return dict(key=stage,task=t,arm='J',version=gen,worker='w',prompt=stage,parent=parent)
   versions={anchor:profile(anchor,None,0)}
   stub=types.ModuleType('protocol')
   stub.__dict__.update(D=root,BY=rows,CFG=cfg,sha=sh,version=versions.get,read=rd,put=dump,result_path=lambda i:root/'results'/(i+'.json'))
   h=types.ModuleType('ladder_test')
   with patch.dict(sys.modules,{'protocol':stub}):
    exec(Path(__file__).with_name('ladder.py').read_text(),vars(h))
   for i in range(40):
    z=h.advance(t)
    if z['state']=='complete':break
    for f in (root/'plans').glob('*.json'):
     if f.stem in versions:continue
     a=rd(f);g=a['round'];k=a['strategy'];prior=a['parent']
     self.assertTrue(prior==anchor or prior.startswith(k))
     self.assertEqual(a['parent_key'],versions[prior]['key'])
     for u in a['trials']:
      record=rd(stub.result_path(u))
      self.assertEqual(record['phase'],'dev'+str(g));self.assertEqual(record['key'],a['parent_key'])
     v=profile(f.stem,a['parent_key'],g)
     if test=='none':v.update(key=versions[prior]['key'],prompt=versions[prior]['prompt'])
     versions[f.stem]=dict(v,strategy=k,changed=[] if test=='none'else ['procedure' if k in ('adaptive','joint') else k])
    for f in (root/'tasks').glob('*.json'):
     if stub.result_path(f.stem).exists():continue
     a=rd(f);s=a['stage'];v=versions[s];phase=a['phase']
     score=0
     if test=='mix':
      if phase=='val':
       if s.startswith('procedure'):score=4
       if s.startswith('physical'):score=1
       if s.startswith('code'):score=1
       if s.startswith('adaptive'):score=[0,2,1,4][v['version']]
      if phase=='paired'and s.startswith('physical'):score=2
     if test=='perfect':score=4
     dump(stub.result_path(f.stem),dict(a,metric=cfg['score'],key=v['key'],prompt=v['prompt'],worker='w',calls=1,turns=1,physical_completion=(a['seed']-73000)<score,status='verified',run=f.stem))
   self.assertEqual(len(list((root/'plans').glob('*.json'))),18)
   self.assertEqual(z['state'],'complete')
   for k,w in z['branches'].items():
    self.assertEqual(w['count'],15);self.assertEqual(w['generation'],3)
    if test=='mix':
     expected={'procedure':['procedure1-'+n]*3,'physical':['physical1-'+n]*3,
               'adaptive':['adaptive1-'+n,'adaptive1-'+n,'adaptive3-'+n]}.get(k,[anchor]*3)
     self.assertEqual(w['history'],expected)
    else:self.assertEqual(w['history'],[anchor]*3)
   self.assertEqual(h.advance(t),z)
   with self.assertRaises(AssertionError):h.ancestry(t,'procedure',3,'physical2-'+n)
 def test_both(self):
  for t in cfg['tasks']:
   for scenario in ('mix','none','perfect'):self.run_plan(t,scenario)
if __name__=='__main__':unittest.main()
