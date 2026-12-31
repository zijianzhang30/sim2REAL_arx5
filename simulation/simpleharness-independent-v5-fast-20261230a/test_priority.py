import json,unittest,tempfile
from pathlib import Path
from tier import verify_service,evidence
class Confirmation(unittest.TestCase):
 def test_tier(self):
  s=dict(service_tier='priority',model='gpt-6.2-sol',reasoning_effort='high')
  with tempfile.TemporaryDirectory() as folder:
   d=Path(folder)
   (d/'service.json').write_text(json.dumps(s))
   for t in ('ultrafast','default',None):
    with self.assertRaises(RuntimeError):evidence(d,dict(serviceTier=t,model=s['model']),7803,s)
   with self.assertRaises(RuntimeError):evidence(d,dict(serviceTier='priority',model='other'),7803,s)
   evidence(d,dict(serviceTier='priority',model=s['model']),7803,s)
   verify_service(d,s,7803)
   with self.assertRaises(AssertionError):verify_service(d,s,17459)
