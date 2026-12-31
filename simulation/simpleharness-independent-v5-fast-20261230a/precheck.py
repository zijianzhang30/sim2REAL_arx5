from protocol import *
import physical_v2
verify()
for name in SPEC['roots']:checked(version(name))
assert len(read(D/'checks'/f'scenes-{HOST}.json'))==22
assert read(D/'checks'/f'ready-{HOST}.json')['received']==SERVICE
for t in TASKS:
 folder=D.parent/'simpleharness-evo4-20261229a/results'
 for b in ['dev-73000','eval-73006']:
  r=read(next(folder.glob(f'*-{t[-1]}-{b}.json')))
  p=Path(r['native_dir'])
  sc=score_file(p/'result.json')
  assert sc['digest']==r['digest']
  report=audit_native(p,t,r['seed'],read(p/'generation.json'),sc)
  print(p.name,report['samples'],report['max_geometry_error_m'],sc['physical_completion'])
for r in read(D/'initial.json').values():
 a=read(result_path('d1-3-'+str(r['seed'])))
 p=Path(a['native_dir'])
 rep=audit_native(p,a['task'],a['seed'],read(p/'generation.json'),a)
 assert rep['lost_support_samples']==0
 print(a['run'],rep['samples'],rep['max_geometry_error_m'])
print('validated both frozen skills and old episodes', HOST)
