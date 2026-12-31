from schedule import *
from migrate import collect
from multi_profile import load_parts
verify()
assert route()
assert set(CFG['learning']).isdisjoint(CFG['validation']+CFG['layout_sequence'])
assert set(CFG['validation']).isdisjoint(CFG['layout_sequence'])
assert CFG['max_gen']==3 and CFG['confirm_repeats']==3
for t in TASKS:
 base=version('root'+t[-1]);checked(base)
 _,prior,_=load_parts(t,base['arm'],base['key'])
 for k in CFG['strategies']:
  s=sid(t,k,1);v=version(s);checked(v)
  assert v['parent']==base['key']
  _,now,_=load_parts(t,v['arm'],v['key'])
  assert set(v['changed'])=={i for i in now if now[i]!=prior[i]}
  meta=read(D/'inherited'/(s+'.json'))['metadata']
  inputs=[read(result_path(i)) for i in read(D/'plans'/(s+'.json'))['trials']]
  assert [r['digest']for r in inputs]==meta['digests'] and [r['physical_completion']for r in inputs]==meta['labels']
with mutex():
 collect()
 for t in TASKS:
  states=advance(t)['branches']
  for k,b in states.items():print(t,k,b['generation'],b['state'],b['parent'])
 for f in (D/'tasks').glob('*.json'):
  x=read(f)
  get_expected(ticket(x,0,1))
 print('registered',len(list_ids('tasks')),'inherited',len(list_ids('audit')),'draining',len(list_ids('awaiting')),'plans',sorted(list_ids('plans')-list_ids('versions')))
 print('rolling slots',capacity(),'old running',reserved_old())
