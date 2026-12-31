"""One independent lineage per strategy and task. No scores from other strategies decide promotion."""
from protocol import *
from functools import lru_cache
def once(f,x):
 if f.exists():assert read(f)==x,('frozen entry differs',f.name)
 else:put(f,x)
def sid(t,k,g):
 return k+str(g)+'-'+t[-1]
def ancestry(t,k,g,parent):
 assert parent=='root'+t[-1] or parent in [sid(t,k,j) for j in range(1,g)]
def trial(stage,phase,seed,i):
 v=version(stage)
 x=dict(BY[v['task']+'-'+str(seed)],id=i,stage=stage,v=v['version'],phase=phase)
 once(D/'tasks'/(i+'.json'),x)
 if not result_path(i).is_file():return None
 r=read(result_path(i))
 assert all(r[k]==z for k,z in x.items()) and all(r[k]==v[k]for k in ('key','prompt','worker'))
 assert r['status']=='verified' and r['metric']==CFG['score'] and type(r['physical_completion'])==bool
 return r
def tag_for(t,s,phase,g,k,side):
 v=version(s);n=t[-1]
 if phase.startswith('dev'):
  token='dev'+str(g)+'-'+v['key']
  if g==1 or (g==2 and s=='procedure1-3'):tag='d'+str(g)+'-'+n
  else:tag='d'+str(g)+'-'+s
 elif phase=='paired':
  token='pair'+str(g)
  if g==1 and side=='a':tag='pair1-'+n+'-a'
  elif g==1 and k=='procedure' and n=='2':tag='pair1-2-b'
  else:tag='p'+str(g)+'-'+side+'-'+s
 elif phase=='val':token='check';tag='val-'+s
 elif phase=='final':token='confirm';tag='final-'+k+'-'+n
 else:raise ValueError(phase)
 key=sha('|'.join((t,token,v['prompt'],v['worker'])).encode())
 p=D/'aliases'/(key+'.json')
 if not p.exists():put(p,dict(stage=s,tag=tag,token=token,task=t))
 rec=read(p);same=version(rec['stage'])
 assert rec['token']==token and rec['task']==t
 assert all(v[i]==same[i] for i in ('prompt','worker','task'))
 if phase.startswith('dev'):assert v['key']==same['key']
 return rec['stage'],rec['tag']
def group(t,k,g,s,phase,side='',rep=None):
 actual,tag=tag_for(t,s,phase,g,k,side)
 if phase=='final':
  assert rep in [1,2,3]
  tag+='-'+str(rep);seeds=CFG['layout_sequence']
 elif phase.startswith('dev'):seeds=CFG['learning']
 else:seeds=CFG['validation']
 rows=[trial(actual,phase,seed,tag+'-'+str(seed)) for seed in seeds]
 if all(rows):
  assert len({r['run']for r in rows})==len(seeds)
  return dict(ids=[r['id']for r in rows],actual_stage=actual,stage=s,success=sum(r['physical_completion']for r in rows),calls=sum(r.get('calls',r['turns'])for r in rows),outcomes=[r['physical_completion']for r in rows])
def verdict(before,after,check=None):
 if after<=before:return 'keep'
 if after>=before+2:return 'promote'
 if check is None:return 'retest'
 return 'promote' if check[1]>check[0] else 'keep'
def advance_branch(t,k):
 n=t[-1];parent='root'+n;history=[]
 for g in range(1,4):
  ancestry(t,k,g,parent)
  name=sid(t,k,g);f=D/'decisions'/(name+'.json')
  st=dict(task=t,strategy=k,generation=g,parent=parent,candidate=name)
  if f.exists():
   d=read(f)
   assert d['previous']==parent and d['strategy']==k and d['generation']==g
   assert d['selected']in [parent,name] and version(name)['parent']==version(parent)['key']
  else:
   prior=version(parent)
   old=group(t,k,g,parent,'val')
   dev=group(t,k,g,parent,'dev'+str(g))
   if not dev:return dict(st,state='development')
   sources=[read(result_path(i))['run']for i in dev['ids']]
   plan=dict(stage=name,parent=parent,parent_key=prior['key'],arm=prior['arm'],task=t,strategy=k,round=g,trials=dev['ids'],sources=sources)
   once(D/'plans'/(name+'.json'),plan)
   cand=version(name)
   if not cand:return dict(st,state='learning')
   assert cand['strategy']==k and cand['parent']==prior['key']
   diff=cand['changed']
   if k!='joint':assert len(diff)<=1
   if k not in ('adaptive','joint'):assert set(diff)<={k}
   new=group(t,k,g,name,'val')
   if not new or not old:return dict(st,state='screen')
   a,b=old['success'],new['success'];decision=verdict(a,b)
   paired=None
   if decision=='retest':
    l=group(t,k,g,parent,'paired','a')
    r=group(t,k,g,name,'paired','b')
    if not l or not r:return dict(st,state='paired',control=a,trial=b)
    assert len(set(l['ids']+r['ids']+old['ids']+new['ids']))==16
    paired=dict(old=l,new=r)
    decision=verdict(a,b,(l['success'],r['success']))
   assert decision in ('promote','keep')
   selected=name if decision=='promote' else parent
   d=dict(st,previous=parent,selected=selected,promotion=decision,previous_key=prior['key'],candidate_key=cand['key'],selected_key=version(selected)['key'],control=old,new=new,paired=paired)
   once(f,d)
  history.append(d['selected']);parent=d['selected']
 # Only after the third independent generation is frozen. Test scores never feed the learner.
 ancestry(t,k,4,parent)
 scores=[group(t,k,3,parent,'final',rep=j) for j in range(1,CFG['confirm_repeats']+1)]
 st=dict(state='confirm',task=t,strategy=k,generation=3,parent=parent,history=history,selected_key=version(parent)['key'])
 if all(scores):
  assert len({i for r in scores for i in r['ids']})==15
  st.update(state='complete',success=sum(r['success']for r in scores),count=15,results=scores)
  once(D/'decisions'/('final-'+k+'-'+n+'.json'),st)
 return st
def advance(t):
 branches={k:advance_branch(t,k)for k in CFG['strategies']}
 return dict(state='complete' if all(z['state']=='complete' for z in branches.values())else 'evolving',generation=min(z['generation']for z in branches.values()),branches=branches)
