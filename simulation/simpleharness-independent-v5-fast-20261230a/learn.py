"""Restrict each update to verified development observations and the selected module(s)."""
from protocol import *
from multi_profile import FIELDS,candidates,spec,load_parts
from skill_feedback import guide_for
import evidence,fg_edit,j_edit
def learn(stage):
 verify()
 plan=read(D/'plans'/(stage+'.json'));T=plan['task'];arm=plan['arm']
 prior=version(plan['parent']);sk=checked(prior)
 assert stage==plan['stage'] and prior['task']==T and prior['key']==plan['parent_key']
 records=[read(result_path(i))for i in plan['trials']]
 assert [a['seed'] for a in records]==CFG['learning'] and len(records)==2
 assert [a['run']for a in records]==plan['sources']
 for r in records:
  assert r['status']=='verified' and r['phase']=='dev'+str(plan['round']) and r['task']==T
  assert all(r[k]==prior[k] for k in ('key','prompt','worker')) and r['metric']==CFG['score']
  assert read(D/'runs'/r['run']/'verified.json')==r
 data,imgs,ids=evidence.packet(records,sk)
 assert len(imgs)==6 and len(ids)==sum(x['turns'] for x in records)
 assert [x['success']for x in data]==[r['physical_completion']for r in records]
 _,st,_=load_parts(T,arm,prior['key'])
 strat=plan['strategy'];allowed=list(FIELDS[arm]) if strat in ('joint','adaptive') else [strat]
 catalog={n:spec(f)[1:]for n,f in candidates(T).items()if n not in st['code']}
 packet=dict(task=T,parts=st,allowed=allowed,catalog=catalog,available_functions=sk.functions,attempts=data)
 mod=j_edit if strat=='joint' else fg_edit
 guide=guide_for(T,mod.GUIDE)+'\nOnly fields in allowed may be edited. Keep all other modules unchanged. Never include device IDs, seeds or specific layout measurements.'
 msg=json.dumps(packet,separators=(',',':'))
 out=D/'training'/stage;out.mkdir(exist_ok=True)
 audit=dict(stage=stage,key=prior['key'],sources=plan['sources'],digests=[r['digest']for r in records],labels=[x['success'] for x in data],rule=CFG['score'],view_hashes=[sha(q)for q in imgs],payload=sha(msg.encode()),guide=sha(guide.encode()),allowed=allowed)
 put(out/'inputs.json',audit);put(out/'packet.json',packet);(out/'guide.txt').write_text(guide)
 if '--check' in sys.argv:print('verified input',stage,len(ids),allowed);return
 assert not version(stage) and (D/'live').is_file() and not (D/'PAUSE').exists()
 errors=[];batch=local_batch(HOST)
 for i in range(4):
  sub=out/('try-'+str(time.time_ns()));sub.mkdir()
  p=Guard(batch.planner(sub,SERVICE['model'],guide),sub)
  try:
   note=('\nThe previous answer failed validation. Correct this issue: '+errors[-1][:128]) if errors else ''
   resp=''.join(p((msg+note,imgs),Event(),time.monotonic()+450))
   gate(sub);assert (sub/'fast-threads.jsonl').stat().st_size>0
   (sub/'response.txt').write_text(resp)
   obj,new=mod.propose(packet,ids,resp)
   diff=[k for k in st if st[k]!=new[k]]
   require(set(diff)<=set(allowed) and (strat=='joint'or len(diff)<=1),'edit restricted to '+str(allowed))
   key=prior['key'];vn=prior['version']
   if diff:
    vn+=1
    entry=dict(parts=new,arm=arm,version=vn,parent=key,task=T,sources=plan['sources'],field=obj['field'])
    buf=(json.dumps(entry,sort_keys=True,indent=2)+'\n').encode()
    key=sha(buf);f=D/'evolution'/(key+'.json')
    tmp=f.with_suffix('.tmp'+str(os.getpid()));tmp.write_bytes(buf);tmp.replace(f)
   # local_batch clears R5 settings. Restore the verified parent context before rendering.
   os.environ.update(flags(BY[T+'-73004'],prior['key']))
   cand=eval_profile.skill_for(T,'executable',key)
   ph,wh=signature(cand)
   assert bool(diff)==((ph,wh)!=signature(sk))
   v=dict(stage=stage,task=T,arm=arm,source='learner',strategy=strat,version=vn,key=key,parent=prior['key'],prompt=ph,worker=wh,sources=plan['sources'],changed=diff,trial=sub.name,host=HOST,service=SERVICE,account='tuojing',created=time.time())
   checked(v);put(sub/'accepted.json',obj)
   (out/'SKILL.md').write_text('\n\n'.join(cand.sections)+'\n')
   put(D/'versions'/(stage+'.json'),v)
   print('candidate',stage,key,diff);return
  except (ValueError,KeyError,IndexError,TypeError,AttributeError,RuntimeError,TimeoutError,OSError) as e:
   if any(w in str(e).lower() for w in ('mismatch','account','usage limit','quota')):raise
   errors.append(str(e)[:144]);put(out/'errors.json',errors)
   if i==3:raise
   time.sleep(2)
  finally:p.close()
if __name__=='__main__':learn(sys.argv[2])
