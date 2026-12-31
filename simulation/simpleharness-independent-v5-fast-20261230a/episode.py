from worker import *
os.environ.update(trials.SETTINGS)


def read_mesh(n,t):
    m=read(n.with_suffix('.mesh.json'))
    assert m['revision']=='payload_mesh_v1' and m['task']==t
    assert m['digest']=='175f5fd17a6ace147603d51ff2fb66a4f7e02487beeca4d4a101bb39a09e4129'
    if t=='L1-04':assert m['counts']==dict(lower_cup=292,upper_cup=292)
    else:
        assert t=='L3-02' and set(m['counts'])=={'anchor','nut'}
        assert all(100<v<5000 for v in m['counts'].values())
    return m

from protocol import *
def get_expected(a):
    T=a['task']
    assert T==task_of(a['stage'])
    assert a['host']==HOST and 0<=a['gpu']<SLOTS and a['task']==T
    assert a['tag']==f"ind5f-{a['id']}-n{a['attempt']}" and a['run']==T+'_'+a['tag']
    x=case(a['id'])
    assert all(a[k]==v for k,v in x.items())
    v=version(x['stage'])
    assert v and all(a[k]==v[k] for k in ('prompt','worker','key'))
    cfg=flags(x,v['key'])
    os.environ.update(cfg)
    eval_profile.check_case(T,a['seed'])
    skill=eval_profile.skill_for(T,a['mode'])
    prompt=prompt_for(skill)
    assert signature(skill)==(v['prompt'],v['worker'])
    return ' '.join(k+'='+w for k,w in cfg.items()),v,skill,prompt

def start(a):
    t,s,g=a['task'],a['seed'],a['group']
    cfg,expected,skill,prompt=get_expected(a)
    verify()
    b=local_batch(HOST)
    b.ssh=['bash',str(D/'dispatch.sh')]
    assert not (D/'STOP').exists() and not (D/'results'/(a['id']+'.json')).exists()
    assert not (CLIENT/'runs/eval'/a['run']).exists()
    assert read(D/'checks'/f'ready-{HOST}.json')['received']==SERVICE
    def trial_config(task,seed):
        assert (task,seed)==(t,s)
        return s,cfg
    b.trial_config=trial_config
    factory=b.planner
    def planner(d,model,guide):
        if t=='L3-02':read_mesh(CLIENT/'runs/eval'/a['run'],t)
        assert guide==prompt and model==SERVICE['model']
        meta=dict(task=t,group=g,mode=a['mode'],skill=bool(skill),fast=True,planner_prompt_sha256=sha(guide.encode()))
        if skill:
            meta.update(skill.receipt())
            (d/'SKILL.md').write_text('\n\n'.join(skill.sections)+'\n')
        put(d/'skill.json',meta)
        return Guard(factory(d,model,guide),d)
    b.planner=planner
    b.trial(t,a['gpu'],a['tag'],seed=s)

def receipt(a):
    t,s,g=a['task'],a['seed'],a['group']
    cfg,expected,skill,prompt=get_expected(a)
    d=D/'runs'/a['run']
    native=CLIENT/'runs/eval'/a['run']
    score=score_file(native/'result.json')
    assert score['task']==t
    for f in ['result.json','generation.json','effective_config.json','initial_layout.json','finger_material.json']:
        if (native/f).is_file():
            val=read(native/f)
            if (d/f).exists():assert read(d/f)==val
            else:put(d/f,val)
    gate(d)
    gen=read(d/'generation.json')
    meta=read(d/'skill.json')
    assert (d/'prompt.txt').read_text()==prompt and meta['skill']==bool(skill) and meta['mode']==a['mode']
    if skill:assert (d/'SKILL.md').read_text()=='\n\n'.join(skill.sections)+'\n'
    trials.check_generation(gen,meta,prompt)
    assert gen['worker_sha256']==expected['worker']
    sett=read(d/'settings.json')
    assert sett['seed']==s and sett['flags']==cfg and sett['goal_check']
    scene=read(D/'checks'/f'scenes-{HOST}.json')[f'{t}-{s}']
    conf=read(d/'effective_config.json')
    assert conf['runtime']['seed']==s
    if t=='L3-02':
        layer=read(d/'initial_layout.json')
        nut=layer['nut_start']
        m=read(d/'finger_material.json')
        assert conf['task']['initial_layout']==scene['name'] and layer['sha256']==scene['layout']==gen['layout_sha256']
        assert nut['profile']=='one_turn' and nut['pitch_m']==nut['engagement_m']==.0015 and nut==gen['nut_start']
        assert m['profile']==gen['contact_profile']=='grip_v1' and len(set(m['paths']))==4
        assert abs(m['static_friction']-1.2)<1e-6 and abs(m['dynamic_friction']-1.)<1e-6
        assert m['sha256']==gen['contact_sha256']==GRIP['asset_sha256'] and gen['modified_simulation'] is True
    else:
        assert conf['task']['stacked_book_offset_x_m']==scene['offset'] and not (native/'finger_material.json').exists()
    row=dict(a,**score,service=SERVICE,account='tuojing',prompt=expected['prompt'],worker=expected['worker'],
             pose=scene['pose'],turns=gen['turns'],decisions=read(d/'result.json')['decisions'],finished=time.time())
    if t=='L3-02':
        row['mesh_collision']=read_mesh(native,t)
        put(d/'mesh.json',row['mesh_collision'])
        assert gen['layout_sha256']==a['layout']
    else:
        assert read(native/'result.json')['assessment']['metrics']['criteria']['table_support_protocol']=='book_support_v1'
        assert conf['task']['stacked_book_offset_x_m']==a['layout']
        row['support_protocol']='book_support_v1'
    row['source']=expected['source']
    row['version_digest']=sha((D/'versions'/(a['stage']+'.json')).read_bytes())
    assert gen['guide_sha256']==expected['prompt'] and gen['worker_sha256']==expected['worker']
    assert row['pose']==a['old_pose']
    assert row['digest']==sha((native/'result.json').read_bytes())
    assert row['metric']=='physical_completion_v5' and (d/'fast-threads.jsonl').stat().st_size>0
    row['native_dir']=str(native)
    row['status']='verified'
    row['calls']=len((d/'usage.jsonl').read_text().splitlines()) if (d/'usage.jsonl').exists() else gen['turns']
    row['health']=audit_native(native,t,s,gen,score)
    put(d/'verified.json',row)
    put(D/'results'/(a['id']+'.json'),row)
    print('Verified',a['run'],score['native'],score['physical_completion'])
if __name__=='__main__':
    a=read(Path(sys.argv[2]))
    if '--verify' not in sys.argv:start(a)
    receipt(a)
