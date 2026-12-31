from worker import *
os.environ.update(trials.SETTINGS)


def read_marker(n):
    m=read(n.with_suffix('.marker.json'))
    assert m['revision']=='marker_solids_v1' and m['task']=='L2-01'
    assert m['digest']=='3bb5f5d76c4fa1c4105a33af41c665a9b5855ab8fa14eedaa1487789c9c32ffd'
    assert len(m['parts']['body'])==10 and m['parts']['cap']==['BoxContactEnvelope']
    return m


def read_mesh(n,t):
    m=read(n.with_suffix('.mesh.json'))
    assert m['revision']=='payload_mesh_v1' and m['task']==t
    assert m['digest']=='175f5fd17a6ace147603d51ff2fb66a4f7e02487beeca4d4a101bb39a09e4129'
    if t=='L1-04':assert m['counts']==dict(lower_cup=292,upper_cup=292)
    else:
        assert t=='L3-02' and set(m['counts'])=={'anchor','nut'}
        assert all(100<v<5000 for v in m['counts'].values())
    return m

def get_expected(a):
    t,s,g=a['task'],a['seed'],a['group']
    assert a['host']==HOST and 0<=a['gpu']<SLOTS and all(a[k]==v for k,v in next(x for x in plan() if x['id']==a['id']).items())
    assert a['tag']==f"ah28-{a['id']}-n{a['attempt']}" and a['run']==t+'_'+a['tag']
    cfg=' '.join(k+'='+v for k,v in config_for(a).items())
    expected=next(x for x in read(D/'checks'/f'prompts-{HOST}.json') if x['group']==g and x['task']==t)
    skill=load_skill(t,a['mode'])
    prompt=prompt_for(skill)
    assert sha(prompt.encode())==expected['prompt'] and sha((skill.worker_program(policy.program()) if skill else policy.program()).encode())==expected['worker']
    return cfg,expected,skill,prompt

def start(a):
    t,s,g=a['task'],a['seed'],a['group']
    cfg,expected,skill,prompt=get_expected(a)
    b=local_batch(HOST)
    if t=='L1-04':
        b.ssh=['bash',str(D.parent/'simpleharness-meshfix-20261228a/dispatch.sh')]
    if t=='L2-01':
        b.ssh=['bash',str(D.parent/'simpleharness-markerfix-20261228a/dispatch.sh')]
    assert not (D/'STOP').exists() and not (D/'results'/(a['id']+'.json')).exists()
    assert not (CLIENT/'runs/eval'/a['run']).exists()
    assert read(D/'checks'/f'ready-{HOST}.json')['received']==SERVICE
    def trial_config(task,seed):
        assert (task,seed)==(t,s)
        return s,cfg
    b.trial_config=trial_config
    factory=b.planner
    def planner(d,model,guide):
        actual=CLIENT/'runs/eval'/(a['run']+'.verified_layout.json')
        assert read(actual)==read(CLIENT/'ah_scenes.json')[f'{t}-{s}']
        if t=='L2-01':read_marker(CLIENT/'runs/eval'/a['run'])
        if t=='L1-04':read_mesh(CLIENT/'runs/eval'/a['run'],t)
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
    for f in ['result.json','generation.json','effective_config.json','initial_layout.json','verified_layout.json']:
        if (native/f).is_file():
            val=read(native/f)
            if (d/f).exists():assert read(d/f)==val
            else:put(d/f,val)
    put(d/'verified_layout.json',read(native.with_suffix('.verified_layout.json')))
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
    assert read(d/'verified_layout.json')==scene
    assert all(conf['task'].get(k)==v for k,v in scene['update'].items())
    assert not any((native/n).exists() for n in ['finger_material.json','stud_material.json'])
    if t!='L1-04':
        assert read(d/'initial_layout.json')['sha256']==scene['layout']
    row=dict(a,**score,service=SERVICE,account='tuojing',prompt=expected['prompt'],worker=expected['worker'],
             pose=scene['pose'],layout=scene['name'],turns=gen['turns'],decisions=read(d/'result.json')['decisions'],finished=time.time())
    if t=='L2-01':
        row['marker_collision']=read_marker(native)
        put(d/'marker.json',row['marker_collision'])
    if t=='L1-04':
        row['mesh_collision']=read_mesh(native,t)
        put(d/'mesh.json',row['mesh_collision'])
    put(d/'verified.json',row)
    put(D/'results'/(a['id']+'.json'),row)
    print('Verified',a['run'],score['native'],score['physical_completion'])
if __name__=='__main__':
    a=read(Path(sys.argv[2]))
    if '--verify' not in sys.argv:start(a)
    receipt(a)
