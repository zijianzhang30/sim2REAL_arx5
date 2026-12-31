from worker import *
os.environ.update(trials.SETTINGS)

def get_expected(a):
    t,s,g=a['task'],a['seed'],a['group']
    assert a['host']==HOST and 0<=a['gpu']<SLOTS and all(a[k]==v for k,v in next(x for x in plan() if x['id']==a['id']).items())
    assert a['tag']==f"acd28-{a['id']}-n{a['attempt']}" and a['run']==t+'_'+a['tag']
    cfg=' '.join(k+'='+v for k,v in config_for(a).items())
    expected=next(x for x in read(D/'checks'/f'prompts-{HOST}.json') if x['group']==g and x['task']==t)
    skill=load_skill(t,a['mode'])
    prompt=prompt_for(skill)
    assert sha(prompt.encode())==expected['prompt'] and sha(policy.program().encode())==expected['worker']
    return cfg,expected,skill,prompt

def start(a):
    t,s,g=a['task'],a['seed'],a['group']
    cfg,expected,skill,prompt=get_expected(a)
    b=local_batch(HOST)
    if t=='L3-03':
        overlay=D/'support'/str(HOST)
        for n,h in read(overlay/'manifest.json').items():
            require(sha((overlay/n).read_bytes())==h,n)
        b.ssh=[sys.executable,'-B',str(overlay/'route.py')]
    assert not (D/'STOP').exists() and not (D/'results'/(a['id']+'.json')).exists()
    assert not (CLIENT/'runs/eval'/a['run']).exists()
    assert read(D/'checks'/f'ready-{HOST}.json')['received']==SERVICE
    def trial_config(task,seed):
        assert (task,seed)==(t,s)
        return s,cfg
    b.trial_config=trial_config
    factory=b.planner
    def planner(d,model,guide):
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
    if t=='L3-03':
        criteria=read(d/'result.json')['assessment']['metrics']['criteria']
        require(criteria.get('table_support_protocol')=='book_support_v1','Missing support protocol')
        row.update(support_protocol='book_support_v1',scorer_sha256=read(D/'support'/str(HOST)/'manifest.json')['../stacked_books.py'])
        prev=D/'support'/'superseded'/(a['id']+'.json')
        if prev.is_file():
            old=read(prev)
            require(all(old[k]==row[k] for k in ['task','seed','group','mode','account','prompt','pose','worker','service']),'Mismatched replacement')
            row.update(supersedes=old['digest'])
    put(d/'verified.json',row)
    put(D/'results'/(a['id']+'.json'),row)
    print('Verified',a['run'],score['native'],score['physical_completion'])
if __name__=='__main__':
    a=read(Path(sys.argv[2]))
    if '--verify' not in sys.argv:start(a)
    receipt(a)
