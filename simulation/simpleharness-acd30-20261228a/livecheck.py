from pathlib import Path
import json,time,hashlib
from collections import Counter
D=Path.cwd()
read=lambda p:json.loads(p.read_bytes())
cfg=read(D/'config.json')
expected=read(D/'checks/prompts-7803.json')
for h in [7803,17459]:
    status=read(D/f'status-{h}.json')
    root=D.parent/f'simpleharness-biforge-acd30-20261228a-{h}'/'runs/eval'
    amounts=Counter()
    for a in status['active']:
        t,s,g=a['task'],a['seed'],a['group']
        r=root/a['run'];d=D/'runs'/a['run']
        amounts[g]+=1
        scene=cfg['scenes'][f'{t}-{s}']
        if (r/'effective_config.json').exists():
            ec=read(r/'effective_config.json')
            assert ec['runtime']['seed']==s
            if t=='L3-02':
                b=read(r/'initial_layout.json')
                assert b['sha256']==scene['layout']
                assert b['nut_start']['profile']=='one_turn'
                assert b['nut_start']['pitch_m']==b['nut_start']['engagement_m']==.0015
                amounts['nut']+=1
                if (r/'finger_material.json').exists():
                    m=read(r/'finger_material.json')
                    assert len(set(m['paths']))==4 and m['profile']=='grip_v1' and m['sha256']==cfg['nut']['asset_sha256']
                    assert abs(m['static_friction']-1.2)<1e-6 and abs(m['dynamic_friction']-1)<1e-6
                    amounts['grip']+=1
            else:
                assert ec['task']['stacked_book_offset_x_m']==scene['layout'] and not (r/'finger_material.json').exists()
                amounts['book']+=1
        if (d/'prompt.txt').exists():
            p=next(x for x in expected if x['group']==g and x['task']==t)
            assert hashlib.sha256((d/'prompt.txt').read_bytes()).hexdigest()==p['prompt']
            assert read(d/'skill.json')['mode']==cfg['modes'][g]
            amounts['prompt']+=1
        if (d/'service.json').exists():
            assert read(d/'service.json')==cfg['service']
            assert all(json.loads(line)=={'profile':'tuojing','verified':True} for line in (d/'account-check.jsonl').read_text().splitlines())
            amounts['priority']+=1
        if (d/'turns.jsonl').exists():
            actions=sum(b'"code":' in line for line in (d/'turns.jsonl').read_bytes().splitlines())
            amounts['responded']+=bool(actions)
            amounts['answers']+=actions
        if status['memory'][str(a['gpu'])]>1000:amounts['usingGPU']+=1
    print(h,len(status['active']),len(status['waiting']),len(status['done']),status['review'],dict(amounts))
