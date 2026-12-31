from pathlib import Path
from collections import Counter
import json,hashlib,time
D=Path.cwd()
read=lambda p:json.loads(p.read_bytes())
cfg=read(D/'config.json')
for host in (7803,17459):
    f=D/f'status-{host}.json'
    if not f.is_file(): continue
    q=read(f)
    p=D.parent/f'simpleharness-biforge-ah120-20261228a-{host}'
    prompts=read(D/'checks'/f'prompts-{host}.json')
    counts=Counter()
    for a in q['active']:
        loc=D/'runs'/a['run']
        out=p/'runs/eval'/a['run']
        scene=cfg['scenes'][f"{a['task']}-{a['seed']}"]
        expected=next(x for x in prompts if x['task']==a['task'] and x['group']==a['group'])
        if q['memory'][str(a['gpu'])]>1000: counts['gpu']+=1
        counts[a['task']]+=1
        if out.with_suffix('.verified_layout.json').is_file():
            assert read(out.with_suffix('.verified_layout.json'))==scene
            counts['layout']+=1
        if (out/'effective_config.json').is_file():
            c=read(out/'effective_config.json')
            assert c['runtime']['seed']==a['seed'] and all(c['task'][k]==v for k,v in scene['update'].items())
            counts['config']+=1
        if (out/'initial_layout.json').is_file():
            assert read(out/'initial_layout.json')['sha256']==scene['layout']
            counts['l2_layout']+=1
        if (loc/'skill.json').is_file():
            assert read(loc/'skill.json')['mode']==a['mode']
            assert hashlib.sha256((loc/'prompt.txt').read_bytes()).hexdigest()==expected['prompt']
            counts['prompt']+=1
        if (loc/'service.json').is_file():
            assert read(loc/'service.json')==cfg['service']
            assert json.loads((loc/'account-check.jsonl').read_text().splitlines()[0])==dict(profile='tuojing',verified=True)
            counts['fast']+=1
        if (loc/'turns.jsonl').exists():
            counts['responded']+=int(b'"code":' in (loc/'turns.jsonl').read_bytes())
    print(host,'age',round(time.time()-q['time']),'active',len(q['active']),'waiting',len(q['waiting']),'done',len(q['done']),'review',q['review'],'paused',q['paused'],dict(counts))
print('issued',len(list((D/'tickets').glob('*.json'))))
