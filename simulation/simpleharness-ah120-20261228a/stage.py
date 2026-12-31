from pathlib import Path
import hashlib,json,os,sys,shutil,subprocess
from evoprofile import *
D=Path.cwd()
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
read=lambda p:json.loads(p.read_bytes())
assert not any(D.glob('started-*')) and not any(D.glob('tickets/*.json'))
for d in ['checks','results','tickets','runs','logs','pending_review']:
    (D/d).mkdir(exist_ok=True)
last=None
for h in (7803,17459):
    orig=D.parent/f'simpleharness-biforge-acd30-20261228a-{h}'
    target=D.parent/f'simpleharness-biforge-ah120-20261228a-{h}'
    assert sha(orig/'source.sha256')=='da0812e70e6073327174ee046b51558ddafadfb95f9490d7410e459a01f412e9'
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=orig,check=True)
    target.mkdir(mode=0o700,exist_ok=True)
    assert not any((target/'runs/eval').glob('*'))
    manifest=[]
    overrides={'tools/llm4robot/launch.sh','tools/llm4robot/run_pyrualean_r5.py','evoprofile.py'}
    files={f.split('  ',1)[1] for f in (orig/'source.sha256').read_text().splitlines()}
    for f in sorted(files|overrides|{'tools/llm4robot/legacy_bindings.py','tools/llm4robot/worker.py','placement.py','checklayout.py'}):
        assert '..' not in Path(f).parts and not Path(f).is_absolute()
        src=D/Path(f).name if f in overrides|{'placement.py','checklayout.py'} else orig/f
        dest=target/f
        dest.parent.mkdir(exist_ok=True,parents=True)
        if not dest.is_symlink():shutil.copy2(src,dest,follow_symlinks=False)
        assert sha(dest)==sha(src)
        manifest.append(sha(dest)+'  '+f)
    dest=target/'ah_scenes.json'
    subprocess.run(['bash','-n','tools/llm4robot/launch.sh'],cwd=target,check=True)
    subprocess.run([sys.executable,'-Bu','checklayout.py',str(dest)],cwd=target,check=True)
    manifest.append(sha(dest)+'  ah_scenes.json')
    (D/'checks'/f'scenes-{h}.json').write_bytes(dest.read_bytes())
    (target/'source.sha256').write_text('\n'.join(manifest)+'\n')
    assert last is None or last==manifest
    last=manifest
    (D/'source.sha256').write_bytes((target/'source.sha256').read_bytes())
    (target/'runs/eval').mkdir(parents=True,exist_ok=True)
    print(h,len(manifest),sha(target/'source.sha256'))
cfg=dict(tasks=TASKS,layout_sequence=SEEDS,profile='tuojing',service=SERVICE,common=COMMON,modes=MODES,scenes=read(dest),frozen=sha(target/'source.sha256'))
(D/'config.json').write_text(json.dumps(cfg,sort_keys=True,indent=2))
