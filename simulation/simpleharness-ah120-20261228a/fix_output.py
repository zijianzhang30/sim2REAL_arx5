"""Arrange the independent reset check before the native simulator owns its output."""
from pathlib import Path
import time,hashlib,json,subprocess,sys
D=Path.cwd()
read=lambda p:json.loads(p.read_bytes())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert (D/'PAUSE').exists() and not any((D/'results').glob('*.json'))
assert not any((D/'runs').glob('*/account-check.jsonl'))
for h in [7803,17459]:
    st=read(D/f'status-{h}.json')
    assert st['paused'] and not st['active'] and not st['review']
backup=D/'before-output-fix'
backup.mkdir(exist_ok=True)
for f in ['config.json','source.sha256','episode.py','livecheck.py','placement.py']:
    if not (backup/f).exists():(backup/f).write_bytes((D/f).read_bytes())
for f,pattern,repl in [
 ('placement.py',"(output/'verified_layout.json')","output.with_suffix('.verified_layout.json')"),
 ('episode.py',"a['run']/'verified_layout.json'","(a['run']+'.verified_layout.json')"),
 ('livecheck.py',"(out/'verified_layout.json')","out.with_suffix('.verified_layout.json')")]:
    updated=(backup/f).read_text().replace(pattern,repl)
    if f=='episode.py':updated=updated.replace("    gate(d)","    put(d/'verified_layout.json',read(native.with_suffix('.verified_layout.json')))\n    gate(d)")
    assert updated!=(backup/f).read_text()
    compile(updated,f,'exec')
    (D/f).write_text(updated)
lines=(backup/'source.sha256').read_text().splitlines()
new='\n'.join(sha(D/'placement.py')+'  placement.py' if x.endswith('  placement.py') else x for x in lines)+'\n'
for h in (7803,17459):
    target=D.parent/f'simpleharness-biforge-ah120-20261228a-{h}'
    assert not any((target/'runs/eval').glob('*'))
    (target/'placement.py').write_bytes((D/'placement.py').read_bytes())
    (target/'source.sha256').write_text(new)
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=target,check=True)
    test=(target/'checklayout.py').read_text()
    test=test.replace("record=selected.verify(c)", """with tempfile.TemporaryDirectory() as d:
                out=Path(d)/'trial'
                record=selected.verify(c,out)
                out.mkdir(exist_ok=False)
                assert json.loads(out.with_suffix('.verified_layout.json').read_bytes())==record""")
    path=D/'checks'/f'validated-{h}.json'
    subprocess.run([sys.executable,'-Bu','-',str(path)],cwd=target,input=test,text=True,check=True)
    assert read(path)==read(target/'ah_scenes.json')
(D/'source.sha256').write_text(new)
cfg=read(D/'config.json')
cfg['frozen']=sha(D/'source.sha256')
(D/'config.json').write_text(json.dumps(cfg,sort_keys=True,indent=2))
print('new source',cfg['frozen'])
for h in (7803,17459):
    subprocess.run([sys.executable,'-Bu','worker.py',str(h),'check'],check=True)
