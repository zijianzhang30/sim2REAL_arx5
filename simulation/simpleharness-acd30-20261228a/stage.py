from pathlib import Path
import hashlib,json,os,sys,shutil,subprocess
D=Path.cwd()
P=D.parent/'simpleharness-biforge-proc44-20261227a'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert not any(D.glob('started-*'))
assert sha(P/'source.sha256')=='31892eb9b857adbaf6a8d6b1ee0fe0a001c0b1cc00d1ea3bc15a27c1171767bb'
subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=P,check=True)
scenes=json.loads((D/'config.json').read_text())['scenes']
for h in (17459,7803):
    l=P/f'layouts-{h}.json'
    assert sha(l)=='f263a83f4d30b6baf101ba36a0d9833e453105b7dbd435dcbfe56a2901ddc133'
    prior=json.loads(l.read_text())
    for k,x in scenes.items():
        assert prior[k]['pose']==x['pose'] and prior[k].get('layout',prior[k].get('offset'))==x['layout']
    target=P.parent/f'simpleharness-biforge-acd30-20261228a-{h}'
    target.mkdir(mode=0o700,exist_ok=True)
    manifest=[]
    for line in (P/'source.sha256').read_text().splitlines():
        key,f=line.split('  ',1)
        assert '..' not in Path(f).parts and not Path(f).is_absolute()
        src=P/f
        if f=='evoprofile.py':src=D/f;key=sha(src)
        dst=target/f
        dst.parent.mkdir(exist_ok=True,parents=True)
        if not dst.is_symlink():shutil.copy2(src,dst,follow_symlinks=False)
        manifest.append(key+'  '+f)
    for f in ['tools/llm4robot/legacy_bindings.py','tools/llm4robot/worker.py']:
        if not (target/f).exists():shutil.copy2(P/f,target/f,follow_symlinks=False)
    assert sha(target/'evoprofile.py')==sha(D/'evoprofile.py')
    (target/'source.sha256').write_text('\n'.join(manifest)+'\n')
    subprocess.run(['sha256sum','--quiet','-c','source.sha256'],cwd=target,check=True)
    print(h,len(manifest),sha(target/'source.sha256'))
    (D/'source.sha256').write_bytes((target/'source.sha256').read_bytes())
    shutil.copy2(D/'checklayout.py',target/'checklayout.py')
    (target/'runs/eval').mkdir(exist_ok=True)
for d in ['checks','results','tickets','runs','logs','pending_review']:
    (D/d).mkdir(exist_ok=True)
print('Matched all 10 layouts')
