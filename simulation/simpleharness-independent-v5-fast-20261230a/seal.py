from pathlib import Path as P
import hashlib
assert not P('live').exists()
files=[p for p in P('.').iterdir() if p.suffix in ('.py','.sh','.c') or p.name in ('config.json','manifest.json','initial.json')]
for f in files:
 if f.suffix=='.py':compile(f.read_bytes(),str(f),'exec')
P('frozen.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(files)))

