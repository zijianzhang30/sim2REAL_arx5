"""Recover only the controller's public trace and the three learner views."""
from protocol import *
import io
from PIL import Image
def reconstruct(native,target,verify_against=None):
    rows=[json.loads(line) for line in (native/'cells.jsonl').read_text().splitlines()]
    observations=[r['observation'] for r in rows if 'observation' in r]
    assert len(observations)==read(native/'generation.json')['turns']
    assert len(observations)>1
    steps={r.get('step',0):r['observation'] for r in map(json.loads,(native/'episode.jsonl').read_text().splitlines()) if 'observation' in r}
    if verify_against:
        original=list(map(json.loads,(verify_against/'turns.jsonl').read_text().splitlines()))
        assert [r['observation'] for r in original if 'observation' in r]==observations
        raw={r['turn']:r['code'] for r in original if 'code' in r}
    data=[];sources=[]
    for j,o in enumerate(observations):
        n=o['turn']
        assert n==j+1
        code=(native/'workspace'/f'cell_{n:03}.py').read_text()
        if verify_against:assert raw[n].strip()==code
        data.extend([dict(turn=n,observation=o),dict(turn=n,code=code)])
        if j not in (0,len(observations)//2,len(observations)-1):continue
        dec=o['state']['decisions']
        step=steps[dec]
        assert step['time_s']==o['state']['time_s']
        item,=[x for x in step['rgb'] if x['camera']=='overview']
        path=native/item['path']
        assert path.parent==native/'frames/overview'
        im=Image.open(path)
        im.thumbnail((896,672))
        temp=io.BytesIO()
        im.save(temp,'JPEG',quality=90)
        temp.seek(0)
        im=Image.open(temp);im.thumbnail((640,480))
        name=f'view-{n:03}.png'
        if verify_against:
            ref=Image.open(verify_against/name)
            assert im.size==ref.size and im.tobytes()==ref.tobytes(),(name,im.size,ref.size)
        else:im.save(target/name)
        sources.append(dict(turn=n,step=dec,path=item['path'],sha256=sha(path.read_bytes())))
    if not verify_against:
        (target/'turns.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in data))
        put(target/'source.json',dict(native=str(native),cells=sha((native/'cells.jsonl').read_bytes()),views=sources,code='executed cells without outer whitespace'))
    return len(observations)
