from protocol import *
from multi_profile import FIELDS
ARM = "J"
OUT=D/"runs"
from skill_feedback import development_success, guide_for
def shorten(v,n):
    text=v if isinstance(v,str) else json.dumps(v,separators=(',',':'))
    return text if len(text)<=n else text[:n//3]+' ... '+text[-(n-n//3):]
def packet(records,skill):
    imgs=[]; obsids=set(); episodes=[]
    for idx,a in enumerate(records):
        name='AB'[idx]
        d=OUT/a['run']
        stream=[json.loads(v) for v in (d/'turns.jsonl').read_text().splitlines()]
        observations=[z['observation'] for z in stream if 'observation' in z]
        codes={z['turn']:z['code'] for z in stream if 'code' in z}
        steps=[]
        for i,o in enumerate(observations):
            num=o['turn']
            ref=f'{name}-{num:02}'
            obsids.add(ref)
            entry=dict(id=ref,step=o['state']['step'],jaw=o['state']['opening'],tcp=o['state']['tcp'],
                    public_output=shorten(o.get('output',''),800),previous_event=shorten(o['state'].get('last_event'),230),
                    following_cell=shorten(codes.get(num,''),475))
            view=d/f'view-{num:03}.png'
            if i in {0,len(observations)//2,len(observations)-1} and view.is_file():
                imgs.append(view.read_bytes());entry['overview_image_number']=len(imgs)
            steps.append(entry)
        episodes.append(dict(label=name,instruction=observations[0]['instruction'],success=development_success(d,a),observations=steps))
    return episodes,imgs,obsids
