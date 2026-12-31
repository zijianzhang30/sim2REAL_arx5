"""Restore native L1 variants and registered L2 translations without altering evaluation."""
from contextlib import contextmanager,ExitStack
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
import json, os
from hashlib import sha256
from evoprofile import TASKS,SEEDS,check_case
from layouts import digest,poses
from robot_tasks import initial_layout
from robot_tasks.tasks.bench import initial_placement as ip
from types import SimpleNamespace
root=Path(os.environ['PYRUALEAN_JOB_ROOT'])
ref=Path(os.environ['R5_REFERENCE'])
PROF='l1_xy_random_p03_20261018'
read=lambda p:json.loads(p.read_bytes())
sha=lambda p:sha256(p.read_bytes()).hexdigest()
@contextmanager
def aligned(resolve,task,seed):
    check_case(task,seed)
    assert task in TASKS and seed in SEEDS
    with ExitStack() as context:
        if task=='L1-04':
            idx=SEEDS.index(seed)+1
            update=dict(initial_placement_profile=PROF,initial_placement_variant=idx)
            profile=ip.PROFILES[PROF]
            variants=read(profile)['tasks'][task]['variants']
            variant,=[r for r in variants if r['variant']==idx]
            label=f'{PROF}-{idx}'
            layout_hash=sha(profile)
            translation={r['paths'][0]:r['delta_m'] for r in variant['groups']}
        else:
            f=ref/'layouts'/f'{task}.json'
            record,=[x for x in read(ref/'protocol.json')['tasks'] if x['task']==task]
            assert sha(f)==record['layout_sha256']
            cases=read(f)
            case,=[x for x in cases['development']+cases['heldout'] if x['seed']==seed]
            label=case['layout']
            update=dict(initial_layout=label)
            sample=read(ref/'runs/eval'/f'{task}_development-03-s73002-a1'/'initial_layout.json')
            assert sample.pop('sha256')=={'L2-01':'219c9621a14ca88d3b659851d75219324a535a4ec2445bb47dead15ea3bd9e5f','L2-02':'78d372c5ea738c746e7fee1626eb4e554a613666ba1cf266722da15631306f71'}[task]
            assert sample['task_id']==task and sample['base_runtime_sha256']==case['runtime_sha256']
            op,=sample['operations']
            assert op['yaw_deg']==case['definition']['yaw']==0
            assert set(op['roots'])==({'/World/L2/marker','/World/L2/support_box'} if task=='L2-01' else {'/World/L2/'+x for x in ['lower_book','middle_book','upper_book','support_box']})
            translation=op['translation_world_m']=case['definition']['translation']
            assert translation[2]==0 and 0<max(map(abs,translation))<=.012
            sample['name']=label
            layout_hash=sample['sha256']=sha256(json.dumps(sample,sort_keys=True,allow_nan=False).encode()).hexdigest()
            original=initial_layout.layout
            def choose(raw):
                return sample if raw.get('initial_layout')==label and raw['id']==task else original(raw)
            context.enter_context(patch.object(initial_layout,'layout',choose))
        def selected(name,**kwargs):
            assert name==task
            spec,c=resolve(task,**kwargs)
            selected.base=initial_layout.scene_record(c.raw['task'])
            selected.config_sha=sha(spec.default_config)
            return spec,replace(c,raw={**c.raw,'task':{**c.raw['task'],**update}})
        def verify(c,output=None):
            raw=c.raw['task']
            assert c.seed==seed and all(raw[k]==v for k,v in update.items())
            row=initial_layout.scene_record(raw)
            ph=digest(poses(row))
            assert ph!=digest(poses(selected.base))
            if task!='L1-04':
                assert ph==case['pose_sha256'] and selected.config_sha==case['config_sha256'] and row['runtime_sha256']==case['runtime_sha256'],(task,ph,case['pose_sha256'],selected.config_sha,case['config_sha256'])
            dst={x['path']:x['pose'] for x in list(row['tracked'].values())+row['fixtures']}
            for item in list(selected.base['tracked'].values())+selected.base['fixtures']:
                shift=translation if task!='L1-04' else translation[item['path']]
                assert all(abs(a+d-b)<1.e-7 for a,b,d in zip(item['pose'][:3],dst[item['path']][:3],shift))
            result=dict(task=task,seed=seed,pose=ph,layout=layout_hash,name=label,update=update,translation=translation,poses=poses(row),config=selected.config_sha)
            if output is not None:
                assert result==read(root/'ah_scenes.json')[f'{task}-{seed}']
                output.with_suffix('.verified_layout.json').write_text(json.dumps(result,sort_keys=True)+'\n')
            return result
        selected.verify=verify
        yield selected
