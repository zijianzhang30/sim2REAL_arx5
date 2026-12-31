"""Settings for five paired layouts in the non-evolving A-H comparison."""
import os

TASKS = ('L3-02', 'L3-03')
SEEDS = (73006, 73007, 73008, 73100, 73101)
MODES = dict(zip('ABCDEFGH', ('none','procedure','physical','recovery','executable',
                              'physical_only','recovery_only','helpers_only'), strict=True))
SERVICE = dict(model='gpt-6.2-sol', reasoning_effort='high', service_tier='priority')
COMMON = dict(SH_HARNESS='shared-v1', R5_STAGE='I', R5_POLICY_TURNS='40',
              R5_MAX_DECISIONS='120', R5_POLICY_SECONDS='4800', R5_GENERAL='1',
              R5_ZERO_SHOT='1', R5_GOAL_CHECK='1', R5_SUITE='december')
GRIP = dict(profile='grip_v1',static_friction=1.2,dynamic_friction=1.0,
            engagement_m=0.0015,start='one_turn',finger_colliders=4,
            asset_sha256='849f3748d1689c06ef356ee0288263511e4e1362b1d0f6e18dc3f1eeff6a2605')
def profile(task, seed):
    if task not in TASKS or seed not in SEEDS:
        raise ValueError('Unregistered evaluation task or layout')
    nut = task == 'L3-02'
    return dict(R5_DEV_SEED=str(seed), R5_CONTACT_PROFILE=GRIP['profile'] if nut else 'stock',
                R5_NUT_START=GRIP['start'] if nut else 'original',R5_SUITE='december')
def flags(arm, task, seed):
    return {**COMMON, **profile(task, seed), 'SH_SKILL_MODE': MODES[arm], 'R5_PROC_ID':'baseline'}
def check_case(task, seed):
    arm = next((k for k,v in MODES.items() if v == os.environ.get('SH_SKILL_MODE')), None)
    if not arm or any(os.environ.get(k)!=v for k,v in flags(arm,task,seed).items()):
        raise ValueError('Mismatched comparison configuration')
def skill_for(task, mode=None, key=None):
    from simpleharness.core.skills import load_skill
    chosen = os.environ['SH_SKILL_MODE']
    if task not in TASKS or chosen not in MODES.values() or mode not in (None,chosen):
        raise ValueError('Mismatched ablation arm')
    if key not in (None,'baseline') or os.environ.get('R5_PROC_ID') != 'baseline':
        raise ValueError('Expected frozen initial skill')
    return load_skill(task, chosen)
