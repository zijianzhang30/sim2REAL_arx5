"""Settings for five paired layouts in the non-evolving A-H comparison."""
import os

TASKS = ('L1-04','L2-01','L2-02')
SEEDS = (73006, 73007, 73008, 73100, 73101)
MODES = dict(zip('ABCDEFGH', ('none','procedure','physical','recovery','executable',
                              'physical_only','recovery_only','helpers_only'), strict=True))
SERVICE = dict(model='gpt-6.2-sol', reasoning_effort='high', service_tier='priority')
COMMON = dict(SH_HARNESS='shared-v1', R5_STAGE='I', R5_POLICY_TURNS='40',
              R5_MAX_DECISIONS='120', R5_POLICY_SECONDS='4800', R5_GENERAL='1',
              R5_ZERO_SHOT='1', R5_GOAL_CHECK='1', R5_SUITE='aligned3')
def profile(task, seed):
    if task not in TASKS or seed not in SEEDS:
        raise ValueError('Unregistered evaluation task or layout')
    return dict(R5_DEV_SEED=str(seed),R5_CONTACT_PROFILE='stock',R5_NUT_START='original')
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
