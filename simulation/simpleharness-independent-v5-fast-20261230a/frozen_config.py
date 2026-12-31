"""Settings for the depth experiment on the original five layouts."""
import os

TASKS = ('L3-02', 'L3-03')
SEEDS = (73000, 73001, 73002, 73003, 73004, 73005, 73006, 73007, 73008, 73100, 73101)
MODES = dict(zip('ABCDEFGH', ('none','procedure','physical','recovery','executable',
                              'physical_only','recovery_only','helpers_only'), strict=True))
SERVICE = dict(model='gpt-6.2-sol', reasoning_effort='high', service_tier='priority')
COMMON = dict(SH_HARNESS='shared-v1', R5_STAGE='I', R5_POLICY_TURNS='40',
              R5_MAX_DECISIONS='120', R5_POLICY_SECONDS='4800', R5_GENERAL='1',
              R5_ZERO_SHOT='1', R5_GOAL_CHECK='1', R5_SUITE='december')
GRIP = dict(profile='grip_v1',static_friction=1.2,dynamic_friction=1.0,
            engagement_m=0.0015,start='one_turn',finger_colliders=4,
            asset_sha256='849f3748d1689c06ef356ee0288263511e4e1362b1d0f6e18dc3f1eeff6a2605')
