"""Run a frozen Fast trial only after checking the requested account and prompt."""
import hashlib
import json
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parent
import os
CLIENT = OUT.parent / ('simpleharness-biforge-acd30-20261228a-'+os.environ['ACD_HOST'])
sys.path.insert(0, str(CLIENT))
from experiments import llm4robot_skill_trials as trials

ACCOUNT = 'c5f1cf2f8eb0be57e0f4c2f9e054a73fd323e4aa0fa46ce479faec89e10a5428'
MANIFEST = '8fa4d9f5710503d2d9f2ae471049c7b5bfcdc8b0c7357bc9f4095c7e077527c6'
SERVICE = dict(model='gpt-6.2-sol', reasoning_effort='high', service_tier='priority')


class SinglePlanner(trials.FastPlanner):
    def __init__(self, planner, path):
        super().__init__(planner, path)
        self.directory = path
        if path.name != 'preflight':
            meta = trials.read_json(path / 'skill.json')
            check = trials.read_json(OUT / 'checks.json')[meta['task']][meta['group']]
            if (trials.digest(self.prompt) != check['prompt'] or
                    meta['mode'] != check['mode'] or not meta['fast']):
                raise ValueError('Unverified component prompt')
        if self.model != SERVICE['model'] or self.effort != SERVICE['reasoning_effort']:
            raise ValueError('Model or reasoning effort changed')

    def _rpc(self, method, params):
        if method == 'thread/start':
            result = super()._rpc('account/read', {'refreshToken': False})
            email = (result.get('account') or {}).get('email', '').strip().casefold()
            if hashlib.sha256(email.encode()).hexdigest() != ACCOUNT:
                raise RuntimeError('Account mismatch')
            with (self.directory / 'account-check.jsonl').open('a') as log:
                print(json.dumps({'profile': 'tuojing', 'verified': True}), file=log)
        return super()._rpc(method, params)

    def _receive(self):
        event = super()._receive()
        if event.get('method') == 'thread/tokenUsage/updated':
            params = event.get('params') or {}
            usage = params.get('tokenUsage') or {}
            entry = dict(turn=params.get('turnId'), last=usage.get('last'), total=usage.get('total'))
            with (self.directory / 'usage.jsonl').open('a') as log:
                print(json.dumps(entry), file=log)
        return event


if __name__ == '__main__':
    trials.FastPlanner = SinglePlanner
    trials.main()
