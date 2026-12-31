"""Offline fingerprints for the two source bundles and the v5 evaluation driver."""
import hashlib
import json
import os
from pathlib import Path
from unittest.mock import patch

from simpleharness._paths import ROOT
from simpleharness.adapters.llm4robot import policy
from simpleharness.core.episode import adapter_digest, core_digest
from simpleharness.core.skills import digest

SIM = Path(__file__).resolve().parents[2] / "simulation"
FAST = SIM / "simpleharness-independent-v5-fast-20261230a"
MANIFESTS = {
    "biforge/source.sha256": "da0812e70e6073327174ee046b51558ddafadfb95f9490d7410e459a01f412e9",
    "simpleharness-biforge-ah120-20261228a-7803/source.sha256":
        "aea2066ff4a9d24fb5ba65bab614d00caf00d5821ccbbb2d1d80daec2a6652ef",
    f"{FAST.name}/frozen.sha256": "f9d5756926e83f634796b9d227978f0b70cc119e59ae4ce18967863a4e46f161",
}
CORE = "ba6a0d0f7f390a19a9e942cfa4ec059a3810dd766dd70aeb56d1e57bae158bc5"
ADAPTER = "7ad3b53c4036f6dfdafb6a1a4aeafd671c52da7bc4907e8a8bc0aeacc1fdfe01"
WORKER = "b41bffcb9c477720b82ba69ea40926f39f528b190e2d6fa50df7371f32cdc9cc"


def stage_i():
    with patch.dict(os.environ, {"R5_STAGE": "I"}, clear=True):
        return policy.program()


def verify():
    if ROOT.resolve() != SIM / "biforge":
        raise RuntimeError("Wrong simpleharness import. Use the checkout root.")
    counts = {}
    for name, expected in MANIFESTS.items():
        path = SIM / name
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Manifest changed: {name}")
        lines = path.read_text().splitlines()
        for line in lines:
            sha, relative = line.split(maxsplit=1)
            file = path.parent / relative
            if hashlib.sha256(file.read_bytes()).hexdigest() != sha:
                raise ValueError(f"File changed: {file}")
        counts[name] = len(lines)
    actual = core_digest(), adapter_digest("llm4robot"), digest(stage_i())
    if actual != (CORE, ADAPTER, WORKER):
        raise ValueError("R5 code differs from the 7803 baseline")
    return dict(manifests=counts, core_sha256=CORE, adapter_sha256=ADAPTER,
                stage_i_no_skill_worker_sha256=WORKER)


if __name__ == "__main__":
    print(json.dumps(verify(), indent=2))
