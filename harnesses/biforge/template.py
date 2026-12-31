"""Export the exact static simulation and RGB Cell inputs for a side-by-side diff."""
import argparse
import json
from pathlib import Path

from simpleharness.adapters.llm4robot import policy
from simpleharness.core.episode import COMMON
from simpleharness.core.skills import MODES, digest, load_skill

from .client import BiForgeClient
from .runner import ACTIONS, BUDGET, SERVICE, SETTINGS, TURNS, guide
from .verify import stage_i, verify
from .worker import program


def export(task, mode, output):
    source = verify()
    skill = load_skill(task, mode)
    sim = policy.r5.r5_ablation.guide("I", policy.r5.BASE_PROMPT) + policy.EXTRA
    sim = sim.replace("40 Cells", f"{TURNS} Cells").replace("60 motion", f"{ACTIONS} motion")
    sim = sim.replace("900 seconds", f"{BUDGET} seconds")
    script = stage_i()
    variants = {"simulation": (sim, skill.worker_program(script) if skill else script)}
    for world in (False, True):
        variants["arx5-world" if world else "arx5-base"] = guide(task, world), program(world, skill)
    output.mkdir(parents=True, exist_ok=False)
    hashes = {}
    for label, (api, worker) in variants.items():
        prompt = skill.prompt(COMMON+api) if skill else COMMON+api
        hashes[label] = dict(guide_sha256=digest(prompt), worker_sha256=digest(worker))
        (output / f"{label}.txt").write_text(prompt)
        (output / f"{label}.py").write_text(worker)
    meta = dict(task=task, instruction=BiForgeClient.tasks[task], source=source, mode=mode,
                skill=skill.receipt() if skill else None, reference=SETTINGS,
                service=SERVICE, hashes=hashes, preflight_only=task == "L3-03")
    (output / "comparison.json").write_text(json.dumps(meta, indent=2)+"\n")
    return meta


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=sorted(BiForgeClient.tasks), required=True)
    parser.add_argument("--skill-mode", choices=MODES, default="none")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(export(args.task, args.skill_mode, args.output)["hashes"], indent=2))
