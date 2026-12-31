"""V5 experiment identity. Never read held-out trajectories or pass layout hints to the model."""
import ast
import hashlib
import importlib.util
import json
import os
from pathlib import Path
from unittest.mock import patch

from simpleharness.core.skills import digest, load_skill, MODES
from simpleharness.core.episode import COMMON
from simpleharness.adapters.llm4robot import policy
from .verify import FAST, SIM, stage_i, verify

DATA = SIM / "llm4robot-continual-20261206"
PROTOCOL_SHA = "f1d68dd977f5fd519c8259ddda4d9d83768364fea734e3642d4061d719eaf8ab"
V5_TASKS = ("L3-02", "L3-03")
AH_TASKS = ("L1-04", "L2-01", "L2-02")
TASKS = AH_TASKS + V5_TASKS
AH = SIM / "simpleharness-biforge-ah120-20261228a-7803"
CUPS = ("Use the left arm to place the left cup at the center and release it, then use the right arm "
        "to nest the right cup inside it and release it.\n")


def checked(path, expected):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError(f"Frozen input changed: {path.name}")
    return json.loads(raw)


def reference():
    source = verify()
    cfg = json.loads((FAST / "config.json").read_bytes())
    manifest = json.loads((FAST / "manifest.json").read_bytes())
    protocol = checked(DATA / "protocol.json", PROTOCOL_SHA)
    batch = ast.parse((SIM / "biforge/runs/llm4robot8-20261218/batch.py").read_text())
    goal, = [ast.literal_eval(n.value) for n in batch.body if isinstance(n, ast.Assign)
             and getattr(n.targets[0], "id", None) == "GOAL_CHECK"]
    if tuple(cfg["tasks"]) != V5_TASKS or protocol["model"] != cfg["service"]["model"]:
        raise ValueError("Unexpected V5 tasks or service")
    cases = {}
    for task in V5_TASKS:
        record, = [r for r in protocol["tasks"] if r["task"] == task]
        layouts = checked(DATA / "layouts" / f"{task}.json", record["layout_sha256"])
        if layouts["instruction"] != record["instruction"]:
            raise ValueError("Mismatched task instruction")
        for phase in ("learning", "validation", "layout_sequence"):
            for seed in cfg[phase]:
                key = f"{task}-{seed}"
                row, scene = manifest["rows"][key], manifest["scenes"][key]
                entry, = [item for item in layouts["development"] + layouts["heldout"] if item["seed"] == seed]
                if (key in cases or row["task"] != task or row["seed"] != seed or row["mode"] != "executable"
                        or row["old_pose"] != scene["pose"] or
                        (task == "L3-02" and (row["layout"] != scene["layout"] or
                         scene["profile"] != cfg["nut"]["profile"] or not scene["name"].endswith("_one_turn")))
                        or (task == "L3-03" and not row["layout"] == scene["offset"] == entry["definition"]["offset_x"])):
                    raise ValueError(f"V5 case mismatch {key}")
                cases[key] = dict(suite="december", phase=phase, task=task, seed=seed, instruction=record["instruction"],
                                  reference_scene=scene, definition=entry["definition"],
                                  group=row["group"], registered_mode=row["mode"])
    if set(cases) != set(manifest["rows"]) or set(cases) != set(manifest["scenes"]):
        raise ValueError("Incomplete V5 case set")
    ah = checked(SIM/"simpleharness-ah120-20261228a/config.json",
                 "463337e5bddfa73f37b43d529ce3c072117734ab999a743a680a486fefd10dd3")
    if (tuple(ah["tasks"]) != AH_TASKS or ah["layout_sequence"] != cfg["layout_sequence"]
            or ah["service"] != cfg["service"] or ah["common"] != dict(cfg["common"], R5_SUITE="aligned3")
            or ah["scenes"] != json.loads((AH/"ah_scenes.json").read_bytes())):
        raise ValueError("AH120 and V5 settings disagree")
    instructions = {row["task"]:row["instruction"] for row in protocol["tasks"]}
    instructions["L1-04"] = CUPS
    for task in AH_TASKS:
        for seed in ah["layout_sequence"]:
            key = f"{task}-{seed}"
            scene = ah["scenes"][key]
            if scene["task"] != task or scene["seed"] != seed:
                raise ValueError(f"AH120 case mismatch {key}")
            cases[key] = dict(suite="aligned3", phase="layout_sequence", task=task, seed=seed,
                              instruction=instructions[task], reference_scene=scene)
    return dict(source=source, config=cfg, cases=cases, roots=manifest["roots"], goal_check=goal,
                tasks={t:instructions[t] for t in TASKS})


def simulation_inputs(skill, cfg):
    fields = cfg["common"]
    api = policy.r5.r5_ablation.guide("I", policy.r5.BASE_PROMPT) + policy.EXTRA
    prompt = (COMMON + api).replace("60 motion", fields["R5_MAX_DECISIONS"]+" motion")
    prompt = prompt.replace("900 seconds", fields["R5_POLICY_SECONDS"]+" seconds")
    worker = stage_i()
    return (skill.prompt(prompt), skill.worker_program(worker)) if skill else (prompt, worker)


def condition(ref, task, name, archive=None):
    if task not in TASKS or name not in (*MODES, "root"):
        raise ValueError("Unknown V5 task or condition")
    root = ref["roots"]["root"+task[-1]] if task in V5_TASKS else None
    if name == "root":
        if root is None:
            raise ValueError("AH120 has no V5 evolved root")
        # Only a digest-pinned JSON payload is read from the archive. Execute the
        # verified registry from the checkout, never Python supplied by the archive.
        directory = Path(archive) if archive else FAST
        path = directory/"evolution"/(root["key"]+".json")
        if not path.is_file():
            raise FileNotFoundError(f"Missing V5 root. No fallback to static Skill: {path}")
        checked(path, root["key"])
        spec = importlib.util.spec_from_file_location("v5_registry", FAST/"multi_profile.py")
        registry = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(registry)
        registry.ROOT = directory
        with patch.dict(os.environ, R5_EVOLVE_ARM=root["arm"]):
            skill = registry.skill_for(task, "executable", root["key"])
    else:
        skill = load_skill(task, name)
    prompt, worker = simulation_inputs(skill, ref["config"])
    exact = None if root is None else (digest(prompt), digest(worker)) == (root["prompt"], root["worker"])
    if name == "root" and not exact:
        raise ValueError("V5 root injection differs from archived prompt or worker")
    return skill, dict(condition=name, skill=skill.receipt() if skill else None,
                       simulation_prompt_sha256=digest(prompt), simulation_worker_sha256=digest(worker),
                       matches_archived_simulation_root=exact, reference_key=root["key"] if root else None)


def sim_flags(ref, task, seed, mode):
    """Resolve the frozen suite's original launch flags for a static comparison."""
    case = ref["cases"].get(f"{task}-{seed}")
    if not case or case["phase"] != "layout_sequence":
        raise ValueError("Choose a common evaluation layout, never a learning/validation case")
    folder = AH if task in AH_TASKS else SIM/"biforge"
    spec = importlib.util.spec_from_file_location("frozen_profile", folder/"evoprofile.py")
    profile = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(profile)
    group, = [g for g,m in profile.MODES.items() if m == mode]
    flags = profile.flags(group, task, seed)
    if flags["R5_SUITE"] != case["suite"] or profile.SERVICE != ref["config"]["service"]:
        raise ValueError("Wrong simulation suite or model")
    return flags


def native_policy(args, toolkit, backend, workspace, prompt, images, deadline):
    """Drop-in run_model callback for the already launched, configured R5 simulator."""
    ref = reference()
    task, seed = args.task, args.seed
    mode = os.environ.get("SH_SKILL_MODE", "none")
    flags = sim_flags(ref, task, seed, mode)
    if (any(os.environ.get(k) != v for k,v in flags.items())
            or backend.instruction.strip() != ref["tasks"][task].strip()
            or args.max_decisions != int(flags["R5_MAX_DECISIONS"])
            or args.model != ref["config"]["service"]["model"]
            or args.reasoning != ref["config"]["service"]["reasoning_effort"]):
        raise ValueError("Native simulation inputs differ from the selected static V5 comparison")
    # Native robot, RGB-D, solver, scoring and the planner pipes remain owned by the simulator.
    with patch.object(policy, "load_skill", load_skill):
        return policy.run_policy(args, toolkit, backend, workspace, prompt, images, deadline)
