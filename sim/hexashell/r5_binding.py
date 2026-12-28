"""R5 session extracted from the HexaShell simulation evaluation."""
from dataclasses import asdict, is_dataclass
import json
import time

from hexashell.runtime.episode import Episode, Settings
from hexashell.runtime.session import Session


def public(value):
    if is_dataclass(value):
        value = asdict(value)
    if isinstance(value, dict):
        return {key: public(entry) for key, entry in value.items()
                if key not in {"success", "terminated", "truncated"}}
    if isinstance(value, (tuple, list)):
        return [public(entry) for entry in value]
    return value


class R5Session(Session):
    bench = "llm4robot"
    proxy = "hexashell.benches.r5_proxy"
    deadline_budgets = 1

    def __init__(self, args, robo, backend, note=""):
        super().__init__({"task_name": args.task, "eval_seed": args.seed, "layout": args.layout})
        self.args, self.robo, self.backend, self.note = args, robo, backend, note
        self.cameras = tuple(backend.cameras)

    def record_name(self):
        return f"{self.args.task}_s{self.args.seed}"

    def open(self, settings, rec, attach):
        self.attach = attach
        self.perception = self.backend.sam3 is not None

    @property
    def over(self):
        return self.backend.episode_over()

    @property
    def verdict(self):
        return {"success": bool(self.backend.sim.call(self.backend.solved)), "step": self.step,
                "step_limit": self.step_limit}

    def conclude(self, timeout_s):
        return self.verdict

    @property
    def step(self):
        return self.backend.host.decisions

    @property
    def step_limit(self):
        return self.args.max_decisions

    @property
    def instruction(self):
        return self.backend.instruction

    def start_pictures(self):
        return list(self.frames().items())

    def frames(self):
        return {camera: self.robo.image(camera) for camera in self.cameras}

    def card(self, settings):
        card = (f"# Task card\n\nTask {self.args.task}\n\n{self.instruction}\n\n"
                f"Public cameras: {', '.join(self.cameras)}. "
                f"Native motion decisions used: {self.step} of {self.step_limit}.\n\n"
                f"Initial measured robot state: {public(self.robo.state())}\n")
        if self.note:
            card += "\n## Notes for this task\n\n" + self.note.rstrip() + "\n"
        return card, {"task": self.args.task, "skill": bool(self.note)}

    def dispatch(self, name, args, kwargs):
        if kwargs:
            raise ValueError("Unexpected robot options")
        if name == "look":
            camera, = args
            self.attach("look", self.robo.image(camera), camera)
            return f"Attached {camera}"
        if name == "move_synchronized" and self.args.task != "L3-03":
            raise ValueError("Native synchronized moves are available only on L3-03")
        methods = {
            "state": self.robo.state, "image": self.robo.image, "depth": self.robo.depth,
            "segment": self.robo.segment, "back_project": self.robo.back_project,
            "move_to": lambda arm, xyz, quat: self.robo.move_to(xyz, arm, quat),
            "gripper": self.robo.gripper, "move_synchronized": self.robo.move_synchronized,
        }
        if name not in methods:
            raise ValueError(f"Unknown public robot method {name}")
        return public(methods[name](*args))

    def over_text(self):
        return "The simulator has ended the episode."


def run_policy(args, toolkit, backend, workspace, prompt, images, deadline):
    """Run the original R5 session using the upstream gateway and isolated worker."""
    session = R5Session(args, toolkit.robo, backend)
    remaining = deadline - time.perf_counter()
    if remaining <= 0:
        raise TimeoutError("Simulation initialization used the episode budget")
    settings = Settings(
        api="openai", api_base=args.base_url or "", api_key_file="",
        model=args.model, reasoning_effort=args.reasoning,
        max_turns=40, budget_s=min(900, remaining), request_timeout_s=min(900, remaining),
        skills=False, ladder=False, images_max=20, images_low=14, images_bytes_max=8_000_000,
    )
    if args.smoke:
        # Use the same proxy and Cell path as evaluation. No external model requests.
        script = workspace.parent / "check_camera.py"
        script.write_text(
            "assert robot.image().shape[:2] == robot.depth().shape\n"
            "robot.look('overview')\n"
            "print('R5_RGBD_OK')\n", encoding="utf-8")
        settings.script = str(script)
    episode = Episode(session, settings, args.output / "hexashell")
    episode.run()
    record = episode.rec.dir
    result = json.loads((record / "result.json").read_text())
    end = result["end"]
    status = "error" if end in ("error", "gateway_error") else "finished"
    if args.smoke:
        cells = record / "cells.jsonl"
        rows = [json.loads(line) for line in cells.read_text().splitlines()] if cells.exists() else []
        verified = (end == "finish" and result["robot_calls"].get("look")
                    and len(rows) == 1 and not rows[0]["error"] and "R5_RGBD_OK" in rows[0]["output"])
        status = "engineering_check" if verified else "error"
        end = "rgbd_smoke" if verified else "rgbd_smoke_failed"
    usage = result["tokens"]
    return {
        "runtime": "hexashell", "status": status, "stop_reason": end,
        "hexashell_episode": str(record), "python_cells": result["cells"],
        "model_telemetry": {
            "model_telemetry_source": "HexaShell episode",
            "gpt_successful_responses": 0 if args.smoke else result["turns"],
            "input_tokens": usage.get("prompt"), "output_tokens": usage.get("completion"),
            "cached_input_tokens": usage.get("cached"), "reasoning_output_tokens": usage.get("reasoning"),
        },
    }
