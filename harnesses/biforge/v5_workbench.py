"""Recorded V5 Base Harness first decision on a disabled, stationary R5 pair."""
import argparse
import json
import os
from pathlib import Path
from threading import Event
import time

from aspire_review import ARM_FRAMES
from . import r5_capture as reader, v5
from .paired import check_observation
from .v5_station import Snapshot, StationWorld

# Recorder names follow the original bench profiles. Model names follow task arms.
VIDEO = {"overview":"overview", "left_wrist":"right_wrist", "right_wrist":"left_wrist"}
CAMERAS = {"overview":("cameras/external","/dev/video24"),
           "left_wrist":("arms/left/camera","/dev/video20"),
           "right_wrist":("arms/right/camera","/dev/video10")}


def passive(station, world):
    rows = reader.state(station, world, include_command=True)
    if any(row["mode"] != "disabled" for row in rows.values()):
        raise RuntimeError("Disabled stationary arms required")
    return rows


class PassiveSnapshot(Snapshot):
    def __init__(self, station, world, out):
        self.arm = self.frame = self.last_confirmed = self.current = None
        self.motion, self.attempts, self.source = False, 0, "disabled_workbench"
        out.mkdir()
        before = passive(station, world)
        seen, images = {}, {}
        for iteration in range(2):
            if iteration:
                time.sleep(.08)
            for name, (endpoint, device) in CAMERAS.items():
                data, headers = reader.get(endpoint+"/frame.jpg")
                seq = int(headers["X-Frame-Id"])
                if headers["X-Camera-Device"] != device or seq <= seen.get(name, -1):
                    raise ValueError(f"Wrong or stale camera: {name}")
                seen[name] = seq
                if iteration:
                    path = out/(name+".jpg")
                    path.write_bytes(data)
                    images[name] = str(path)
        after = passive(station, world)
        reader.steady([before, after])
        stamp = time.time_ns()
        arms = {}
        for arm, row in after.items():
            tcp = row["tcp"]
            xyz, q = world.convert(arm, tcp["xyz"], tcp["quat_wxyz"], to_base=True)
            arms[arm] = dict(channel=reader.CHANNEL[arm], frame=ARM_FRAMES[arm],
                tcp_position_m=xyz, tcp_quaternion_wxyz=q, joints_deg=row["joints"],
                gripper_measured_normalized=row["measured"], gripper_command_normalized=row["command"],
                # Absolute normalized proposal space of paired Bench, never a motor limit.
                gripper_next_opening_bounds=[0., 1.])
        obs = dict(observation_id=f"disabled-{stamp}", timestamp_s=stamp/1e9,
                   state=arms, camera_mode="rgb", images=images)
        check_observation(obs, None, set())
        self._capture(obs)
        v5.write(out/"capture.json", dict(source=self.source, observation_id=obs["observation_id"],
                                        frame_ids=seen, before=before, after=after))


def video_index(recording):
    views = {}
    if recording["status"] != "verified" or recording["errors"]:
        raise ValueError("Unverified recording")
    for name, key in VIDEO.items():
        row = recording["statistics"][key]
        if (row["device"] != CAMERAS[name][1] or row["verified_packets"] != row["frames"]
                or row["fresh"] < 3):
            raise ValueError("Invalid recording or unexpected task camera")
        views[name] = dict(file=f"recording/{key}.mp4", device=row["device"],
                           frames=row["frames"], duplicates=row["duplicates"],
                           duration_s=row["frames"]/recording["fps"])
    return views


def metrics(result, recording):
    usage = result.get("token_usage") or {}
    views = video_index(recording)
    return dict(phase="first_decision_preview", motion="no_dispatch", physical_completion=None,
                task=result["task"], condition="none", model_calls=result["model_calls"],
                service=result["service"], policy_wall_s=result["policy_wall_s"],
                model_request_wall_s=result["model_request_wall_s"], server_inference_time_s=None,
                input_tokens=usage.get("inputTokens"), output_tokens=usage.get("outputTokens"),
                cached_input_tokens=usage.get("cachedInputTokens"),
                reasoning_output_tokens=usage.get("reasoningOutputTokens"),
                total_tokens=usage.get("totalTokens"), candidates=result["candidate_count"],
                dispatched_actions=result["dispatched_actions"], videos=views, fps=recording["fps"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task", choices=v5.TASKS, required=True)
    p.add_argument("--station", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    from bench_video import TrialVideo
    import bench_video
    station, out = args.station.resolve(), args.output.resolve()
    if Path(bench_video.__file__).resolve() != station/"bench_video.py":
        raise RuntimeError("Set PYTHONPATH to the attended station directory")
    os.umask(0o077)
    ref = v5.reference()
    world = StationWorld(station)
    passive(station, world)
    out.mkdir(parents=True, exist_ok=False)
    folder = out/"recording"
    folder.mkdir()
    v5.write(out/"transforms.json", world.evidence)
    skill, _ = v5.export(ref, args.task, "none", out/args.task)
    fault = Event()
    with TrialVideo(folder, fault.set) as recorder:
        snap = PassiveSnapshot(station, world, out/"capture")
        recorder.check()
        result = v5.preview(ref, args.task, skill, out/args.task, snap, world, model=True)
        recorder.check()
        passive(station, world)
    if fault.is_set():
        raise RuntimeError("Recorder fault")
    summary = metrics(result, json.loads((folder/"recording.json").read_bytes()))
    v5.write(out/"episode_metrics.json", summary)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == "__main__":
    main()
