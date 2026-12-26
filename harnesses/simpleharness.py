"""SimpleHarness R5 Cell dispatch for attended RGB feedback."""
from .cells import PhysicalCells


class SimpleHarness(PhysicalCells):
    def dispatch(self, op, args):
        methods = {"state": self.state, "image": self.image, "move": self.move,
                   "gripper": self.gripper}
        if op not in methods:
            raise ValueError(f"Unsupported real SimpleHarness operation: {op}")
        result = methods[op](*args)
        if op in ("move", "gripper"):
            return dict(result, ok=result["reached"])
        return result

    def calibrated_observations(self, reader, *, observation_id, to_common_frame,
                                frame_times_s, cameras, now_s, measured_gaps_m=None):
        """Feed the external RealObservations reader with a caller-calibrated RGB packet.

        to_common_frame(side, arm_state) must transform both TCPs into the same frame as
        the calibrated cameras. All acquisition times must share the host's clock.
        """
        from simpleharness.calibrated_views import View

        current = self.client.current
        if current is None or current.observation_id != observation_id:
            raise ValueError("Use the current synchronized snapshot")
        if set(cameras) != set(self.client.frames) or set(frame_times_s) != set(cameras):
            raise ValueError("Each RGB view needs calibration and its own capture time")
        views = {name: View(camera, self.image(name), frame_times_s[name], observation_id)
                 for name, camera in cameras.items()}
        arms = {}
        for arm in ("left", "right"):
            measured = getattr(current, arm)
            xyz, quat = to_common_frame(arm, measured)
            arms[arm] = {"xyz": xyz, "quat_wxyz": quat,
                         "command": measured.gripper_command_normalized,
                         "measured_gap_m": (measured_gaps_m or {}).get(arm)}
        return reader.read(arms, views, time_s=current.timestamp_s, now_s=now_s)
