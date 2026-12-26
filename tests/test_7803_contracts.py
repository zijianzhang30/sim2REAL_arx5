"""Exercise the optional upstream callers with synthetic feedback only."""
import numpy as np
import pytest

from harnesses.hexashell import HexaShell
from harnesses.simpleharness import SimpleHarness
from harnesses.review_client import ReviewClient
from test_real_pyrualean import mock_host


def test_hexashell_upstream_robot(socket_dir):
    pytest.importorskip("hexashell.benches.r5_proxy")
    with mock_host(socket_dir) as (sock, requests, actuate):
        client = ReviewClient(sock, arm="right", task="L3-04")
        images = []
        robot = HexaShell(client, attach=lambda op, frame, name: images.append((op, frame.shape, name))).bind_proxy()
        assert robot.state()["motion_arm"] == "right"
        robot.look("overview")
        assert images == [("look", (8, 8, 3), "overview")]
        with pytest.raises(ValueError):
            robot.depth()
        with pytest.raises(PermissionError):
            robot.move_to("right", [.1, .2, .3])
        actuate.assert_not_called()


def test_simpleharness_upstream_observation_checks(socket_dir):
    module = pytest.importorskip("simpleharness.real_observations")
    from simpleharness.geometry import Camera

    reader = module.RealObservations(max_age_s=.1, max_skew_s=.02, empty_m=.005, drop_m=.012)
    with mock_host(socket_dir) as (sock, _, actuate):
        adapter = SimpleHarness(ReviewClient(sock, arm="right", task="L3-04"))
        feedback = adapter.dispatch("state", [])
        clock = feedback["time_s"]
        camera = Camera(np.eye(3), np.eye(4), 8, 8)
        # The mock host has one synthetic reference frame for this test.
        def mock_transform(side, arm):
            return arm.tcp_position_m, arm.tcp_quaternion_wxyz
        sample = dict(observation_id=feedback["observation_id"], to_common_frame=mock_transform,
                      cameras={k:camera for k in feedback["cameras"]},
                      frame_times_s={k:clock for k in feedback["cameras"]}, now_s=clock)
        state, views = adapter.calibrated_observations(reader, **sample)
        assert state["read_only"] and state["left"]["gap"] is None
        assert set(views.images) == set(feedback["cameras"])
        with pytest.raises(ValueError):
            adapter.calibrated_observations(reader, **sample)
        with pytest.raises(ValueError):
            adapter.calibrated_observations(reader, **dict(sample, observation_id="stale"))
        actuate.assert_not_called()
