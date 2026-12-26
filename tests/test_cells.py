"""Contract tests on the real protocol-v2 host with mock RGB and actuators."""
import json
from time import monotonic

import pytest

from harnesses.__main__ import METHODS, preflight
from harnesses.hexashell import HexaShell
from harnesses.simpleharness import SimpleHarness
from harnesses.review_client import ReviewClient
from test_real_pyrualean import mock_host


def session(path, **options):
    return ReviewClient(path, arm="right", task="L3-04", **options)


@pytest.mark.parametrize("method", METHODS)
def test_preflight_is_always_read_only(method, socket_dir):
    with mock_host(socket_dir) as (socket, requests, actuate):
        folder = socket_dir / method
        preflight(method, ["--socket", str(socket), "--arm", "right", "--task", "L3-04",
                           "--output", str(folder)])
        info = json.loads((folder / "preflight.json").read_text())
        assert info["channel"] == "can0"
        assert info["frame"] == "right_base"
        assert info["client_motion_enabled"] is False
        assert len(list((folder / "initial").glob("*.png"))) == 3
        assert [r.tool for r in requests] == ["capabilities", "observe"]
        actuate.assert_not_called()


def test_cell_interfaces_and_fail_closed(socket_dir):
    with mock_host(socket_dir) as (socket, requests, actuate):
        client = session(socket)
        hexa = HexaShell(client)
        state = hexa.dispatch("state", (), {})
        assert state["tcp"]["right"]["frame"] == "right_base"
        assert hexa.dispatch("image", ("overview",), {}).shape == (8, 8, 3)
        simple = SimpleHarness(client)
        assert simple.dispatch("state", [])["observation_id"] != state["observation_id"]
        assert simple.dispatch("image", ["left_wrist"]).shape == (8, 8, 3)
        with pytest.raises(ValueError):
            hexa.dispatch("depth", ("overview",), {})
        with pytest.raises(ValueError):
            simple.dispatch("sync", [None, None])
        with pytest.raises(PermissionError):
            hexa.dispatch("gripper", ("right", .65), {})
        actuate.assert_not_called()


def test_real_arm_role_and_attended_budget(socket_dir):
    with mock_host(socket_dir) as (socket, requests, actuate):
        client = session(socket, motion=True, max_actions=1)
        client.deadline = monotonic() + 30
        with pytest.raises(ValueError):
            SimpleHarness(client, review=lambda *args: "check")
        opts = dict(review=lambda *args: "checked mock clearance", confirmed_frame="right_base")
        hexa = HexaShell(client, **opts)
        simple = SimpleHarness(client, **opts)
        state = hexa.dispatch("state", (), {})
        with pytest.raises(ValueError):
            hexa.dispatch("move_to", ("left", [.1, .2, .3], None), {})
        with pytest.raises(ValueError):
            simple.dispatch("move", ["right", [1, 2, 3], [0, 0, 0, 0]])
        with pytest.raises(ValueError):
            simple.dispatch("move", ["right", [1, 2, float("nan")], None])
        result = simple.dispatch("move", ["right", [.1, .2, .3], None])
        assert result["ok"] and result["status"] == "review_completed"
        assert requests[-1].arguments["observation_id"] == state["observation_id"]
        assert requests[-1].arguments["target_pose"]["frame"] == "right_base"
        assert hexa.dispatch("gripper", ("right", .65), {})["status"] == "action_budget"
        actuate.assert_called_once()


def test_operator_decline_and_unknown_outcome(socket_dir):
    with mock_host(socket_dir, unknown=True) as (socket, requests, actuate):
        client = session(socket, motion=True, max_actions=3)
        client.deadline = monotonic() + 30
        h = HexaShell(client, review=lambda *args: None, confirmed_frame="right_base")
        h.state()
        with pytest.raises(PermissionError):
            h.dispatch("gripper", ("right", .65), {})
        actuate.assert_not_called()
        h.review = lambda *args: "mock clearance"
        assert h.dispatch("gripper", ("right", .65), {})["status"] == "outcome_unknown"
        h.state()
        with pytest.raises(RuntimeError):
            h.dispatch("gripper", ("right", .65), {})
        actuate.assert_called_once()


def test_no_automatic_dual_arm_handoff(socket_dir):
    with pytest.raises(ValueError, match="L2-01"):
        ReviewClient(socket_dir / "unused", arm="right", task="L2-01", motion=True, max_actions=1)


def test_budget_and_operator_review_expiry(socket_dir):
    with mock_host(socket_dir) as (socket, _, actuate):
        client = session(socket, motion=True, max_actions=2)
        client.deadline = monotonic() + 20

        def late_review(*args):
            client.deadline = monotonic() - 1
            return "too late"

        h = SimpleHarness(client, review=late_review, confirmed_frame=client.frame)
        h.dispatch("state", [])
        with pytest.raises(RuntimeError, match="timeout"):
            h.dispatch("gripper", ["right", .65])
        assert client.stopped.is_set()
        actuate.assert_not_called()


def test_operator_review_replaced_observation(socket_dir):
    with mock_host(socket_dir) as (socket, _, actuate):
        client = session(socket, motion=True, max_actions=2)
        client.deadline = monotonic() + 20

        def new_capture(*args):
            client.observe()
            return "unexpected new observation"

        h = HexaShell(client, review=new_capture, confirmed_frame=client.frame)
        h.state()
        with pytest.raises(PermissionError):
            h.dispatch("gripper", ("right", .65), {})
        actuate.assert_not_called()


def test_unknown_request_fails_before_any_new_action(socket_dir):
    with mock_host(socket_dir) as (sock, _, actuate):
        client = session(sock, motion=True, max_actions=2)
        client.deadline = monotonic() + 30
        client.observe()
        from unittest.mock import patch
        with patch("harnesses.review_client.host_call", side_effect=ConnectionError):
            with pytest.raises(ConnectionError):
                client.execute_tool("cap_set_gripper", {"position": .65, "note": "mock"})
        assert client.stop_reason == "outcome_unknown"
        assert not client.in_flight.is_set()
        actuate.assert_not_called()
