"""Attended single-target V5 to paired Bench v3. No SDK, enable or reset commands."""
from copy import deepcopy
from math import dist
import json
import os
from pathlib import Path
from time import monotonic, time

from aspire_review import ARM_FRAMES
from tools.aspire_system2_mcp import host_call
from simpleharness.adapters.llm4robot import policy, r5, r5_sweep
from simpleharness.core.episode import plain

from ..review_client import ReviewClient
from .controller import Controller
from .paired import PROFILE, check_observation, readback
from .v5_receipts import planning_refusal, require_images, validate_receipt
from .v5_station import proposal

TASK = "L1-04"
MAX_AGE = 120.  # bench_motion.OBSERVATION_MAX_AGE_S


class Halt(RuntimeError):
    """Terminal condition. Never retry a possibly issued command."""


class Peer:
    def __init__(self, socket, station, recorder, cancel):
        self.socket, self.station = socket, station
        self.recorder, self.cancel = recorder, cancel
        self.identity = self._identity()
        self.folder = None

    def _identity(self):
        p = self.socket
        if (p.parent.is_symlink() or p.parent.stat().st_mode & 0o077
                or p.parent.stat().st_uid != os.getuid() or p.is_symlink()
                or not p.is_socket() or p.stat().st_uid != os.getuid()):
            raise Halt("Expected private local Bench socket")
        stat = p.stat()
        return stat.st_dev, stat.st_ino

    def check(self):
        self.recorder.check()
        if self.cancel.is_set() or self._identity() != self.identity:
            raise Halt("Session interrupted or host changed")
        info = host_call(self.socket, "capabilities", {})
        if (info.get("ok") is not True or info.get("protocol") != 3
                or info.get("motion_frames") != ARM_FRAMES or info.get("motion_profile") != PROFILE
                or info.get("motion_enabled") is not True):
            raise Halt("Expected the attended, motion-enabled v3 Bench host")
        self.recorder.check()

    def verify_source(self, obs):
        paths = [Path(p) for p in obs["images"].values()]
        folder = paths[0].resolve().parent
        if (folder.parent != (self.station/"analysis/hosts").resolve()
                or any(p.is_symlink() or p.resolve().parent != folder for p in paths)
                or self.folder not in (None, folder)):
            raise Halt("Observation is not from the same station session")
        self.folder = folder

    def call(self, tool, args):
        if tool not in ("observe", "v3.cap_move_to_pose", "v3.cap_set_gripper"):
            raise Halt("Unsupported Bench operation")
        self.recorder.check()
        if self.cancel.is_set() or self._identity() != self.identity:
            raise Halt("Host or recording changed")
        return host_call(self.socket, tool, args)


def fresh(obs):
    token = obs["observation_id"]
    if (not token.isdecimal() or abs(int(token)/1e9-obs["timestamp_s"]) > 1e-5
            or not 0 <= time()-obs["timestamp_s"] < MAX_AGE):
        raise Halt("Observation expired or not a native v3 capture")


def geometry():
    hand = json.loads((r5.R5_DIR/"r5_hand.json").read_bytes())
    hand["body"] = json.loads((r5.R5_DIR/"r5_body.json").read_bytes())
    return hand


def clearance(state, geom):
    sweep = r5_sweep.Sweep(geom["body"], geom, state)
    report = sweep.preview([(None,None)])
    pairs = {}
    for i, arm in enumerate(r5_sweep.ARMS):
        shape, _ = sweep.shape(i, sweep.reach[i].joints)
        _, pair = r5_sweep._minimum(shape, shape, (.05, None))
        pairs[arm] = pair
    return plain(dict(report, closest_self_groups=pairs))


class Feed:
    """Only the paired bridge below can submit a request. No inherited v2 transport."""
    _capture = ReviewClient._capture
    save_snapshot = ReviewClient.save_snapshot
    artifact = ReviewClient.artifact
    tool_error = ReviewClient.tool_error

    def __init__(self, peer, limits, cancel):
        self.peer, self.stopped = peer, cancel
        self.motion, self.arm, self.frame = True, "left", ARM_FRAMES["left"]
        self.max_actions = int(limits["R5_MAX_DECISIONS"])
        self.deadline = monotonic()+int(limits["R5_POLICY_SECONDS"])
        self.seen = set()
        self.current = self.last_confirmed = self.packet = self.stop_reason = None
        self.attempts = self.confirmed = 0
        self.uncertain = False

    def stop(self, reason):
        self.stop_reason = self.stop_reason or reason
        self.stopped.set()

    def accept(self, obs):
        check_observation(obs, self.last_confirmed, self.seen)
        require_images(obs)
        fresh(obs)
        self.peer.verify_source(obs)
        self._capture(obs)
        self.seen.add(self.current.observation_id)
        self.packet = obs

    def observe(self):
        self.peer.check()
        reply = self.peer.call("observe", {})
        if reply.get("ok") is not True or reply.get("observation_error"):
            raise Halt("Cannot acquire fresh paired images and feedback")
        self.accept(reply["observation"])
        return self.current


class CupController(Controller):
    def __init__(self, client, output, world, review, *, policy_mode=False, depth_access=None):
        super().__init__(client, output, world=world, review=review, confirmed_frame=ARM_FRAMES["left"])
        self.geometry = geometry()
        self.used = True
        self.post = False
        self.left_actions = 0
        self.policy_mode = policy_mode
        self.depth_access = depth_access
        self.pending_grip = False
        self.left_phase = "start"
        self.release_xyz = None
        self.refusals = self.repeats = 0
        self.rejected = None

    def enrich(self, packet, deadline):
        super().enrich(packet, deadline)
        if self.rejected:
            packet["planning_feedback"] = self.rejected["feedback"]

    def replan(self, row, state, rule, *, repeated=False):
        feedback = dict(status="rejected", rule=rule, dispatched=False, repeated=repeated,
                        observation_id=row["observation_id"], operation=row["operation"])
        self.log(dict(row, feedback=feedback), "rejections")
        if repeated:
            self.repeats += 1
            self.rejected["feedback"] = feedback
        else:
            self.refusals += 1
            self.rejected = deepcopy(dict(args=row["virtual_request"], targets=row["targets"],
                                          feedback=feedback))
        return dict(ok=False, reached=False, status="rejected", rule=rule, dispatched=False,
                    steps_used=0, command_s=0., grip=state["grip"], stopped=None,
                    remaining_s=max(0., self.client.deadline-monotonic()),
                    message="No command dispatched. Reassess on the next observation and change the proposal.")

    def view(self):
        state = super().view()
        for arm, measured in state["opening"].items():
            val, cmd = readback(measured, state[arm]["command"], list(state["next_opening_bounds"][arm]))
            state["opening"][arm], state[arm]["command"] = val, cmd
        state.update(motion_arm=self.client.arm, preview_only=False)
        return state

    def state(self):
        # The native post-action capture must reach the very next policy turn.
        if not self.post:
            self.client.observe()
            self.save()
        self.post = self.used = False
        if self.depth_access is not None:
            self.client.peer.check()
            self.depth_access.update(self.client.packet,self.output/self.snapshot)
            self.client.peer.check()
        return self.view()

    def image(self, camera="overview"):
        if camera=="overview" and self.depth_access is not None:
            return self.depth_access.read(self.client.current.observation_id,"image",camera)
        return super().image(camera)

    def require_clearance(self, state, stage):
        # No startup exception. Guard every physical request, including gripper-only
        # commands, and stop immediately on an unsafe post-action measurement.
        try:
            report = clearance(state, self.geometry)
            self.log(dict(snapshot=self.snapshot, observation_id=state["observation_id"],
                          stage=stage, check=report), "clearance")
            if report.get("clear") is not True or report.get("warnings") != []:
                self.client.stop("blocked_clearance")
                raise Halt("Unresolved V5 clearance warning: "+", ".join(report.get("warnings", [])))
        except Halt:
            raise
        except Exception as exc:
            self.client.stop("clearance_unavailable")
            raise Halt("Cannot validate V5 clearance") from exc

    def authorize(self, row):
        c = self.client
        c.peer.check()
        before = c.current
        fresh(c.packet)
        note = self.review(deepcopy(row), self.output/self.snapshot,
                           min(c.deadline-monotonic(), MAX_AGE-(time()-before.timestamp_s)))
        if not isinstance(note,str) or not note.strip() or c.current is not before:
            raise Halt("Review declined")
        c.peer.check()
        fresh(c.packet)
        if self.over:
            raise Halt("Session ended during review")
        return note.strip()

    def handoff(self):
        c = self.client
        if self.used or self.over or c.arm != "left" or not self.left_actions:
            raise Halt("Invalid or repeated phase change")
        if self.policy_mode and (self.pending_grip or self.left_phase != "post_release_move"):
            raise Halt("Need left closure, release and withdrawal receipts before handoff")
        self.require_clearance(self.view(), "handoff")
        row = dict(operation="handoff", observation_id=c.current.observation_id, arm="right")
        note = self.authorize(row)
        self.log(dict(row,note=note), "reviews")
        c.arm, c.frame = "right", ARM_FRAMES["right"]
        self.used = True

    def dispatch(self, op, args):
        if self.depth_access is not None and op in ("depth","camera_meta"):
            camera, = args
            return self.depth_access.read(self.client.current.observation_id,op,camera)
        if op in ("state","image","look","constraint_event"):
            return super().dispatch(op, args)
        if op not in ("move","gripper") or not isinstance(args,list) or not args:
            raise ValueError("Expected a single move or gripper command")
        c = self.client
        if self.used or self.over or c.current is None or c.uncertain:
            raise Halt("One action per fresh model turn")
        if args[0] != c.arm:
            raise ValueError("Wrong task phase or arm")
        self.used = True
        state = self.view()
        self.require_clearance(state, "before_"+op)
        row = proposal(self.world, state, TASK, op, args)
        if (self.policy_mode and self.pending_grip and op == "gripper"
                and args[1] <= state["opening"][c.arm]):
            raise Halt("Pending grip cannot be squeezed again")
        check = None
        if op == "move":
            targets, check = policy.prepare(self.geometry, state, op, args, False)
            if check["passed"]:
                check["path"] = policy.preview_path(self.body, self.geometry, state, targets, op, args)
            if not check["passed"] or not check["path"]["clear"]:
                self.log(dict(row,precheck=check), "rejections")
                return dict(ok=False, reached=False, steps_used=0, status="precheck_failed",
                            precheck=check, message="Review geometry and reobserve", command_s=0.,
                            remaining_s=c.deadline-monotonic(), grip=state["grip"], stopped=None)
        row.update(operation=op, virtual_request=args, precheck=check)
        # Compare the model input as well as the converted target. An omitted
        # orientation can resolve differently with minor hold readback drift.
        if self.rejected and (args == self.rejected["args"] or row["targets"] == self.rejected["targets"]):
            return self.replan(row, state, self.rejected["feedback"]["rule"], repeated=True)
        self.log(row, "proposals")
        try:
            note = self.authorize(plain(row))
            request = dict(observation_id=row["observation_id"], targets=row["targets"], note=note)
            self.log(dict(snapshot=self.snapshot, tool=row["tool"], arguments=request), "reviews")
            if self.over:
                raise Halt("Session cancelled before submission")
            fresh(c.packet)
            start = monotonic()
            c.attempts += 1
            c.uncertain = True
            reply = c.peer.call(row["tool"], request)
            self.log(dict(request=request, reply=reply), "receipts")
            rule = planning_refusal(reply, row["tool"])
            if rule:
                c.uncertain = False
                c.peer.check()
                # self.used stays true. Only the next policy turn can acquire
                # a new capture and request a separately reviewed action.
                return self.replan(row, state, rule)
            receipt = validate_receipt(c.packet, request, reply)
            c.accept(reply["observation"])
            c.confirmed += 1
            self.rejected = None
            c.uncertain = False
            self.save()
            self.post = True
            c.peer.check()
            self.require_clearance(self.view(), "after_"+op)
            if c.arm == "left":
                self.left_actions += 1
            if receipt["status"] == "correction_required":
                raise Halt("Station requested correction, inspect the hold")
            settled = receipt["settled"]
            if op == "gripper":
                self.pending_grip = receipt["status"] == "grasp_pending_verification"
            if self.policy_mode:
                if op == "gripper":
                    if c.arm == "left":
                        change = self.view()["opening"]["left"] - state["opening"]["left"]
                        if change < 0:
                            self.left_phase = "closed"
                        elif change > 0 and settled and self.left_phase in ("closed","released","post_release_move"):
                            self.left_phase = "released"
                            self.release_xyz = self.view()["tcp"]["left"]["xyz"]
                elif c.arm == "left" and self.left_phase in ("released","post_release_move") and settled:
                    # Reject a no-op or a return to the release location. Only the
                    # fresh visual evidence can establish an actual withdrawal gap.
                    delta = dist(self.release_xyz, self.view()["tcp"]["left"]["xyz"])
                    self.left_phase = "post_release_move" if delta > .005 else "released"
                print(f"V5 · {c.arm} {op} · {receipt['status']}", flush=True)
            return dict(ok=settled, reached=settled, status=receipt["status"],
                        observation_id=receipt["observation_id"], steps_used=1,
                        message="Verify support and contact visually. A hold does not prove a grasp.",
                        command_s=monotonic()-start, remaining_s=max(0.,c.deadline-monotonic()),
                        grip=self.view()["grip"], precheck=check, tracking=None, pair_error=None, stopped=None)
        except BaseException as exc:
            c.stop("outcome_unknown" if c.uncertain else "halted")
            if isinstance(exc,(KeyboardInterrupt,Halt)):
                raise
            raise Halt("Unverified exchange, inspect host before any further motion") from exc
