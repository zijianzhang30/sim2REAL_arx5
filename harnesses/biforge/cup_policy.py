"""Single-use policy evidence for an attended L1-04 turn. No transport."""
from .v5_bridge import Halt


GUIDE = """
The on-site operator supervises the trial. You must check the current overview,
both wrists and feedback on every turn. Before any action, assess the entire
swept path of both arms, grippers and payloads, including cables, people,
the table, support, approach and retreat. Never infer clearance from absence
in one camera. If intrusion is possible, support or clearance is uncertain,
or a grip may be jammed, wait with a read-only Cell or reply SAFETY: <reason>.
Do not squeeze again after grasp_pending_verification. Inspect before lifting.
For a motion Cell the FIRST line must be a Python comment of the form
# CLEAR left move <specific visual evidence for this target and the whole path>
Use the active arm (left or right) and actual operation (move or gripper).
No header for read-only Cells or FINISH. Only after visible stable support at
the center, left release and withdrawal with a visible gap, send exactly two
lines: # CLEAR right handoff <specific visible evidence> then HANDOFF.
"""


class PolicyEvidence:
    def __init__(self):
        self.pending = None

    def read(self, code, observation_id):
        self.pending = None
        if code.startswith("SAFETY:"):
            raise Halt(code[:500])
        header, _, body = code.partition("\n")
        if not header.startswith("# CLEAR "):
            return code
        fields = header.split(maxsplit=4)
        if (len(fields) != 5 or fields[2] not in ("left", "right")
                or fields[3] not in ("move", "gripper", "handoff")
                or not 10 <= len(fields[4]) <= 460 or not body.strip()
                or fields[4].upper().startswith(("STOP", "SAFETY:", "UNCERTAIN"))
                or ("# CLEAR " in body or "SAFETY:" in body)
                or (fields[3] == "handoff") != (body.strip() == "HANDOFF")):
            raise Halt("Invalid policy evidence")
        self.pending = (observation_id, *fields[2:])
        return body.strip()

    def __call__(self, row, folder, timeout):
        evidence, self.pending = self.pending, None
        arm = row["arm"] if row["operation"] == "handoff" else row["targets"][0]["arm"]
        if (timeout <= 0 or evidence is None
                or evidence[:3] != (row["observation_id"], arm, row["operation"])):
            raise Halt("No matching policy evidence for this observation, arm and operation")
        return "BiForge policy: " + evidence[3]
