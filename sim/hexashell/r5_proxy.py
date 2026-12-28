"""Public R5 calls available inside a HexaShell Python Cell."""


class Robot:
    def __init__(self, call):
        self._call = call

    def state(self):
        return self._call("state", (), {})

    def look(self, camera="overview"):
        return self._call("look", (camera,), {})

    def image(self, camera="overview"):
        return self._call("image", (camera,), {})

    def depth(self, camera="overview"):
        return self._call("depth", (camera,), {})

    def segment(self, text, camera="overview"):
        return self._call("segment", (text, camera), {})

    def back_project(self, row, col, camera="overview"):
        return self._call("back_project", (row, col, camera), {})

    def move_to(self, arm, xyz, quat_wxyz=None):
        return self._call("move_to", (arm, xyz, quat_wxyz), {})

    def gripper(self, arm, opening):
        return self._call("gripper", (arm, opening), {})

    def move_synchronized(self, left, right):
        return self._call("move_synchronized", (left, right), {})
