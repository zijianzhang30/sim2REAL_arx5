"""HexaShell R5 proxy callback. Load the model and isolated Cell worker externally."""
from .cells import PhysicalCells


class HexaShell(PhysicalCells):
    def __init__(self, client, *, review=None, attach=None, confirmed_frame=None):
        super().__init__(client, review=review, confirmed_frame=confirmed_frame)
        self.attach = attach

    def dispatch(self, name, args, kwargs):
        if kwargs:
            raise ValueError("Unexpected robot options")
        if name == "look":
            camera, = args
            if self.attach is None:
                raise RuntimeError("An image attachment callback is required")
            self.attach("look", self.image(camera), camera)
            return f"Attached {camera}"
        methods = {"state": self.state, "image": self.image,
                   "move_to": self.move, "gripper": self.gripper}
        if name not in methods:
            raise ValueError(f"Unsupported real HexaShell operation: {name}")
        return methods[name](*args)

    def bind_proxy(self):
        """Return the upstream R5 proxy for a trusted test process."""
        from hexashell.benches.r5_proxy import Robot

        return Robot(self.dispatch)
