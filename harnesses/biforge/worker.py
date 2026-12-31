"""Build the real RGB Cell from the frozen sim worker. Keep Docker isolation."""
import os
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from simpleharness.core.worker import worker
from simpleharness._paths import cell_source_path, R5_DIR
from .verify import stage_i


RGB_FRAME = """
class Frame:
    def __init__(self, name):
        self.camera = name
        self.rgb = request('image', name)
        state = request('state')
        self.step = state['step']
        self.observation_id = state['observation_id']

"""
RGB_API = """
for name in ('sync','dual','track_grasp','track_edges','stop_tracking'):
    if hasattr(robo,name):
        delattr(robo,name)
robo.look = lambda camera, *, crop=None, zoom=1, marks=(): request('look',camera,crop,zoom,marks)
robo.image = lambda camera='overview': request('image',camera)
"""


def program(calibrated, skill=None, *, preview_sync=False, rgbd=False):
    if calibrated:
        # Retain the exact Stage I geometric tools. Strip depth, tracking and sync bindings.
        base = stage_i()
    else:
        # In separate base frames only frame-local orientation math is meaningful.
        base = "import sys, types\n"
        for name in ("geometry", "heightmap", "r5_kinematics"):
            source = cell_source_path(name).read_text()
            base += f"m=sys.modules['{name}']=types.ModuleType('{name}')\nexec({source!r},m.__dict__)\n"
        base += ("def install(robo):\n    from r5_kinematics import matrix, orient\n"
                 "    robo.axes,robo.orient = matrix,orient\n")
        base += (R5_DIR / "worker.py").read_text()
    head, _, rest = base.rpartition("\nclass Frame:")
    _, _, loop = rest.partition("\nmemory = []")
    commands, _, tail = loop.partition("\ninstall(robo)")
    _, marker, env = tail.partition("env = dict(robo=robo")
    if not all((head, commands, marker, env)):
        raise RuntimeError("Unexpected R5 Cell worker layout")
    if preview_sync and not calibrated:
        raise ValueError("Paired preview requires common world coordinates")
    bindings = RGB_API
    if preview_sync:
        bindings = bindings.replace("'sync','dual',", "")
    frame = RGB_FRAME
    if rgbd:
        if not calibrated:
            raise ValueError("RGB-D requires a world calibration")
        # Use the frozen simulator's projection, XYZ and heightmap implementations.
        # RGB-only wrist frames deliberately have no depth attributes.
        native = rest.partition("\nmemory = []")[0]
        frame += "\nclass OverviewFrame:" + native + """
    def __init_observation__(self):
        self.observation_id = request('state')['observation_id']
        return self
"""
        bindings += """
robo.observe = lambda camera='overview': (OverviewFrame(camera).__init_observation__()
                                           if camera=='overview' else Frame(camera))
"""
    script = (head + frame + "memory = []" + commands + "\ninstall(robo)\n"
              + bindings + marker + env)
    return skill.worker_program(script) if skill else script


def spawn(script, image):
    """Use upstream Docker policy with a local immutable image, no host mounts."""
    if not re.fullmatch(r"sha256:[0-9a-f]{64}", image):
        raise ValueError("Pass a full Docker image ID from docker image inspect")
    with TemporaryDirectory() as folder:
        ref = Path(folder) / "hexa"
        ref.mkdir()
        (ref / "worker-image-id.txt").write_text(image)
        with patch.dict(os.environ, R5_REFERENCE=folder):
            return worker(script)
