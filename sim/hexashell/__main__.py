"""Start one native R5 simulation with the upstream HexaShell episode loop."""
from pathlib import Path
import shutil
import sys
import tempfile

from sim.pyrualean import run_pyrualean_r5 as native


def prepare_source(checkout: Path, target: Path, *, sam3: bool):
    """Stage only the worker package and R5 prompt. Never modify the upstream tree."""
    source = checkout.resolve() / "hexashell"
    if not (source / "runtime/episode.py").is_file():
        raise ValueError("--hexashell-source must point to a HexaShell checkout")
    here = Path(__file__).resolve().parent
    package = target / "hexashell"
    shutil.copytree(source, package, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".git"))
    shutil.copyfile(here / "r5_proxy.py", package / "benches/r5_proxy.py")
    folder = target / "prompts/llm4robot"
    folder.mkdir(parents=True)
    prompt = (here / "01_api.md").read_text(encoding="utf-8")
    if not sam3:
        prompt = "".join(line for line in prompt.splitlines(True) if not line.startswith("- `robot.segment("))
    (folder / "01_api.md").write_text(prompt, encoding="utf-8")


def main():
    args = native.arguments(hexa=True)
    if "hexashell" in sys.modules:
        raise RuntimeError("Launch each episode in a fresh Python interpreter")
    # The isolated kernel imports its proxy from its own package tree, not PYTHONPATH.
    with tempfile.TemporaryDirectory(prefix="r5-hexa-") as root:
        prepare_source(args.hexashell_source, Path(root), sam3=args.sam3_checkpoint is not None)
        sys.path.insert(0, root)
        try:
            from .r5_binding import run_policy
            return native.main(args, policy_fn=run_policy)
        finally:
            sys.path.remove(root)


if __name__ == "__main__":
    raise SystemExit(main())
