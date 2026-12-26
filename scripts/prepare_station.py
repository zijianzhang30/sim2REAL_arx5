"""Restore the station's pinned upstream dependencies without touching hardware."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = "https://github.com/zijianzhang30/GPT6-ARX5.git"
PIN = "8772080aee108143698e024d686dde93af34ba51"
TREES = ("vendor", "kdl_local", "kdl_parser-noetic-devel")


def restore(source):
    def git(*args):
        return subprocess.check_output(["git", "-C", str(source), *args])

    if git("rev-parse", "HEAD").decode().strip() != PIN:
        raise SystemExit("Wrong station reference commit. See docs/SOURCES.md.")
    for name in TREES:
        destination = ROOT / "station" / name
        if destination.exists():
            raise SystemExit(f"Already present: {destination}. Use a clean checkout.")
        inventory = git("ls-files", "-z", "--", name).split(b"\0")
        if len(inventory) < 2:
            raise SystemExit(f"Missing dependency tree {name}")
        if subprocess.run(["git", "-C", str(source), "diff", "--quiet", PIN, "--", name]).returncode:
            raise SystemExit(f"Changed upstream directory: {name}")
    with tempfile.TemporaryDirectory(dir=ROOT / "station") as temp:
        for name in TREES:
            paths = git("ls-files", "-z", "--", name)
            subprocess.run(["git", "-C", str(source), "checkout-index",
                            "--prefix=" + temp + "/", "--stdin", "-z"], input=paths, check=True)
        for name in TREES:
            (Path(temp) / name).rename(ROOT / "station" / name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="Local clean reference checkout")
    args = parser.parse_args()
    if args.source:
        restore(args.source.resolve())
    else:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            subprocess.run(["git", "init", "--quiet", str(path)], check=True)
            subprocess.run(["git", "-C", str(path), "fetch", "--quiet", "--depth=1", UPSTREAM, PIN], check=True)
            subprocess.run(["git", "-C", str(path), "checkout", "--quiet", "--detach", PIN], check=True)
            restore(path)


if __name__ == "__main__":
    main()
