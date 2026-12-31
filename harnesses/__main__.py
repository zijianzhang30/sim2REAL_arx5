"""Select the attended ARX5 method or inspect a protocol-v2 host."""
import argparse
import json
from pathlib import Path
import sys

from tools.aspire_system2_mcp import main as mcp_main
from workbench_arms import ARM_CHANNELS

METHODS = ("aspire", "pyrualean", "hexashell", "biforge")


def method_name(name):
    return "biforge" if name == "simpleharness" else name


def preflight(method, argv):
    parser = argparse.ArgumentParser(description="Inspect one attended session in observation mode.")
    parser.add_argument("--socket", type=Path, required=True)
    parser.add_argument("--arm", choices=ARM_CHANNELS, required=True)
    from .review_client import ReviewClient
    method = method_name(method)
    client_type = ReviewClient
    if method == "biforge":
        from .biforge.client import BiForgeClient
        client_type = BiForgeClient
    tasks = set(client_type.tasks)
    if method not in ("aspire", "biforge"):
        tasks.discard("L2-01")
    parser.add_argument("--task", choices=sorted(tasks), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)

    if args.output.exists():
        parser.error("Choose a new destination for this preflight")
    client = client_type(args.socket, task=args.task, arm=args.arm)
    if method == "hexashell":
        from .hexashell import HexaShell
        HexaShell(client).dispatch("state", (), {})
    elif method == "biforge":
        from .biforge import BiForge
        BiForge(client).dispatch("state", [])
    else:
        client.observe()
    args.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    client.save_snapshot(args.output / "initial")
    summary = {
        "method": method, "mode": "preflight", "task": args.task, "arm": args.arm,
        "frame": client.frame, "channel": client.current.working.channel,
        "observation_id": client.current.observation_id, "cameras": list(client.frames),
        "host_motion_enabled": client.motion_enabled_on_host, "client_motion_enabled": False,
    }
    (args.output / "preflight.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("preflight", "aspire", "pyrualean", "biforge"))
    if len(sys.argv) == 1 or sys.argv[1] in ("--help", "-h"):
        parser.print_help()
        return 0
    command = parser.parse_args(sys.argv[1:2]).command
    if command == "preflight":
        method_parser = argparse.ArgumentParser(description="Select a method for preflight.")
        method_parser.add_argument("method", type=method_name, choices=METHODS)
        method = method_parser.parse_args(sys.argv[2:3]).method
        return preflight(method, sys.argv[3:])
    if command == "biforge":
        from .biforge.runner import main as run
        return run(sys.argv[2:])
    if command == "pyrualean":
        from .pyrualean.runner import main as run
        return run(sys.argv[2:])
    sys.argv = [sys.argv[0], *sys.argv[2:]]
    return mcp_main()


if __name__ == "__main__":
    raise SystemExit(main())
