"""Ubuntu 24.04 Cell for stations without a Docker daemon. Never fall back to plain Python."""
from pathlib import Path
import subprocess
import sys

import numpy


def spawn_linux(script):
    version = f"python{sys.version_info.major}.{sys.version_info.minor}"
    python = Path("/usr/bin") / version
    libs = Path(numpy.__file__).resolve().parent.parent
    if sys.platform != "linux" or not python.samefile(sys.executable):
        raise RuntimeError("Linux Cell requires the distribution Python and a NumPy wheel")
    # Use a fresh process, network, user, IPC and mount namespace. No home, station
    # socket, camera device, CAN, host environment or writable project mount.
    cmd = [
        "/usr/bin/systemd-run", "--user", "--scope", "--quiet", "-p", "MemoryMax=1G",
        "-p", "TasksMax=24", "-p", "CPUQuota=100%", "--",
        "/usr/bin/bwrap", "--unshare-all", "--unshare-user", "--disable-userns",
        "--die-with-parent", "--new-session", "--cap-drop", "ALL", "--clearenv",
        "--setenv", "OPENBLAS_NUM_THREADS", "1",
        "--ro-bind", str(python), str(python),
        "--ro-bind", f"/usr/lib/{version}", f"/usr/lib/{version}",
        "--ro-bind", "/usr/lib/x86_64-linux-gnu", "/usr/lib/x86_64-linux-gnu",
        "--symlink", "usr/lib", "/lib", "--symlink", "usr/lib/x86_64-linux-gnu", "/lib64",
        "--ro-bind", str(libs/"numpy"), "/deps/numpy",
        "--ro-bind", str(libs/"numpy.libs"), "/deps/numpy.libs",
        "--dev", "/dev", "--remount-ro", "/", "--", str(python), "-IBSu", "-c",
        "import sys;sys.path.insert(0,'/deps');exec(sys.stdin.buffer.readline().decode().rstrip())"
    ]
    # Send a single quoted program line to avoid the OS argv size limit for Skill workers.
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    try:
        data = memoryview(("exec(" + repr(script) + ")\n").encode())
        while data:
            data = data[proc.stdin.write(data):]
    except BaseException:
        proc.kill()
        proc.wait()
        raise
    return proc
