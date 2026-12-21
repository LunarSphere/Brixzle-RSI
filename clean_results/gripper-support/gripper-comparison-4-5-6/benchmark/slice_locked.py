"""Forward Bambu Studio CLI args. Serialize independent local X2D slices."""
import fcntl
import subprocess
import sys
from pathlib import Path


def command(args):
    return ["/Applications/BambuStudio.app/Contents/MacOS/BambuStudio", *args]


if __name__ == "__main__":
    lock = Path(__file__).resolve().parents[4] / "runs" / ".gripper-slicer.lock"
    lock.parent.mkdir(exist_ok=True)
    with lock.open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        sys.exit(subprocess.run(command(sys.argv[1:])).returncode)
