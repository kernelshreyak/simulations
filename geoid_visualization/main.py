"""Launch the geoid viewers: `python main.py [2d|3d|both]` (default: both)."""
import argparse
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("view", nargs="?", default="both", choices=["2d", "3d", "both"])
    view = parser.parse_args().view
    names = ["2d", "3d"] if view == "both" else [view]
    # Separate processes: Qt (2D) and VTK (3D) each need their own event loop.
    processes = [subprocess.Popen([sys.executable, str(HERE / f"view{n}.py")]) for n in names]
    return max(abs(p.wait()) for p in processes)


if __name__ == "__main__":
    sys.exit(main())
