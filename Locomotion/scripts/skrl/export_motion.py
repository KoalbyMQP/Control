"""Build an offline viewer from recorded motion; does not load a SKRL policy."""
import argparse
import sys
from pathlib import Path
viewer = Path(__file__).resolve().parents[3] / "MotionViewer" / "src"
sys.path.insert(0, str(viewer))
from build import build

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion", type=Path, required=True, help="Completed ava-motion-v1 directory")
    parser.add_argument("--usd", type=Path, required=True, help="Matching USD robot asset")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    args = parser.parse_args()
    build(args.motion, args.usd, args.output)

if __name__ == "__main__":
    main()
