"""Replay the three final seeded panels."""

import argparse

from rigid7e import batch, final


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stages", nargs="+", choices=("confirm", "edge", "fresh"))
    args = parser.parse_args()
    for stage in args.stages:
        batch(stage, {"rigid": final()})
