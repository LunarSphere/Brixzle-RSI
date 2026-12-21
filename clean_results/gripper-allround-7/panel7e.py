"""Rebuild paired experiments from settings, or run the frozen G7E design."""

import json
import sys

from arms7e import Flex, Swing
from pilot7d import Motion
from rigid7e import HERE, Rails, batch, final


def repeat(name):
    if name in ("confirm", "edge", "fresh"):
        return batch(name, {"rigid": final()})
    folder = HERE / "results" / name
    if folder.parent.resolve() != (HERE / "results").resolve():
        raise ValueError("unknown study")
    record = json.loads((folder / "summary.json").read_text())
    settings = {}
    for key, g in record["groups"].items():
        rails = g["rails"]
        design = Flex if "elbow" in rails else Swing if "pivot_z" in rails else Rails
        settings[key] = (design(**rails), Motion(**g["motion"]))
    return batch(record["stage"], settings)


if __name__ == "__main__":
    for name in sys.argv[1:]:
        repeat(name)
