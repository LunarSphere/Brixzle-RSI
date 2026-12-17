"""Write every STL and STEP of gripper 3 and 4 to stls/ (the printed parts, as designed in the drone and brick frames) (#249).

    uv run python clean_results/gripper-allround-3/g3_export_all.py
"""
from pathlib import Path
import sys

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import g3_coupon as CP  # noqa: E402
import g3_fork as F  # noqa: E402
import g3_station as S  # noqa: E402
import design as D  # noqa: E402


def main():
    out = HERE / "stls"
    out.mkdir(exist_ok=True)
    F.export(out)
    CP.export(out)
    s, z0, m = S.build()
    m.export(out / "g3-station.stl")
    cq.exporters.export(cq.Workplane(obj=s), str(out / "g3-station.step"))
    print(sorted(p.name for p in out.iterdir()))


if __name__ == "__main__":
    main()
