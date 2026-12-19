"""Replay every affected proof rejection, including camera fault cases."""

import gzip
import json
import time

from design7b import DESIGN, HERE, directory, save
from run7b import run


def replay():
    out = directory("backout")
    start = time.monotonic()
    cases = []
    with gzip.open(out / "rows.jsonl.gz", "wt") as stream:
        for panel in ("final", "bench", "recovery"):
            with gzip.open(HERE / "results" / panel / "rows.jsonl.gz", "rt") as f:
                for row in map(json.loads, f):
                    if row["outcome"] not in ("visual hold", "visual unload"):
                        continue
                    inputs = row["inputs"]
                    mode = row["name"].split("/")[1]
                    original = run(DESIGN, inputs, mode, "paired")
                    assert (
                        original["outcome"] == row["outcome"] and original["clean"] == row["clean"]
                    )
                    updated = run(DESIGN, inputs, mode, "square")
                    assert (
                        updated["outcome"] == original["outcome"]
                        and updated["view"]["decision"] == original["view"]["decision"]
                    )
                    print(
                        json.dumps(
                            dict(panel=panel, before=original, after=updated), allow_nan=False
                        ),
                        file=stream,
                    )
                    cases.append(
                        dict(
                            panel=panel,
                            mode=mode,
                            radius=inputs["radius"],
                            i=inputs["i"],
                            before=original["clean"],
                            after=updated["clean"],
                            initial_deg=original["backout"]["angle_deg"],
                            revised_deg=updated["backout"]["angle_deg"],
                        )
                    )
    summary = dict(
        label="simulated, uncalibrated contact",
        cases=cases,
        seconds=time.monotonic() - start,
        clean_before=sum(q["before"] for q in cases),
        clean_after=sum(q["after"] for q in cases),
    )
    save(out / "summary.json", summary)
    print(len(cases), summary["clean_before"], summary["clean_after"])


if __name__ == "__main__":
    replay()
