"""Free-body stationless transfer. All feedback modifications are bench simulations."""

from functools import cache
from dataclasses import replace
from itertools import product
import json
from unittest.mock import patch

import numpy as np
import trimesh
from design7b import G, C, S, HERE, BASE, FLOAT, COMBO, feet, assembled, collision, funnels
import cycle7 as A
from cycle7 import R

ORIGINAL = A.rig
AUDITOR = A.Audit
SKIDS = G.skids
PROFILES = {
    "stock": A.MOTION,
    "saddle": replace(
        A.MOTION,
        offset=-4.5,
        bias=0.001,
        land=0.078,
        approach_s=2.85,
        pre=0.016,
        slide=0.016,
        slide_s=1.47,
    ),
    "return": replace(
        A.MOTION,
        offset=-6,
        bias=0.0,
        land=0.075,
        approach_s=2.8,
        pre=0.016,
        slide=0.024,
        slide_s=1.57,
    ),
    "sweep": replace(
        A.MOTION,
        offset=-6,
        bias=0.0,
        land=0.075,
        approach_s=2.8,
        pre=0.018,
        slide=0.018,
        slide_s=1.57,
    ),
}

PROFILES["square"] = PROFILES["paired"] = PROFILES["return"]


def labeled_carrier(asset, world):
    A.carrier(asset, world)
    counts = {}
    for geom in world.findall("./body[@name='drone']/geom"):
        if not geom.get("name"):
            kind = {"box": "spine", "capsule": "motor", "cylinder": "rotor_disc"}[geom.get("type")]
            counts[kind] = counts.get(kind, 0) + 1
            geom.set("name", f"{kind}_{counts[kind]}")


def floating_carrier(asset, world):
    """Ideal passive slides. Optimistic screen, omits rails and end-stop bulk."""
    labeled_carrier(asset, world)
    parent = world.find("./body[@name='drone']")
    slide = S.ET.SubElement(parent, "body", name="carriage")
    for axis, xyz in [("x", "1 0 0"), ("y", "0 1 0")]:
        S.ET.SubElement(
            slide,
            "joint",
            name="float_" + axis,
            type="slide",
            axis=xyz,
            limited="true",
            range="-.04 .04",
            stiffness="1.5",
            damping=".03",
        )
    # Keep the same total mass. Approximate the moving part as a 3 g yoke.
    inertia = parent.find("inertial")
    inertia.set("mass", str(float(inertia.get("mass")) - 0.003))
    S.ET.SubElement(slide, "inertial", mass=".003", pos="0 0 -.04", diaginertia="2e-6 3e-6 4e-6")
    for geom in parent.findall("geom"):
        if geom.get("name", "").startswith(("fork_", "guide_")):
            parent.remove(geom)
            slide.append(geom)


class Carriage(AUDITOR):
    def step_and_audit(self, model, data):
        child = model.body("carriage").id
        # The original motion applies gravity compensation to the parent.
        data.xfrc_applied[self.drone, 2] += model.body_mass[child] * 9.81
        super().step_and_audit(model, data)
        ids = model.geom_bodyid
        for a, b in data.contact.geom:
            if ids[b] == child:
                a, b = b, a
            if ids[a] == child and ids[b] != self.brick:
                self.forbidden[f"{self.phase}/{self.names[a]}/{self.names[b]}"] += 1


@cache
def rig(d):
    if d == BASE:
        return ORIGINAL()
    archived = next(
        (
            p
            for p in (HERE, HERE / "results/control")
            if (p / "build.json").exists()
            and json.loads((p / "build.json").read_text())["variant"] == d.name
        ),
        None,
    )
    if archived:
        mesh = trimesh.load(archived / "brick/flat-key-x1.stl")
        mass = json.loads((archived / "audit.json").read_text())
        mesh.density = mass["brick_g"] / mesh.volume
        grams = mass["plates"][0]["g"]
    else:
        # Pilot only. Compare geometry with common G7 brick inertia.
        mesh = trimesh.load(G.HERE / "brick/flat-key-x1.stl")
        mesh.density = 23.19595 / mesh.volume
        grams = sum(q.Volume() for q in assembled(d)) * 0.00121
    obj = S.SimBodies(
        collision(d, S.P, "A"),
        "exact",
        mesh.mass,
        mesh.volume,
        mesh.center_mass.tolist(),
        mesh.moment_inertia.tolist(),
        mesh,
    )
    table = np.array(list(product((-150.0, 150.0), (-110.0, 110.0), (d.floor - 12, d.floor))))
    skids = [feet(d, side) for side in (False, True)]
    shapes = assembled(d)
    S.air_inertia.cache_clear()
    with (
        patch.object(S, "ZERO", G.ZERO),
        patch.object(S, "DT", R.DT),
        patch.object(S, "receiver", lambda: [table]),
        patch.object(S, "carrier", floating_carrier if d in (FLOAT, COMBO) else labeled_carrier),
        patch.object(S, "wings", lambda: obj.collision),
        patch.object(S, "bundle", lambda: obj),
        patch.object(S, "AIR", grams),
        patch.object(C, "air_parts", lambda: shapes),
        patch.object(C, "yoke_parts", lambda w, h: G.forks(w, h) + funnels(d)),
        patch.object(C, "FINAL", "g7"),
        patch.dict(C.GRADES, {"g7": G.GRADE}),
        patch.object(G, "skids", lambda rear: skids[int(rear)]),
    ):
        m, info, start, end, _, _ = S.rig("stack")
    S.air_inertia.cache_clear()
    ids = np.array([i for i in range(m.ngeom) if m.geom(i).name.startswith("fork_")])
    return (m, info, start, ids, m.geom_pos[ids].copy()), end, obj.mass_g


def run(d, row, mode="mechanical", profile="stock", frames=None):
    from feedback7b import Feedback, Stop

    if mode not in ("mechanical", "gate", "track", "open"):
        raise ValueError(mode)
    scene = rig(d)
    if mode == "track":
        # Leave 48 mm extra headroom for the optional alignment maneuver.
        row = dict(row, place_z_mm=row.get("place_z_mm", 0.0) + 48)
    with patch.object(A, "rig", lambda: scene):
        camera = mode != "mechanical"
        driver = (
            Feedback(frames, row, mode, scene, PROFILES[profile]) if camera else AUDITOR(frames)
        )
        driver.square = profile == "square"
        driver.paired = profile == "paired" or driver.square
        driver.return_enabled = profile == "return" or driver.paired
        if d in (FLOAT, COMBO):
            if camera or row["phase"] != "pickup":
                raise ValueError("Carriage is a pickup screen only")
            driver = Carriage(frames)
        driver.top[:, 2] = np.maximum(
            d.floor, np.where(driver.top[:, 2] == G.FLOOR, d.floor, driver.top[:, 2])
        )
        previous = A.pickup.tracking

        def track(opt, p, relative, key, gain):
            force = previous(opt, p, relative, key, gain)
            if mode == "track" and key in ("enter", "approach"):
                force += driver.compensation * (0.001 * gain)
            return force

        captured = {}
        exercise = A.pickup.exercise

        def capture(*args, **kwargs):
            actual = exercise(*args, **kwargs)
            captured["pickup"] = actual
            return actual

        with (
            patch.object(A, "Audit", lambda _: driver),
            patch.object(A.pickup, "tracking", track),
            patch.object(A.pickup, "exercise", capture),
        ):
            try:
                if row["phase"] == "release":
                    # The independent placement map starts with a loaded carrier.
                    driver.reverse_force = 0.014
                    with (
                        patch.object(S, "ZERO", G.ZERO),
                        patch.object(R, "rig", lambda *_: scene),
                        patch.object(R, "Trace", lambda _: driver),
                    ):
                        result = R.trial(("g7", row), frames, settle_motion=True)
                    result.update(
                        forbidden=dict(driver.forbidden), air_gap_mm=round(float(driver.air_gap), 4)
                    )
                else:
                    result = A.trial(row, frames, motion=PROFILES[profile])
            except Stop as aborted:
                result = dict(
                    inputs=row,
                    outcome=str(aborted),
                    pickup=captured.get("pickup"),
                    log={},
                    backout=driver.backout,
                    forbidden=dict(driver.forbidden),
                    air_gap_mm=round(float(driver.air_gap), 4),
                )
        if camera:
            if mode == "track":
                result["inputs"] = dict(row, place_z_mm=row["place_z_mm"] - 48)
            result.update(
                view=dict(
                    decision=driver.decision,
                    approaches=driver.log,
                    visibility=driver.view.counts,
                    observations=driver.features,
                    snapshots=driver.snapshots,
                    seat=driver.seat_samples[-10:],
                    retained=driver.retained,
                )
            )
            result["false_lift"] = (
                driver.decision == "lift"
                and not driver.retained
                and not (result["pickup"] and result["pickup"]["ok"])
            )
    result["name"] = f"{d.name}/{mode}/{profile}"
    if driver.forbidden:
        result["outcome"] = "forbidden contact"
    record = result.get("backout")
    final = driver.data.qpos
    # Misses must withdraw without moving the intended load to a new seat.
    clear = bool(
        record
        and record["withdrawal_mm"] > 80
        and abs(record["brick_z_mm"]) < 1
        and record["brick_offset_mm"] < 3
        and abs(final[3]) > np.cos(np.deg2rad(2) / 2)
    )
    if record and getattr(driver, "retained", False):
        clear = False
    result["clean"] = clear and not driver.forbidden
    return result
