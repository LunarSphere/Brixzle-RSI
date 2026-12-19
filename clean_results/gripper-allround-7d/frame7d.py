"""Connected follower, sleeve and slide. Ideal spring rates, no fabrication release."""

import json
import time
from functools import cache
from itertools import product

import numpy as np
from pilot7d import B, C, G, S, Shoe, directory, prev

# The two valley centers are -36 and 22 in the dedicated brick frame.
LEFT, RIGHT = -29.6, 28.4
PLA = 0.00126
cq = C.cq


def box(x, y, z, w, d, h):
    return cq.Workplane("XY").box(w, d, h).translate((x, y, z)).val()


def guide():
    return Shoe(
        frame=True, y=4.85, compression=23.0, mass=round(PLA * follower().Volume(), 6)
    )


def pads():
    for x, y in product((LEFT, RIGHT), (-4.85, 4.85)):
        yield (x - 2.5, y, 7.0), (x + 2.5, y, 7.0)


def bars():
    for i, x in enumerate((LEFT, RIGHT)):
        yield f"cross{i}", (x, 0, 7.5, 1.6, 9.7, 1.6)
    yield "front", (LEFT, 0, 28, 1.3, 1.2, 41.0)
    yield "beam", (-0.6, 0, 47.4, 58, 1.0, 2.2)
    yield "lower", (RIGHT, 0, 11.5, 1.6, 1.6, 8.0)
    yield "tube", (RIGHT, 0, 31.75, 3.2, 2.7, 33.5)


@cache
def follower():
    shapes = [box(*dims) for _, dims in bars()]
    for a, b in pads():
        end = (
            cq.Workplane("XY")
            .moveTo(-1.5, 0)
            .threePointArc((-1.2, 0.9), (0, 1.5))
            .lineTo(5.0, 1.5)
            .threePointArc((6.2, 0.9), (6.5, 0))
            .close()
            .revolve(360, (0, 0), (1, 0))
            .val()
        )
        shapes.append(end.translate(a))
    result = (
        shapes[0].fuse(*shapes[1:]).cut(box(RIGHT, 0, 33.0, 1.93, 1.65, 34)).clean()
    )
    return result


@cache
def shuttle():
    channel = box(RIGHT, 0, 77.4, 6.0, 2.8, 6.5).cut(box(RIGHT, 0, 77.4, 8, 1.56, 5.25))
    return channel.fuse(box(RIGHT, 0, 57.75, 1.5, 1.2, 33.5)).clean()


@cache
def fixed():
    parts = prev.assembly(prev.FLAT)[:8]
    stops = [box(x, 0, 77.4, 1.2, 2.8, 4.8) for x in (17.6, 32.0)]
    parts[1] = parts[1].fuse(*stops).clean()
    return parts


def assembly():
    return fixed() + [shuttle(), follower()]


@cache
def frame_air():
    p = json.loads((prev.HERE / "audit.json").read_text())["plates"][0]
    remove = sum(
        q["g_by_extrusion"]
        for q in p["objects"]
        if q["name"].startswith(("blade", "bracket"))
    )
    return (
        p["g"]
        - remove
        + PLA * (fixed()[1].Volume() - prev.assembly(prev.FLAT)[1].Volume())
    )


def install(drone, s):
    """Model both moving parts with their actual CAD masses and inertias."""
    if s != guide():
        raise ValueError("joint and geometry dimensions must match the CAD")

    def body(parent, name, shape, joint, axis, lo, hi, k, c, rest):
        node = S.ET.SubElement(parent, "body", name=name)
        S.ET.SubElement(
            node,
            "joint",
            name=joint,
            type="slide",
            axis=axis,
            limited="true",
            range=S._numbers(np.array([lo, hi]) * 0.001),
            stiffness=str(k),
            damping=str(c),
            springref=str(rest),
            solreflimit=".005 1",
        )
        mesh = C.D.to_mesh(shape)
        mesh.density = PLA * shape.Volume() / mesh.volume
        J = mesh.moment_inertia
        S.ET.SubElement(
            node,
            "inertial",
            mass=str(0.001 * mesh.mass),
            pos=S._numbers((mesh.center_mass - G.ZERO) * 0.001),
            fullinertia=" ".join(
                str(v * 1e-9) for v in J[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
            ),
        )
        return node

    def geom(parent, name, dims):
        S.ET.SubElement(
            parent,
            "geom",
            type="box",
            name="pilot_" + name,
            pos=S._numbers((np.asarray(dims[:3]) - G.ZERO) * 0.001),
            size=S._numbers(np.array(dims[3:]) * 0.0005),
        )

    slide = body(
        drone,
        "shuttle",
        shuttle(),
        "stroke",
        "1 0 0",
        -s.stroke,
        0,
        s.stroke_k,
        s.stroke_c,
        s.bias / s.stroke_k,
    )
    geom(slide, "channel", (RIGHT, 0, 77.4, 6.0, 2.8, 6.5))
    geom(slide, "shaft", (RIGHT, 0, 57.75, 1.5, 1.2, 33.5))
    shoe = body(
        slide,
        "shoe",
        follower(),
        "compress",
        "0 0 1",
        0,
        s.compression,
        s.spring,
        s.drag,
        -s.preload / s.spring,
    )
    for name, dims in bars():
        geom(shoe, name, dims)
    for i, (a, b) in enumerate(pads()):
        S.ET.SubElement(
            shoe,
            "geom",
            name=f"pilot_pad{i}",
            type="capsule",
            fromto=S._numbers((np.array([a, b]) - G.ZERO) * 0.001),
            size=".0015",
        )


def mesh_for(shape):
    mesh = C.D.to_mesh(shape)
    # The revolved pad endpoints tessellate to zero-area triangles at the poles.
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.remove_unreferenced_vertices()
    assert mesh.is_volume and np.isclose(mesh.volume, shape.Volume(), rtol=0.002)
    return mesh


def check():
    import saddles  # noqa: F401
    from benchmark.geometry import solid

    parts = [solid(mesh_for(s)) for s in assembly()]
    overlap = 0.0
    for x, z in product((0.0, -3.6, -7.2), (0.0, 11.6, 16.0, 23.0)):
        a, b = parts[8].translate([x, 0, 0]), parts[9].translate([x, 0, z])
        overlap = max(
            overlap,
            (a ^ b).volume(),
            *((p ^ q).volume() for p in parts[:8] for q in (a, b)),
        )
    mass = guide().mass + shuttle().Volume() * PLA
    return {
        "overlap_mm3": overlap,
        "min_engagement_mm": 48.5 - 41,
        "moving_g": mass,
        "fixed_g": frame_air(),
        "total_before_springs_g": frame_air() + mass + 0.3,
    }


if __name__ == "__main__":
    t = time.monotonic()
    out = directory("cad")
    report = check()
    print(report, flush=True)
    for name, s in zip(
        (
            "mount",
            "spine",
            "fork-1",
            "fork-2",
            "guide-1",
            "guide-2",
            "heel-1",
            "heel-2",
            "shuttle",
            "follower",
        ),
        assembly(),
    ):
        assert s.isValid() and len(s.Solids()) == 1
        mesh = mesh_for(s)
        mesh.export(out / (name + ".stl"))
        path = out / (name + ".step")
        s.exportStep(str(path))
        path.write_text(
            "\n".join(v.rstrip() for v in path.read_text().splitlines()) + "\n"
        )
    B.save(out / "geometry.json", dict(**report, seconds=time.monotonic() - t))
