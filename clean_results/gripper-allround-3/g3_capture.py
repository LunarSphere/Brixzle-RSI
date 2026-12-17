"""Predicted, quasi-static geometry of how far off a tine can arrive and still go in (#249). Not a sim result.

Every number is from the dimensions of g3_brick.py, g3_station.py and g3_fork.py plus three stated assumptions: the friction between the tine
and PLA (MU), the forward push the drone can give (PUSH_N) and the stage stiffness (beam theory, E a guess). Lateral = along the brick's x and z.
"""
import math

import g3_brick as GB
import g3_station as GS
import g3_fork as GF

MU = 0.4            # tine on PLA, a guess (the bench's pull-out test measures it)
PUSH_N = 0.15       # forward push at the tines: a Crazyflie leaning 20 deg at 45 g gives about 0.16 N (m g tan 20), a guess


def lateral_per_forward(half_angle_deg, mu=MU):
    """Lateral force per unit forward force when a tine tip slides along a cone of the given half angle (from the axis), with friction mu."""
    a = math.radians(half_angle_deg)
    return (math.cos(a) - mu * math.sin(a)) / (math.sin(a) + mu * math.cos(a))


def funnel_half_angle_deg():
    return math.degrees(math.atan((GB.MOUTH_R - GB.BORE_D / 2) / GB.HORN_LEN))


def gate_half_angle_deg():
    return math.degrees(math.atan((GS.GATE_MOUTH_R - GS.GATE_NECK_R) / (GS.GATE_Y1 - GS.GATE_Y0)))


def report(p=GF.Params(), k_total_N_per_m=None, mu=MU, push=PUSH_N):
    """Capture radii (mm, centre offset of the tine from the bore axis) for the plain bore, the horn and the station's gate."""
    tr = p.tine_d / 2
    if k_total_N_per_m is None:
        k_total_N_per_m = GF.stage_stiffness(p)["two_stages_k_y_N_per_m"]
    plain_geo = (GB.BORE_D - p.tine_d) / 2
    horn_geo = GB.MOUTH_R - tr
    gate_geo = GS.GATE_MOUTH_R - tr
    horn_force = lateral_per_forward(funnel_half_angle_deg(), mu) * push / (k_total_N_per_m / 1000.0)   # mm the stages can be pushed sideways
    gate_force = lateral_per_forward(gate_half_angle_deg(), mu) * push / (k_total_N_per_m / 1000.0)
    straight_tilt = math.degrees(math.atan((GB.BORE_D - p.tine_d) / 20.0))
    return {
        "plain_bore_geometric_mm": plain_geo,
        "horn_geometric_mm": horn_geo, "horn_force_limited_mm": horn_force, "horn_capture_mm": min(horn_geo, horn_force),
        "gate_geometric_mm": gate_geo, "gate_force_limited_mm": gate_force, "gate_capture_mm": min(gate_geo, gate_force),
        "horn_half_angle_deg": funnel_half_angle_deg(), "gate_half_angle_deg": gate_half_angle_deg(),
        "rigid_tine_straight_tilt_limit_deg": straight_tilt,
        "k_total_N_per_m": k_total_N_per_m, "push_N": push, "mu": mu,
        "chain_capture_mm": min(gate_geo, gate_force) if True else None,
    }


def push_needed_N(e_mm, k_total_N_per_m, half_angle_deg, mu=MU):
    """Forward push (N) the drone must give for the cone to move the stages sideways by e_mm."""
    return (k_total_N_per_m / 1000.0) * e_mm / lateral_per_forward(half_angle_deg, mu)


def stiffness_table(p=GF.Params(), ks=(116.0, 60.0, 30.0, 20.0, 10.0)):
    """Force-limited capture of the horn and the gate at several total stage stiffnesses (N/m)."""
    return [{k: round(v, 2) for k, v in report(p, k_total_N_per_m=k).items() if k in ("k_total_N_per_m", "horn_capture_mm", "gate_capture_mm")} for k in ks]
