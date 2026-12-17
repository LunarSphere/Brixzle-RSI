"""Gripper 2, idea 1: a rigid tab hanging under each arm's tail closes the arms when the drone sinks onto a seated brick (#249).

Simulated, uncalibrated contact. The tab's own mass (under 0.1 g of PLA) is ignored.
Frames, in mm: the arm profile is the one of gripper 1 (design.arm_pieces): the finger is at profile y 24..34, the tail
at negative y, and an arm's body y is s*profile_y with s = +1 for P and -1 for M.
"""
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

import g2_sim as G
from g2_sim import B0, D, F, MM, Flight, S, T, activate, body_pose
from brixzle.engine.sim.scene import _mesh

G.PLACES["base"] = 0           # the brick alone on its base (course 0), as at a pickup
RUNS = Path(__file__).resolve().parents[2]/"runs"
TAIL_UNDERSIDE = -1.6          # z of the tail's lower edge in the pin frame (design.arm_pieces)


@dataclass(frozen=True)
class FlipFlop:
    """An ideal push-push latch: each press (sink beyond `press` mm below the carrying height, relative to the brick) toggles the
    arms between closed and open; it re-arms when the gripper rises back above `reset`. Torques in N m, both arms, towards the stops."""
    press: float = 5.0
    reset: float = 2.5
    close_Nm: float = 2.8e-3
    open_Nm: float = 1.5e-3
    start_closed: bool = False


@dataclass(frozen=True)
class Tab:
    y: float = -10.0           # profile y of the tab's centre on the tail (negative: under the other half)
    depth: float = 14.0        # how far it hangs below the tail's lower edge
    width: float = 3.0         # its size in y


class TabSim(G.Sim):
    def __init__(self, tab=Tab(), hinge_friction=None, where="base", flip=False, flipflop=None, **kw):
        self.tab = tab; kw["where"] = where; self.flip = flip; self.ff = flipflop; self.ff_closed = bool(flipflop and flipflop.start_closed); self.ff_armed = True
        self.ff_log = []
        if hinge_friction is not None:
            self.hinge_friction = hinge_friction                    # N m a pair
        super().__init__(**kw)
        for side in "PM":                                          # flip: the nuts sit on the finger side, so gravity closes the arms; no tail ring
            if flip:
                for i in range(2):
                    g = self.m.geom(f"{side}{i}_4"); g.contype[:], g.conaffinity[:] = 0, 0
        for side in "PM":                                          # gripper 1's lifting stubs are for its station: gripper 2 has none
            g = self.m.geom(f"stub{side}"); g.contype[:], g.conaffinity[:] = 0, 0

    def _bodies(self, asset, world):
        if self.flip:                                              # move the two nuts of each side from the tail (-19.5) to the finger side (+19.5)
            self.props = dict(self.props)
            for side, sg in (("P", 1), ("M", -1)):
                m, c, I = self.props[side]; c = np.array(c, float).copy(); c[1] += sg*2*D.NUT_G*2*D.Params().tail/m
                self.props[side] = (m, c, I)
        super()._bodies(asset, world)
        d = next(b for b in world.iter("body") if b.get("name") == "drone")
        t, p, st = self.tab, self.p, D.stations(self.p)
        poly = [(t.y - t.width/2, TAIL_UNDERSIDE - t.depth), (t.y + t.width/2, TAIL_UNDERSIDE - t.depth),
                (t.y + t.width/2, TAIL_UNDERSIDE + .5), (t.y - t.width/2, TAIL_UNDERSIDE + .5)]
        for side, s in (("P", 1), ("M", -1)):
            b = next(e for e in d.findall("body") if e.get("name") == side)
            for i, x in ([] if t.depth <= 0 else enumerate(st[side])):
                pts = np.array([(x + w*p.arm_t/2 - self.xc, s*y, z) for y, z in poly for w in (1, -1)])
                name = f"tab_{side}{i}"
                _mesh(asset, name, pts)
                ET.SubElement(b, "geom", name=name, type="mesh", mesh=name, rgba=".85 .25 .25 1", mass="0", group="3", contype="1", conaffinity="1")

    def sink_rel(self):
        """How far the gripper is below its carrying height relative to the brick, mm (what a trigger on the gripper would feel)."""
        pos, _ = self.pose(); bp = body_pose(self.d, self.info, self.j)[0]
        return float(self.to_drone()[2] - (pos[2] - bp[2]))

    def _step(self, frames, i, phase):
        if self.ff:
            f, s = self.ff, self.sink_rel()
            if self.ff_armed and s > f.press:
                self.ff_closed = not self.ff_closed; self.ff_armed = False; self.ff_log.append((round(self.d.time, 3), "closed" if self.ff_closed else "open", round(s, 2)))
            elif not self.ff_armed and s < f.reset:
                self.ff_armed = True
            for j in "PM":
                self.d.qfrc_applied[self.m.jnt_dofadr[self.m.joint(j).id]] = -f.close_Nm if self.ff_closed else f.open_Nm
        super()._step(frames, i, phase)

    def pickup_seated(self, dx=0., dy=0., yaw=0., roll=0., pitch=0., fl=Flight(), t_max=12., max_sink=25., frames=None, save=True, tag="tabs", creep=None, creep_mm=0., land_s=0., hover_s=.6, settle_s=0., soft_N=0.):
        """Land the open gripper on the brick seated in its base (drone dx, dy mm and yaw, roll, pitch deg off), then climb."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d)
        for k, b in enumerate(self.placed):
            activate(m, d, self.info, k, *F.seat_pose(B0, b))
        pos, quat = F.seat_pose(B0, self.target); pos = np.asarray(pos, float)
        activate(m, d, self.info, self.j, pos, quat)
        carry = pos + self.to_drone(); z0 = carry[2]*MM
        rt = R.from_euler("z", yaw, degrees=True)*R.from_euler("xy", [roll, pitch], degrees=True); yr = math.radians(yaw)
        self.set_drone(carry + [dx, dy, 40.], rt, self.p.open_deg); tgt = d.qpos[self.q:self.q+3].copy(); dt = m.opt.timestep
        self.err = np.zeros(3); arms = lambda: np.degrees(d.qpos[self.arms]).round(1).tolist()
        phase, t0, still, z_stall, out, t = "descend", 0., 0., None, {"arms_climb_5_deg": None, "arms_climb_12_deg": None, "stalled": False}, 0.
        for i in range(int(t_max/dt)):
            t = i*dt; vel = np.zeros(3); mass = self.mg; qz = d.qpos[self.q+2]
            if phase == "settle":                                   # thrust cut to leave soft_N of the weight on the brick: it lets the tip slide to the pit's centre
                mass = max(self.mg - soft_N/9.81, 0.); tgt = d.qpos[self.q:self.q+3].copy(); tgt[2] -= .02
                if t - t0 > settle_s:
                    out["settled_sink_mm"] = round((z0 - qz)/MM, 2); phase, t0 = ("land" if land_s else "climb"), t; z_stall = qz; tgt = d.qpos[self.q:self.q+3].copy()
            elif phase == "land":                                     # motors off: the gripper's weight is on the brick
                mass = 0.; tgt = d.qpos[self.q:self.q+3].copy(); tgt[2] -= .02
                if t - t0 > land_s:
                    out["arms_landed_deg"] = arms(); out["landed_sink_mm"] = round((z0 - qz)/MM, 2)
                    phase, t0, z_stall = "climb", t, qz; tgt = d.qpos[self.q:self.q+3].copy()
            elif phase == "descend":
                vel[2] = -fl.descend; tgt[2] = max(tgt[2] - fl.descend*dt, qz - .15)
                still = still + dt if d.qvel[self.v+2] > -.25*fl.descend and t - t0 > .25 else 0.
                if still > fl.stall or (z0 - qz)/MM > max_sink:
                    out["stalled"] = still > fl.stall; out["sink_mm"] = round((z0 - qz)/MM, 2); out["arms_stall_deg"] = arms()
                    phase, t0, z_stall = ("settle" if settle_s else "land" if land_s else "climb"), t, qz; tgt = d.qpos[self.q:self.q+3].copy()
            elif phase == "climb":
                mass = self.mg + self.mb*min(1., (t - t0)/.1); v_up = creep if creep and (qz - z_stall)/MM < creep_mm else fl.climb; vel[2] = v_up; tgt[2] += v_up*dt
                for mm_, key in ((5, "arms_climb_5_deg"), (12, "arms_climb_12_deg")):
                    if out[key] is None and (qz - z_stall)/MM >= mm_:
                        out[key] = arms()
                if (qz - z0)/MM > 40:
                    phase, t0 = "hover", t; tgt = d.qpos[self.q:self.q+3].copy()
            if phase == "hover":
                mass = self.mg + self.mb; vel[:] = 0
                if t - t0 > hover_s:
                    break
            self.control(tgt, vel, mass, yr, tilt=rt if (roll or pitch) else None); self._step(frames, i, phase)
        off, ang = self.hangs(); lift = float(body_pose(d, self.info, self.j)[0][2] - pos[2])
        out.update(flipflop_log=self.ff_log, hang_off_mm=round(off, 1), hang_deg=round(ang, 1), lifted_mm=round(lift, 1), lifted=bool(lift > 30 and off < 6 and ang < 8),
                   arms_end_deg=arms(), seconds=round(t, 2), case=dict(dx=dx, dy=dy, yaw=yaw, roll=roll, pitch=pitch), tab=asdict(self.tab))
        if save:
            run = RUNS/f"gripper2-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')}-tabs-{tag}"
            run.mkdir(parents=True); (run/"result.json").write_text(json.dumps(out, indent=1))
        return out
