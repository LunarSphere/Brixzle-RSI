"""Grid of tab positions and hinge friction for the tail-tab idea (#249): one seated pickup at no error per cell. Simulated, uncalibrated contact."""
from multiprocessing import Pool
import itertools, json, sys, time
import g2_tabs as X
import os
FLIP = os.environ.get('FLIP','0')=='1'; CREEP = float(os.environ.get('CREEP','0')); LAND = float(os.environ.get('LAND','0')); DESC = float(os.environ.get('DESC','.08'))

def one(a):
    y, depth, fr, kw = a
    s = X.TabSim(X.Tab(y=y, depth=depth), hinge_friction=fr, flip=FLIP); r = s.pickup_seated(tag=f"y{y}-d{depth}-f{fr}", t_max=10, creep=CREEP or None, creep_mm=14., land_s=LAND, fl=X.Flight(descend=DESC), **kw)
    return y, depth, fr, r

if __name__ == "__main__":
    t = time.time()
    ys, ds, fs = [float(v) for v in sys.argv[1].split(",")], [float(v) for v in sys.argv[2].split(",")], [float(v) for v in sys.argv[3].split(",")]
    cases = [(y, dp, f, {}) for y, dp, f in itertools.product(ys, ds, fs)]
    with Pool(6) as p:
        rows = p.map(one, cases)
    print("y depth fric sink stalled arms@stall arms@5 arms@12 lifted off ang")
    for y, dp, f, r in rows:
        print(y, dp, f, r["sink_mm"], r["stalled"], r["arms_stall_deg"], r["arms_climb_5_deg"], r["arms_climb_12_deg"], r["lifted"], r["hang_off_mm"], r["hang_deg"])
    print("wall-clock s", round(time.time() - t))
