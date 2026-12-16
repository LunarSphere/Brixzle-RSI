"""The labelled assembly drawing: uv run python clean_results/gripper-allround/assembly_guide.py"""
from pathlib import Path

import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from shapely import affinity
from shapely.geometry import box
import design as D

HERE = Path(__file__).parent
P = D.Params(); xc = D.offset_x(P); st = D.stations(P); L = dict(D.rods(P))

def put(a, g, **k):
    for q in getattr(g, "geoms", [g]):
        a.fill(*q.exterior.xy, **k)
        for h in q.interiors: a.fill(*h.xy, color="white")

def note(a, text, xy, at):
    a.annotate(text, xy=xy, xytext=at, ha="center", va="center", fontsize=9, arrowprops=dict(arrowstyle="->", lw=.9))

fig = plt.figure(figsize=(14, 15)); gs = fig.add_gridspec(3, 2, height_ratios=[1, 1.6, 1])
a = fig.add_subplot(gs[0, :]); put(a, D.arm_profile(P), color="#d8403a")
note(a, "M4 nut\n(press in, glue)", (-P.tail, 0), (-34, 10))
note(a, "stub hole\n(bump points DOWN;\nused on 2 arms only)", (-P.push_y, P.push_z), (-20, -17))
note(a, "PIN hole\n(must spin freely)", (0, 0), (-4, 14))
note(a, "TIE-ROD hole\n(bump points UP,\nfinger side)", (P.tie_y, P.tie_z), (16, 15))
note(a, "finger (hooks under the wing)", (28, -16), (8, -17))
a.set_title("1. One arm, right way up. Print 4; two of them are turned over so the finger points the other way", fontsize=12)
a.set_aspect("equal"); a.set_xlim(-45, 45); a.set_ylim(-28, 21); a.axis("off")

a = fig.add_subplot(gs[1, :]); t = P.arm_t
def bar(x, s_, c, label):
    tail, tip = -s_*(P.tail + 5.7), s_*34.2
    a.add_patch(Rectangle((x - t/2, min(tail, tip)), t, abs(tip - tail), color=c, alpha=.9))
    free = (1 if x > 21 else -1)*s_                       # the nut sticks out away from the arm beside it
    a.add_patch(Rectangle((x + .3*free - 1.6, -s_*P.tail - 3.5), 3.2, 7, color="#9aa0a6"))
    a.text(x, tip + s_*1.5, label + " finger", ha="center", va="bottom" if s_ > 0 else "top", fontsize=8, rotation=90)
for x in st["P"]: bar(x, 1, "#d8403a", "OUTER")
for x in st["M"]: bar(x, -1, "#8e1f1b", "INNER")
for x in st["hub"]: a.add_patch(Rectangle((x - t/2, -9), t, 18, color="#f2a33c")); a.text(x, 11, "hub", ha="center", fontsize=9)
def rod(x0, x1, y, label, ty=1.0):
    a.plot([x0, x1], [y, y], color="k", lw=3, solid_capstyle="butt"); a.text(21, y + ty, label, ha="center", fontsize=9)
mid = sum(D.PEAKS)/2
rod(mid - L["pin"]/2, mid + L["pin"]/2, 0, f"PIN {L['pin']} mm: glue to the two hubs only")
rod(mid - L["tie P"]/2, mid + L["tie P"]/2, P.tie_y, f"TIE {L['tie P']} mm: outer pair (ends flush with outer arms)")
rod(mid - L["tie M"]/2, mid + L["tie M"]/2, -P.tie_y, f"TIE {L['tie M']} mm: inner pair", -2.6)
for key, y in (("P", -P.push_y), ("M", P.push_y)):
    n = L[f"stub {key}"]; a.plot([P.stub_x - n, P.stub_x], [y, y], color="#1a7f37", lw=3, solid_capstyle="butt")
    a.text(P.stub_x + 1, y, f"STUB {n} mm", va="center", fontsize=9, color="#1a7f37")
a.text(-19, 0, "FRONT end", rotation=90, va="center", fontsize=10); a.text(84, 0, "STUB end", rotation=90, va="center", fontsize=10)
a.set_title("2. Seen from above, arms shut, to scale. Grey = nuts", fontsize=12)
a.set_xlim(-22, 88); a.set_ylim(-52, 52); a.set_aspect("auto"); a.axis("off")

a = fig.add_subplot(gs[2, 0])
for k in (1, -1):
    put(a, affinity.scale(D.arm_profile(P), k, 1, origin=(0, 0)), color="#d8403a" if k > 0 else "#8e1f1b", alpha=.75)
put(a, D.hub_profile(P), color="#f2a33c", alpha=.8)
note(a, "tie rods run in the\nhub's two curved slots\n(do NOT glue them to the hubs)", (P.tie_y, P.tie_z), (28, 22))
a.set_title("3. End view, arms shut", fontsize=12); a.set_aspect("equal"); a.set_xlim(-40, 46); a.set_ylim(-26, 32); a.axis("off")

a = fig.add_subplot(gs[2, 1]); sp = D.spine_profile(P, xc)
put(a, sp, color="#f2a33c")
for x in st["hub"]: a.add_patch(Rectangle((x - t/2, -3.8), t, 18.3, fill=False, ls="--"))
up = -5.0 - P.pin_z; a.add_patch(Rectangle((xc - 6, up), 12, 2, color="#c9781a", alpha=.55))
note(a, "mount plate drops onto the tab\n(round bosses face UP)", (xc + 5, up + 1), (34, 30))
note(a, "spine drops into the slot\non top of each hub", (st["hub"][1], 11), (40, -13))
a.text(st["hub"][0], -8, "hub", ha="center", fontsize=9); a.text(st["hub"][1], -8, "hub", ha="center", fontsize=9)
a.set_title("4. Side view: the tab sits nearer the FRONT hub", fontsize=12); a.set_aspect("equal"); a.set_xlim(-14, 62); a.set_ylim(-19, 36); a.axis("off")
fig.tight_layout(); fig.savefig(HERE/"assembly-guide.png", dpi=100)
