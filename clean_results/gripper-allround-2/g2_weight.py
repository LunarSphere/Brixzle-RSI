"""Gripper 2: mass of the push-push plunger group on top of gripper 1's 11.76 g (#249). Predicted from guessed part sizes (nothing is designed or weighed).

Densities: PLA 1.24 g/cm^3 and carbon rod 1.55 g/cm^3 (both as in `clean_results/gripper-allround/design.py`), steel 7.85 g/cm^3.
Part sizes are placeholders for the latch geometry that does not exist yet; the point is whether the budget (15.3 g gripper, 40 g with the 24.65 g brick) can hold it.
"""
import math

PLA, CARBON, STEEL = 1.24e-3, 1.55e-3, 7.85e-3          # g/mm^3
GRIPPER1_G, BRICK_G, BUDGET_G = 11.757, 24.654, 40.0


def parts():
    rod = math.pi*1.5**2*40*CARBON                         # 3 mm carbon rod (no hole under 3 mm), 40 mm long
    tip = 4/3*math.pi*2**3*PLA                             # 4 mm ball foot, printed on the rod end
    spring = .15                                           # small steel compression spring, a guess (supplier figure needed)
    heart = 24*14*2*PLA*.7                                 # heart-cam plate 24 x 14 x 2 mm with the track cut out (70% left)
    follower = math.pi*.25**2*25*STEEL                     # 0.5 mm steel wire, 25 mm
    yoke = 8*8*3*PLA                                       # slider on the rod that carries the lost-motion pin
    housing = .5                                           # guide boss and cam-plate seat added to the spine, a guess
    arm_pins = .1                                          # slots and pins on the four arm tails, a guess
    return {"rod": rod, "tip": tip, "spring": spring, "heart cam plate": heart, "follower": follower, "yoke": yoke, "housing": housing, "arm slots and pins": arm_pins}


def totals():
    p = parts(); extra = sum(p.values()); g = GRIPPER1_G + extra
    return {"parts": p, "extra_g": extra, "gripper_g": g, "total_g": g + BRICK_G, "gripper_limit_g": BUDGET_G - BRICK_G}


if __name__ == "__main__":
    t = totals()
    for k, v in t["parts"].items():
        print(f"{k:20s} {v:.2f} g")
    print(f"extra {t['extra_g']:.2f} g, gripper {t['gripper_g']:.2f} g (limit {t['gripper_limit_g']:.2f}), with brick {t['total_g']:.2f} g of {BUDGET_G}")
