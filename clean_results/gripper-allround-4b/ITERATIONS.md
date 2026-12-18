# Development record

Everything here is a calculation or a simulation. No part was printed or flown. The [starting G4 review](../gripper-allround-4/REPORT.md) and [ramp study](../gripper-allround-4/pickup-study/README.md) predate this evaluation. Pilot cases inform design choices and are excluded from the confirmation counts.

## Independent mechanisms

The [section screen](screen.json) uses the allround CAD frame in mm. These bounds are **predicted, quasi-static 2D**. The assumed PLA modulus, load and concentration multiplier follow [G4's section model](../gripper-allround-4/g4_math.py). None estimates lifetime or multi-contact stability.

|Mechanism in isolation|Finding|Decision|
|---|---|---|
|Flared keyway, original toe|At level entry the X half-clearance increases from 2.70 to 3.16 mm and the inward root allowance from 1.8 to 2.8 mm. Margin beyond the toe at the outside lip falls from 1.9 to 1.1 mm.|Keep an open trapezoid. Its flare is in the wing plane. It helps an already guided toe enter. The receiver must still remove most of a 16 mm error.|
|Gravity on the landing shelves|For downward load F, slope m and friction μ, the available downhill force is F(m−μ)/√(1+m²). At 0.32 the sign reverses inside the tested friction range. Even 0.50 has no margin at μ = 0.50.|Use the station to guide the slide and retain limited forward assistance. Steepening also costs vertical clearance.|
|Independent floating tips|The assumed 2 mm wide, 25 × 1.2 mm cantilever takes about 100 mN per mm at one tip. Even 35 × 1.2 mm takes about 36 mN. A 35 × 0.8 mm strip reaches 11 mN, below the chosen printable wall floor. These values follow 3EI/L³.|Do not add four compliant joints. A single 1 mm correction already consumes more than the nominal forward assistance on the thicker options. Tip stiffness and the whole carrier's lateral feedback are different quantities.|
|Passive locking pocket|A 0.8 mm recess leaves 1.2 mm of a 2 mm vertical wing skin and about 0.3 mm of reverse clearance at the short 3 mm unload with the original toe. A 1.2 mm recess consumes that margin.|Retain the existing inverted crest as the passive seat. A deeper detent makes incomplete unloading more likely to lift the work again.|

## Joint dimensions

[The parameter table](screen.json) varies bridge thickness, tip section, reach and slide separately. The throat is symmetric about X −6.4 mm from each crest, so shorter or longer slides trade away longitudinal clearance. The 24.8 mm tip radius balances 3.2 mm inward clearance with 3.2 mm of transverse land. The first 24.6 mm CAD trial produced an invalid fork mesh in the planar union. The [final audit](build.json) verifies closed single bodies after the change. The 1.6 mm bridge improves entry over G4. Increasing the vertical toe section to 2.2 mm keeps the biased bending estimate below the G4 reference while retaining 2 mm of nominal vertical reserve. The existing heel gussets, 2.8 mm spine and three perimeter setting remain. The 1.2 mm outer ledge margin merits a wear check.

Only this tapered brick advanced beyond paper screening. The [collision adapter](study4b.py) splits each original convex wing at the root, shears and clips the two edges, then restores world coordinates. The printable brick uses the same trapezoid. [Tests](test_4b.py) compare the actual change in solid volume to the sum removed from convex collision pieces. G4 uses its rectangular cut. The lattice, base, insertion axis and hooks are inherited without editing the stock family.

## Pilot and revision

The [pilot](results/pilot/summary.json) and [tuning run](results/tune/summary.json) repeat the same 20 inputs, five per layout, seed 484191. **Simulated, uncalibrated contact.** A pass requires a seat before unloading and a clean withdrawal. The pilot's zero nominal push still receives the shared ±4 mN perturbation. It is a near-zero command test. All forces are model inputs.

|Hardware and command|Lifted|Completed|
|---|---:|---:|
|G4 ramp control|18|15|
|4B on 0.32 ramp, original ramp commands|14|12|
|4B on 0.40 ramp|14|13|
|4B on 0.40 ramp, zero nominal forward force|11|10|
|4B on 0.32 ramp, lateral settling oscillation|14|13|
|4B, oscillation and 12 mN push, 24 mN down|12|10|
|4B, oscillation and 9 mN push, 38 mN down|15|14|
|**4B, oscillation and 13 mN push, 50 mN down**|**17**|**15**|

The larger downward load and reduced push limited missed lifts in this panel. The 4B variant tied the ramp control on completions. It also needs an extra settling command. The advantage of the larger opening alone is unresolved. The [confirmation run](results/confirm/summary.json) uses a new seed, 484195. The earlier setup probe used 484192 and is excluded. The main comparison concerns whole systems because the 4B motion differs from the control. The extra motion has no electrical actuator on the gripper but does require carrier effort.
