# Parts and mass budget

Use the [existing supplier list](../gripper-allround-4/SHOPPING_LIST.md) for the part drawings and ordering links. It is prior project evidence. No stock or pricing check was made here.

|Item|Qty|Purpose|
|---|---:|---|
|Dry 1.75 mm PLA Basic|[190.14 g sliced](audit.json) plus setup and waste|One full project including the coupon, receiver and one brick|
|Essentra 50M020040P008 nylon pan head, M2 × 0.4 × 8 mm|2|Mount to dummy board from below|
|Essentra 04M020040HN nylon M2 nuts|2|Retain above board|
|Loctite Gel Control 234790 or verified PLA-compatible gel CA|1 applicator|Spine laps, mount tab and tested receiver feet|

Reuse a completed G4 ramp receiver, the mount, intact fasteners and lower courses if available. The 4B spine slots match the thinner fork. Replace both bridges and the spine together. No gripper wiring, motor, magnet, spring, separate latch or battery is required.

|Carried component|Estimated mass (g)|Basis|
|---|---:|---|
|Two forks|1.570|Plate 1 extrusion attribution|
|Spine|1.376|Plate 1 extrusion attribution|
|Mount|0.849|Plate 1 extrusion attribution|
|Screws and nuts|0.200|[G4 allowance](../gripper-allround-4/results/mass-budget.json)|
|Airborne adhesive|0.100|G4 allowance|
|**Complete gripper**|**4.095**|Limit 5 g|
|Cleaned brick|23.693|Plate 2 model extrusion, support and brim deducted|
|Lighthouse|2.700|[Inherited deck assumption](../gripper-allround/sim.py)|
|**Payload including deck**|**30.489**|Limit 35 g|

The [path audit](audit.json) uses Studio totals and attributes filament by extrusion length per object. Totals use unrounded values. At the same solid PLA density, the CAD change removes 0.521 g versus [stock](../22-allround/fable_allround-A.stl), below the 2 g added-mass limit. The printed difference still needs two matched physical prints. Do not subtract the solid stock mass from a sliced brick estimate.

For the [bench plan](BENCH_PLAN.md) gather an inert board, a matching guard template, a square, calipers, a flat reference, a fine balance, small weights, a low-range force gauge, a padded tray and a way to record side views. Verify the actual hardware and adhesive mass on the completed part.
