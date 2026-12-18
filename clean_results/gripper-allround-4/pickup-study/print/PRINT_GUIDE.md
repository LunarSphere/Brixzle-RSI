# G4 experimental sloped receiver

[Open gripper4-ramp.3mf](gripper4-ramp.3mf) as an editable **project**. The [base guide](../../print/PRINT_GUIDE.md), [parts list](../../SHOPPING_LIST.md), [fork build](../../ASSEMBLY.md) and [unpowered release test](../../BENCH_PLAN.md) still apply, with the changes below. Do the loose-fork release check first. Use a guarded, inert template for station work. No aircraft operation.

## Print only what you need

- **Existing dry-fit receiver** — change plate 5 only. Do not pry apart a bonded station. For a second station reuse a loose nest and stops where possible, and make a new frame from 3. If the other pieces are bonded, print 3, 4 and 5.
- **Starting from scratch** — check the fit coupon on 6 first, then 1 and 2. If the loose assembly seats, unloads and withdraws cleanly, print 3, 4 and 5. Use the same keyed brick and the same unmodified airborne assembly. No new hardware.
- Keep the embedded X2D 0.4 mm, textured PEI, Bambu PLA Basic, 0.16 mm High Quality preset. The four supports on 5 lie on their sides on their large flat faces, with two walls, 12% gyroid and no supports. Mark the two handed pairs on the bed before removing them. No TPU or automatic material change. To replace one part, retain one instance of the matching hand on a copy of plate 5.

|Plate|Studio material including support|Studio time|
|---|---:|---:|
|1 • Airborne|3.95 g|20 min|
|2 • Keyed brick|25.33 g|2 h 27 min|
|3 • Frame and nest|78.74 g|3 h 34 min|
|4 • End stops|33.20 g|1 h 34 min|
|**5 • Sloped supports**|**48.08 g**|**2 h 16 min**|
|6 • Fit coupon|1.14 g|9 min|
|All six|190.43 g|10 h 22 min|

[Studio audit and object masses](project-audit.json) · [raw summary](slice/result.json) · [CLI log](slice/cli.log). The preset cost of $19.99/kg gives about $0.96 for plate 5 and $3.81 total PLA before waste. Allow for machine preparation. The [original mass budget](../../results/mass-budget.json) still applies in the air. Each new support is about 12.02 g. The change affects ground equipment only.

The Studio CLI loaded and sliced all six plates, returned success and gave empty plate warnings. The machine profile still logs invalid T65279 and T65535 parser messages. As with G4, re-slice and inspect the installed Studio preview before printing. Check cap and wall continuity, the brick support interfaces, and the open keyways. The GUI, physical printer and fit have not been tested. The [centerline fit](slice/lips.json) found the lip in 87 layers on each part. Opposite signs in bed coordinates are intentional.

![Extrusion paths at first, middle and last layer of the lips](slice/lips.png)

## Install the four supports

1. Viewed from above with +X to the right, +Y is the far side. +X runs along the brick from the short end of the spine toward its long end, from fork X −8 toward +50 mm. On the frame the +X inner stop plane is 72.3 mm from the center, the −X plane is 74.7 mm away.
2. Put the two **saddle-plus-Y** pieces (first two on plate 5) in the +Y side recesses, and the two **saddle-minus-Y** pieces in the opposite side. The tall funnels flare outward and the short bearing ledges point inward. The feet fit the existing 14 mm wide recesses. Keep feet fully seated.
3. **Every ledge descends toward +X.** Measure the height difference from the −X edge to the +X edge on each 14 mm wide ledge, about 4.48 mm. Target ±0.25 mm on the difference and ≤0.25 mm spread among supports at the same local X. Reject a reversed pair, curling or a stepped surface that snags the strut. The simulated 2.05 mm drop refers to the central 6.4 mm travel only.
4. Dry-fit and secure the feet temporarily from outside. Observe actual strut contact, pitch, four-toe clearance and the stop position before applying adhesive. Follow the [bench sequence](../README.md#bench-decision) before permanent installation. Keep adhesive off bearing faces. Retain the original flat pieces for comparison.

[+Y STEP](saddle-plus-Y-x2.step) · [+Y STL](saddle-plus-Y-x2.stl) · [−Y STEP](saddle-minus-Y-x2.step) · [−Y STL](saddle-minus-Y-x2.stl)
