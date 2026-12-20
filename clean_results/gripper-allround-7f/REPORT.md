# G7F · A mount that slides under two hooks

**Print the [small mount test](mount-fit.stl) first.** The G7E mount was difficult to hold against the spine while gluing. G7F adds two hooks to the spine and two stepped through-holes in the plate. Lower the plate, then slide it 1.8 mm opposite the direction the hooks point. The hooks overlap the shelves to resist straight pull-off. Glue still has to prevent the plate sliding back. There is no new loose fastener or sliding motion during pickup.

[Assembly video](assembly.mp4) · [Dry fit and bonding](BENCH_PLAN.md) · [Editable print project](gripper7f.3mf) · [CAD and evidence](GRIPPER_MANIFEST.md)

![How the mount slides into place and the guides fit into slots](assembly.png)

## Joint geometry

The [CAD measurements](verification.json) count the overlapping area of opposite vertical faces once per pair. The nominal gap is 0.15 mm per wall. Dry seating surfaces are reported separately. These areas describe where adhesive could bridge the gap. Actual coverage, bond strength and resistance to bending remain unmeasured.

|Joint, per connection|G7E facing area, mm²|G7F facing area, mm²|G7F dry seat, mm²|
|---|---:|---:|---:|
|Mount to spine|30.69|67.87|18.24|
|Each bridge to spine|14.40|34.24|3.84|
|Each guide or heel to bridge|6.72|27.12|1.92|

The [fit checks](verification.json) found no interference at the sampled insertion positions or during the mounting slide. Moving the engaged mount straight up 0.5 mm would produce 2.69 mm³ of overlap with the hooks. This establishes a geometric stop in rigid CAD. A real hook can flex or break. The short test parts reproduce the same mating areas and mount interference as the full parts.

Each fork bridge now has two small open slots beneath it. These locate the two stems at ±7.5 mm without measuring. Each guide and heel has a matching notch that straddles the bridge. A 0.5 mm sideways displacement in either direction at the seated height produced interference on all four stems. The slots do not distinguish long guides from short heels. The central bridge notch drops over the spine so downward loading bears on a shoulder. All seven joints still require bonding.

## Print and weight

[Locked X2D slice](audit.json) using PLA, a 0.4 mm nozzle and 0.16 mm layers. Estimates apply to this profile.

|Plate|Contents|Estimated material|
|---|---|---:|
|1|Mount pair and four guide test parts|1.09 g|
|2|Complete eight-piece gripper|4.68 g|
|3|Unchanged G7E brick, including support and other extrusion|23.66 g|

The mount and spine samples together account for 0.56 g of plate 1 extrusion. The [standalone STL](mount-fit.stl) puts just those two shapes on the bed. Its print cost depends on your slicer. The gripper estimate reaches **4.983 g** with 0.2 g of hardware and 0.1 g of adhesive allowed. With the 22.83 g brick and 2.7 g deck the estimated payload is **30.51 g**. The small gripper margin makes a scale check important. The mount wings are narrower and the spine has relief openings to control mass. Check their stiffness and the small hook roots on a physical print.

## Limits of this revision

The [lower-profile regression](test_7f.py) compares G7E and G7F below 67 mm. The G7E brick, 58 mm pitch, rigid lifting tips and guide slopes are unchanged. Reprint the entire gripper as a set. The [nominal stack check](verification.json) found zero overlap at the sampled poses during lowering, reversal and withdrawal. A neighboring row still interferes by 9.42 mm³, so leave both sides clear. The reference frame's lowest point is only 0.31 mm above the center block in CAD. Check the physical fit before considering any further work.

No print, adhesive test, camera trial, flight or new pickup-rate simulation was performed for G7F. The [previous G7E trials](../gripper-allround-7e/REPORT.md) are simulated, uncalibrated contact. They do not establish a G7F success rate. The 95% first-attempt goal at the 20 mm boundary remains unverified.
