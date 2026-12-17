# G6 · Bambu Studio print card

Open [gripper6.3mf](gripper6.3mf) **as a project**, preserve object settings, verify **Bambu Lab X2D, 0.4 mm, textured PEI** and load dry PLA Basic. Keep a single spool throughout. Slice on your machine and inspect Preview. No printer connection or physical prints were made here.

## Work order and slicer estimates

[Six-plate CLI summary](slice-summary.json) · [native result](slice/result.json) · [CLI log](slice/cli.log) · [object settings](parts.json). Times rounded individually.

|Print in this order|Required objects|PLA g|Time h:mm:ss|
|---|---|---:|---:|
|6 · pin gauge|1 coupon|0.781|0:08:35|
|1 · airborne|4 arms, 2 hubs, 1 spine, 1 plate|5.946|0:29:19|
|2 · tray|base|59.094|2:22:27|
|3 · guides|4 ribs|49.366|2:08:57|
|4 · guides|4 more ribs|49.366|2:08:57|
|5 · rockers and nest|2 see-saws, 1 stand, 1 nest|72.616|3:34:31|
|All six|22 pieces including gauge|237.168|10:52:45|

Use plates 6 and 1 alone for the first manual pivot and hanging test. Continue to 2–5 once the joints pass. Both identical rib plates are needed. Ground hardware adds about 1.26 g to 230.44 g of station prints. Zero supports, no brim, no spares. Startup waste and calibration line are additional and machine-dependent. Allow 270 g on hand. Existing [A brick](../../22-allround/fable_allround-A.stl) is unchanged and excluded.

## Print settings and checks

* **Check plate 2 before printing the tray.** [Individual plate slices](../../gripper-comparison-4-5-6/validation/tray.json) succeeded and all 25 tray layers contain perimeters and extrusion. Only this plate produced four ZFiller diagnostics. In Preview, compare the pocket edges and bridge around Z = 3.08 mm with the [tray toolpaths](../../gripper-comparison-4-5-6/validation/tray.png). Check for gaps or unsupported spans that might sag. Inspect the printed pockets before bonding the station.
* [Embedded settings](../bambu-x2d-settings.json) start from 0.16 mm High Quality, 0.20 first layer, 0.42 nominal width, six top and four bottom shells, aligned seam, zero XY hole correction, 0.15 mm elephant-foot compensation. Nominal initial/outer/inner speed limits 50/60/150 mm/s, 4000 mm/s² normal acceleration, 25 mm/s bridges. Retain profile cooling and bridge flow, PLA flow ratio 0.98, 220/55 °C print/bed and full fan available. Run the filament vendor's flow and cooling calibration on unknown PLA. Do not silently accept a different extruder material, density or plate.
* Air and tray use two walls and 12% gyroid. Station structural pieces use three walls and 12%. Only the two rockers use three walls and solid fill for weight. The gauge uses three walls and 20%. Broad faces down on arm, hub, spine and rib, pad bosses up on the mount, rockers on their sides, stand and nest upright. Preserve these orientations to keep loads along paths, bearing bores vertical on the moving parts and support removal unnecessary. Inspect the short horizontal stand bores for sag. Clear by hand with a guided 2.1 mm bit from both sides. Do not pry the thin arms from hot PEI. Cool and flex the sheet, trim strings and scrape any edge flare locally.
* [Toolpath plot](toolpaths.png) and [minimum all-layer checks](toolpaths.json) sample positive extrusion including arcs. A nominal 0.42 mm line leaves about 2.23 mm for the pivot, 2.08 mm for ties and followers, 2.03 mm for hub, 2.28 mm at arc slots, 2.17 mm at pads, and 2.27 mm in the rocker. This geometric estimate excludes material bulging. Check for continuous perimeters at the finger root, stop slots, pin bores and lobe neck, no unexpected islands and flat first-layer contact. The CLI returned success on all six plates. Its log includes invalid T command diagnostics at vendor tool numbers. Check local machine end G-code in the supported Bambu release before printing. No G-code here should be sent to a machine.
* Test the stock rod in the 1.6 mm gauge. From its notched end the CAD diameters are 2.05, 2.10, 2.20, 2.25 and 2.30 mm. The first two should seat by hand with a small adhesive gap, the last two should spin freely. Clear only the tight bores, in small steps. Reject oval, split or visibly loose journals. Inspect the 2.4 mm hook, 1.6 ±0.08 mm sheets, 3.2 ±0.08 mm spine and 30 ±0.10 mm mounting pitch. Sort matched arms within 0.03 g.
* [Part allowances](../results/mass-budget.json) are 0.732 g per arm, 0.378 g per hub, 1.268 g spine, 0.995 g plate. Aim within 5%, with 0.03 g minimum tolerance. Rockers should each be 6.90 ±0.25 g and closely matched. A rib is 12.34 g, stand 23.99 g and nest 34.82 g. Weigh the completed gripper, aim for 7.37 g, hold for review above 8.00 g. Check free swing at every mass. Reslice and recalculate before changing materials.
* Replace only a damaged part by opening a copy, removing the other objects on its plate and keeping its object settings. Duplicate only as needed. [Oriented STL files](stls/) lack these settings. Recheck the fit and dry swing after replacement.

![Sliced sections](toolpaths.png)
