# G5 • X2D print sheet

Open [gripper5.3mf](gripper5.3mf) as a **project**. Select a 0.4 mm Bambu Lab X2D and load dry, unfilled Bambu PLA Basic on slot 1. Keep the project settings and original orientations. Use the preview checks below. Print plate 2 first, then 1. Print 3–5 only after the mechanism passes a manual closure and release.

| Plate | Contents | PLA, g | Estimated time |
|---|---|---:|---:|
| 2 | Sacrificial test leaf and bore gauge | 0.843 | 8 min 29 s |
| 1 | Complete airborne set of ten pieces | 4.987 | 26 min 02 s |
| 3 | Station pocket floor | 56.292 | 2 h 14 min |
| 4 | Four flat ribs | 43.231 | 2 h 01 min |
| 5 | Four more ribs, nest, stand and two levers | 103.327 | 5 h 17 min |
| All | One material | 208.680 | 10 h 07 min |

From [Bambu Studio output](slice/result.json) and [allocation](slice-summary.json). Estimates include slicer timing overhead. No supports, spare production parts or purge tower. Startup extrusion and failed prints are extra. The brick stays [unchanged](../../22-allround/fable_allround-A.stl), outside this job. Preserve all previous files.

## Configuration and inspection

The inherited X2D PLA Basic profile uses a 256 mm square bed. A 0.20 mm first layer and 0.20 mm subsequent layers put the 0.60 mm leaf on exactly three layers. The spine and mount use 2 walls, 3 top and bottom layers and 8% gyroid, as do the thin jaws and hubs. Perimeters and top/bottom skin fill most of each jaw. The leaf uses two walls with solid zigzag where space remains, keeping long tracks along the bending span. Station parts use 15% gyroid and two walls except the small lever pair, which is solid to preserve balance. Settings and geometry are in [the JSON export](gripper5.json). Speeds are 25 mm/s first layer, 45 mm/s outer walls and 80 mm/s inner. Outer acceleration 1500 mm/s², aligned seam, elephant-foot compensation 0.10 mm and no brim. Flow, bridges and cooling retain the inherited filament and machine settings. Avoid changing layer height or applying global hole compensation.

![Sampled toolpaths](slice/paths.png)

The [toolpath audit](../g5_inspect.py) reads extrusion moves, including arcs, from the five actual CLI G-code outputs. Plate 1 shows curved slot voids, round bores and three continuous leaf layers. Toolpaths cannot verify physical gaps. The nest's last very narrow ridge tips may be clipped. Check the physical brick lifts straight out. Inspect bridging over the horizontal stand bore, then clear by hand if necessary. No supports to remove. Flat faces on a clean bed give the leaves continuous paths in the long direction. Let the bed cool and peel the plate away from the leaf. Do not lever up the free tip.

The CLI returned success and empty plate warning fields, while its [parser log](slice/cli.log) flags T65279/T65535 in the inherited machine sequence. Verify the current X2D machine preset, both nozzle assignments, preview and start/end sequence locally. Re-slice in Studio. Do not send archived command-line G-code to a printer. No GUI, machine startup or physical print was verified.

## Release gates

1. Inspect the 2.05, 2.10, 2.20 and 2.30 mm gauge holes from smallest to largest, slot at the large end. Confirm Ø2 mm rod fits the finished gauge. Check actual 2.64 × 0.82 mm rectangular blade socket on the gauge.
2. Measure leaf thickness, width, flatness and spring force against the [coupon protocol](../BENCH_PLAN.md). Stop for peeling layers, curling or out-of-window force.
3. Inspect plate 1 against the [per-part mass estimates](slice-summary.json). Expected individual parts in grams are jaw 0.467, leaf 0.075, spring hub 0.427, stop hub 0.359, spine 1.195, mount 0.986. Investigate differences over 10% for a group. Target assembled dry mass 6.37 g, stop above 7 g pending balance review. Reweigh the complete payload with actual brick and deck.
4. Select a single object in a copy of the project and delete the others on that plate to reprint. Preserve X/Y/Z rotation and settings. Recalibrate any replacement spring pair. Files in [stls](stls/) are also bed-oriented, without profiles.
