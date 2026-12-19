# G7B design and recovery record

All free-body results are **simulated, uncalibrated contact**. All changes stay in this directory. The stock reference and original G7 come from earlier work. The matched reruns, revised shapes, sliced projects, camera model and comparisons below were generated for G7B.

## Contact geometry

1. [B, C and D](design7b.py) separate wider flared entrances, a second heel ramp and a different mouth/guide pair. B by itself lost a bearing at 16 mm relative to G7. C and D each gained one. [Level screen](results/probe/summary.json)
2. A [lateral funnel, ideal slides and the combination](results/passive/summary.json) left the 25 and 40 mm rings empty. The slides use 1.5 N/m centering springs and 0.03 N·s/m damping. Only the fork and guide collision pieces translate. The parent carries the spine. This is a contact experiment with no rail packaging claim. The [gravity-arm calculation](results/screen.json) compares the current vertical arm with required opening travel.
3. [C](results/stack-C/grid.json) retained a deeper flat cut and scored 1.0 in the 16 mm stack grid. [E](results/stack/grid.json) combined D’s narrower flares with a shallower trim. E traded some small-offset stacking and resistance to tipping for greater capture at the two larger stacking radii. See [the report](REPORT.md) for the conflicting mechanical and camera results. Keep the C project separate from the E print.

## Engagement and placement

The [development panels](results/comparison.json) use these stages in order.

|Stage|Inputs and outcome|Decision|
|---|---|---|
|[Matched baselines](results/baselines/summary.json)|Seeds 725120, 725130 and 725140. The original travel proof uses simulator displacement.|Retain only as a comparison. A camera must detect a failed grip independently.|
|[E pilot](results/pilot/summary.json)|At 20 mm, case 8 passed the original broad entry bounds but touched the carrier.|Label the previously unnamed spine, motor and rotor shapes. Tighten the entry window.|
|[E sweep](results/confirm/summary.json)|On the baseline inputs, extra correction completed 91, 96 and 86. Several high-friction failures showed a fork still about 6 mm short of engagement.|Increase the nominal horizontal push from 18 to 24 mN and reduce downward preload from 18 to 16 mN.|
|[Return](results/verify/summary.json)|Seeds 726120, 726130 and 726140. A rejected placement can now return to the loose-brick area. Extra correction completed 97, 98 and 94. At 20 mm, veto case 96 approved a partial grip and left the brick tipped.|Compare the median vertical offsets of both stems during the proof. A difference over 1.2 mm vetoes a possible lift. The [regression test](test_7b.py) repeats case 96.|
|[Paired check](results/final/summary.json)|Fresh seeds 727120, 727130 and 727140. Zero false approvals and zero forbidden contacts in the two veto-enabled modes. [Disabling the approach veto](results/open/summary.json) produced 22 trials with forbidden contact.|Keep the veto. Report repositioning separately.|
|[Smaller residual](results/bench/summary.json)|Seed 728105. A 5 mm disc at both ends yielded 92 completions in 100, including 17 of 20 boundary cases. Seven of eight misses cleared. Case 21 left the brick rotated 3.27° after release.|Restore heading during backout. Keep the original trial counts.|

The paired check uses the last five received observations and requires at least three valid samples. The last two cannot both be missing. A sustained low-force pull lets delayed observations arrive. The [classifier](sight7b.py) checks both ends for plausible relative motion and height. The approach window is −9 to +7 mm along X and ±8 mm in Y around the planned entry. Loaded approach is limited to 18 mm radius. These are conservative go/no-go limits, not measured capture guarantees. The final seat check uses the surveyed lower pair and the observed wing location. A false lift means an approved pickup that subsequently failed the physical lift test.

## Lost views and clean withdrawal

The [fault probes](results/faults/summary.json) use four centered cases per condition in each camera mode. The initial implementation kept hold of the load on a seat veto. In the [revised probes](results/recovery/summary.json) the model lifts clear, returns to the surveyed pickup area, lowers the load, reverses and withdraws. All blackout, 500 ms latency and 15 mm camera-disagreement cases were rejected before commitment. The 35% loss probes included a seat veto in each mode. Both recovered. These small probes test decision paths. They cannot establish sensor reliability.

The [last backout revision](backout7b.py) changes only the recovery after an ambiguous or partial proof. The `square` profile uses the carrier heading while the guides are still in contact, applies 0.10 N downward effort for 0.30 s, then reverses at 0.014 N with 0.020 N downward effort. These are simulated controller settings. They are not instructions for forcing a jammed print.

[Paired replay](results/backout/summary.json) covers all 24 affected rejections from the final, 5 mm and revised fault panels. The initial recovery cleared 23. The heading correction cleared 24, including the 5 mm miss whose residual angle dropped from 3.27° to 1.22°. The replay asserts that approval and outcome are unchanged. It is a targeted replay of known misses, not a fresh reliability panel. The first-attempt rates do not change.

## Limits of the optical result

The default [synthetic cameras](sight7b.py) use a 32 ms sample period, 40 ms delay and 2.5% independent detection loss per landmark group. The overhead camera uses assumed 0.55 pixel and 2 mm depth deviations. The fixed side camera uses 0.45 pixel and 0.85 mm. The simulator projects known points and checks sight lines against collision geometry. It does not solve image correspondence, reproduce sunlight or model a blocked Lighthouse deck. The initial survey assumes an unobstructed view. Test the actual marker separation, depth stability, time alignment and missed detections before interpreting the corrected result. See [the bench procedure](BENCH_PLAN.md).
