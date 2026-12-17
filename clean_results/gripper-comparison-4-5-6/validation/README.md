# Release audit · 17 December 2026

**Bench prototypes only.** The [recommendation](../FINAL_RECOMMENDATION.md) approves an inexpensive manual experiment with an unpowered fixture. It does not approve deployment, flight, simultaneous filling of neighboring rows or automatic operation. The work exceeded the repository's 30-minute rapid-prototyping target during additional true-thrust checks and release validation. Three independent design owners used one checkout. Each retained its original runs, consulted the earlier CAD and reported concept, prototype, optimization and manufacturing status. This independent review re-read final exports and reran the mechanical and print checks.

|Check|Evidence|Disposition|
|---|---|---|
|Original brick, plate pitch and accessible regions|[Stock solid](g1-geometry.json), [keyed mixed seats](g4-geometry.json), [spring](g5-geometry.json), [gravity](g6-geometry.json)|Registered contact geometry fits in an open row. Same-height side neighbors interfere. Full continuous collision freedom is unproven.|
|Mechanical energy, force, retention and release|[G4 load path](../../gripper-allround-4/results/mechanics.json), [leaf balance](../../gripper-allround-5/results/mechanics.json), [G6 mass and moments](../../gripper-allround-6/results/mass-budget.json), [reaction replays](../results/g6-stroke.json)|Feasible individual motions without an electrical actuator. Timing, re-lift and support impacts prevent autonomous acceptance.|
|CAD to part count|[STEP reopen, paired mesh volumes and quantities](exports.json)|30 valid individual STEP solids. 16 + 25 + 22 printable instances, including all coupons and each station. Hardware omitted from plates.|
|Printer and materials|[G1 control](g1-project.json), [G4](g4-project.json), [G5](g5-project.json), [G6](g6-project.json)|Checked X2D 0.4 mm, primary PLA, transforms, footprint, object names, first layer, counts and actual extrusions. CLI opened and re-sliced 17 new plates and the G1 airborne plate. T-command diagnostics remain. No GUI or machine verification.|
|Critical layers|[G4](g4-layer.png), [G5](g5-layer.png), [G6](g6-layer.png) and each print guide|Toolpaths present on sampled sections. Inspect G4 closure sag, G5 thin spring tracks, G6 pin fits and bridge on actual parts. Physical support removal, bearing tightness and bond quality unverified.|
|Airborne vs discarded mass|[Ledger](../mass-comparison.json), [order and cuts](../COMBINED_SHOPPING_LIST.md)|All within target gripper bands by estimate. Rod cuts checked against model lengths and vendor data. Nylon, glue, actual printed mass and stock tolerances still require weighing and gauges.|
|Controllers, tolerances, retries, support and withdrawal|[Source hashes and matched cases](../results/score.json), [paired body-axis and expanded gravity results](../results/review.json)|Reporting distinguishes terminal clearance, pre-unload seating and native vetoes. None meets the complete-cycle goal. A single cycle does not verify reliable resets over repeated use.|
|Assembly, print order, parts and media|[G4 manifest](../../gripper-allround-4/GRIPPER4_MANIFEST.md), [G5](../../gripper-allround-5/GRIPPER5_MANIFEST.md), [G6](../../gripper-allround-6/GRIPPER6_MANIFEST.md), [seven sampled movies](preview.png)|CAD films illustrate assembly. Simulation films show selected uncalibrated runs, not every controller variation. The separate comparison film uses the common eased transport trace. No actual build recorded.|

## Executed checks

Run from the checkout root with the [benchmark environment](../benchmark/README.md). Individual tests are deliberately separated to avoid ambiguous local CAD module names. The design suites passed 5, 7 and 14 tests respectively. The independent review passed 26 tests. The final comparison suite also audits local Markdown file links, source hashes, pair selection, summary reconstruction, carrier force directions and manufacturing files.

~~~sh
.venv/bin/python -m pytest -q clean_results/gripper-allround-4
.venv/bin/python -m pytest -q clean_results/gripper-allround-5
.venv/bin/python -m pytest -q clean_results/gripper-allround-6
.venv/bin/python -m pytest -q clean_results/gripper-comparison-4-5-6/validation
BRIXZLE_WORKERS=3 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q -m 'not slow' -n 3 --dist=loadfile
~~~

Repository run with the last command passed 568 and skipped six in 170.02 s. One test needed an offscreen GL context and five needed historical local Fable sources. The slow category was excluded. Two earlier runs each passed 567 with one environment-dependent failure. A worker cap of two conflicted with the test that assumes a default other than two, and a cap of one disabled an expected two-worker pool. Using three satisfied both without changing shared code. The earlier failure lines were `tests/test_round_infra.py:46 AssertionError` and `tests/test_tools.py:132 assert [] == [2]`. No unrelated edits were needed.

CLI timings for project audit and slice are in each project JSON. Simulation wall times, random inputs and individual failures are in the linked result files. The historical G1 report was not regenerated. Only its explicitly documented comparison checks ran in this review.

### Station tray follow-up

[Six isolated Studio runs](tray.json) on G6 returned success, with four ZFiller diagnostics localized to the station tray on plate 2. All 25 tray layers contained outer-wall paths. [Layer plots](tray.png) show the first layer, the layer with the most bridge extrusion at 3.08 mm and the upper surface. The commanded pattern is continuous at the inspected scale. Check the pocket shoulders, infill contact and sag in Preview and on the part. This separate warning was absent from the airborne and gauge plates. Preserve the raw generated STEP whitespace, slicer diagnostics and experimental patches when comparing output. They account for whitespace warnings in an unfiltered Git diff.

To repeat from the comparison directory with the [review environment](../benchmark/README.md), use the following commands.

~~~sh
out=$(mktemp -d "$PWD/../../runs/gripper-review-tray-XXXXXX")
for i in 1 2 3 4 5 6
do
  mkdir "$out/$i"
  python benchmark/slice_locked.py --slice "$i" --outputdir "$out/$i" "$PWD/../gripper-allround-6/print/gripper6.3mf" > "$out/$i/cli.log" 2>&1
done
python -m benchmark.tray "$out"
~~~
