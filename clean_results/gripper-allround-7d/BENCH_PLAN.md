# G7D · Unpowered checks

**Hold the full print.** The [assembly](assembly.png) shows the sliding geometry. The vertical slide still needs retention and a spring seat. The closed shuttle also needs an assembly path before both spine stops are installed.

1. Check a short rail and sleeve coupon first. Measure breakaway force, travel and return in both directions under side load. Compare with the [assumed spring and damping settings](results/confirm/summary.json). At 1 N/m the fore-aft spring produces only 7.2 mN at full stroke. Binding would invalidate the model.
2. Fit positive retention, measure the finished mass and check the [5 g budget](REPORT.md). Verify the 7.2 mm hard stop and 23 mm compression stroke. Recheck the cycle with the measured limits.
3. Use a hand-held mock carrier, a loose [C brick](../gripper-allround-7c/brick/flat-key-x1.step) on a bare table and an open stack. Keep the drone disconnected. Confirm that all four pads reach the valleys before hooking. Mark the crossbars with transfer chalk. Stop if anything except the pads and intended fork surfaces touches the brick.
4. Reproduce [edge cases 69, 76 and 80](results/edge/rows.jsonl.gz) slowly by hand before testing a lift. Watch for binding, frame marks and a displaced brick on withdrawal. Check the fixed side camera can distinguish a partial hook from an empty fork. Record the overhead view too.
5. Only after those checks, hand-support the load during a low test pull. Set it on the intended seat, unload, reverse and lift the empty fork. Record every miss against the [recovery criteria](REPORT.md). No powered trial is part of this package.
