# G7F hand assembly

**Start with the [mount and spine test print](mount-fit.stl).** The two loose pieces are the full-size joint with the surrounding structure cut away. Print them flat as supplied, at 100% scale in mm, with the material and settings you intend to use. The [X2D project](gripper7f.3mf) includes the same two pieces on the left of plate 1 and adds the guide and bridge tests. Choose either starting point.

[Watch the assembly](assembly.mp4) · [Open the assembled CAD](assembled.step) · [Print settings and estimates](audit.json)

![Mount cross section with both hooks and ledges, guide slots, and complete fork](assembly.png)

## Fit the mount first

1. Hold the spine upright with both little hooks pointing right, as in the drawing. Hold the mount with its two recesses facing up. Look down into each hole. The shelf should be on the **right**. If the shelves are on the left, turn the mount end for end, keeping the recesses up.
2. Lower the mount over both hooks without bending them. It should sit flat on the two shoulders with the mount sticking out slightly to the right.
3. Hold the spine still and slide the mount **left 1.8 mm** until the ends of the rectangular block line up with the shoulders. Look for a shelf under each hook. A light straight lift should bring the other piece along. Do this over a table with your fingers supporting both pieces. Do not pry or load the sample.
4. Slide back to the right before lifting the mount off. If it jams, check for a flared first layer, strings or material inside the two steps. If you cannot seat both hooks, or the mount lifts straight off when seated, stop here. Record which movement failed. The [CAD](joints7f.py) allows 0.15 mm on each side and 0.16 mm vertically above each shelf.
5. Rehearse bonding on the sample. Use an adhesive intended for your PLA and the joint gap, following its application and cure instructions. Put a small amount on the mating sidewalls and shoulders. Keep the insertion path clear. Seat and slide while the adhesive is still workable. Hold the ends flush and square through cure. Check the cured sample for reverse sliding, cracking and separation. If a hook breaks or the bond lets go, stop before printing the complete fork.

## Check the guide slots

On plate 1, the remaining four pieces make a second sample. Lower the middle notch of the orange bridge over the short green spine stub. Push the purple and teal stems up into the two smaller slots from below. The U-shaped tips straddle the bridge. Both stems should stop with the tops level with the surrounding edge of the bridge. The slots set the spacing. Do not force the tips apart. A loose, skewed or split fit is a reason to stop.

## Assemble plate 2

Dry-fit all parts before bonding. Use the [drawing](assembly.png) for orientation. The colors identify parts in the drawing only.

- Stand the spine with its hooks pointing right. Drop both bridges onto the two upward-facing spine slots. The lifting tips point inward across the brick.
- Fit **both long guides** under the bridge near the mount. The longer flat at the crest of each guide points toward the far bridge. Fit **both short heels** under the far bridge, with their sloping ends pointing back toward the long guides. The slots locate the stems, but you can still install the wrong part or reverse it.
- Install the mount last with its round screw bosses up. Use the same lower-and-slide motion as the test print. Check the two bridges are square to the spine and all stems sit parallel. Mark each part's orientation before taking it apart.
- Bond one joint at a time in the same order. Keep adhesive away from the lifting tips, guide slopes, screw holes and upper mounting faces. Support the assembly while it cures. **The hooks still allow reverse sliding until bonded.** Weigh the completed fork including adhesive and hardware. The [slicer estimate](audit.json) leaves only about 0.017 g under 5 g.

## Unpowered check

Use a dummy carrier over a table. Keep the brick supported and both long sides open. Reuse the G7E brick or print plate 3. Follow the [G7E hand stroke](../gripper-allround-7e/BENCH_PLAN.md#observe-a-full-cycle) with the G7F fork. Check for mount shift, web bending and uneven release at each step. Stop on movement at a joint, stress whitening, cracks, one-sided engagement, dragging or a failure to withdraw. Use the fixed side and overhead views to record what happens. This check cannot establish flight performance.
