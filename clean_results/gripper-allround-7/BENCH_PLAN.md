# G7E · Hand test

**Start with one loose brick and one rigid fork on a dummy carrier.** [Assembly drawing](assembly.png) · [Two-plate Bambu Studio project](gripper7.3mf) · [Mass and slicing audit](audit.json). No drone, power or pickup fixture is needed.

## Prepare the parts

1. Check the printer and material settings in the project against your machine. The [slice](audit.json) uses the X2D 0.4 mm nozzle, PLA and a 0.16 mm layer height. Plate 1 holds the complete fork. Plate 2 holds one brick. Remove the brim and supports. Inspect the underside of each lifting lip, all four openings and the two bottom flats. Reject a rocking brick.
2. Dry-fit the two orange bridges into the green spine, with both sets of hooks facing inward. The raised tab is near the first bridge. Check the 58 mm spacing. Fit the two purple guides under that bridge with the longer flat toward the second bridge. Fit the two teal heels under the second bridge. Set each pair 7.5 mm either side of the center plane. Fit the spine tab to the gold mount, bosses up. See the [CAD generator](rigid7e.py) and [guide definitions](../gripper-support/gripper-allround-7b/design7b.py).
3. Check the dry fit for square joints, loose laps, bent hooks and twisted guides. Secure the joints before a supported hand lift. Keep adhesive clear of the guide faces. Weigh the actual parts including fasteners and adhesive. The [mass allowance](audit.json) leaves little room below 5 g.
4. If you have the [G7B control C](../gripper-support/gripper-allround-7b/results/control) fork, reuse it. The lighter G7C spine uses different mating slots. Keep each spine with its own bridges.

## Observe a full cycle

- Place the loose brick on a flat table. Leave both long sides open. The [clearance check](verification.json) found interference with a neighboring row. Put the wider pair of openings at the long guides. Mark the intended seat on the table so displacement is visible.
- Support the carrier by hand. Let it yield sideways as the guides touch the crests. Check that all four tips can pass through the openings without catching the near lip. For the nominal [dry stroke](verification.json), start 6.4 mm back from carry position, lower to 4 mm below carry height, then slide forward 6.4 mm. Raise gently just enough to take up the slack. Support the brick from underneath. Stop on any one-sided catch, obvious bending, cracking or white stress marks.
- Reverse that stroke with the brick supported. Confirm the empty fork clears without dragging the brick. The simulated timing and forces in the [study](REPORT.md) are model inputs. Do not reproduce the rapid force pulse by hand.
- If the dry stroke works, use two more copies of plate 2 as the lower course for the full stack. Keep the same 58 mm pitch. Check set-down, unloading, reverse and empty withdrawal on the intended seat. Record any movement of the lower bricks, which were fixed in simulation.
- Film both ends of the fork with the fixed side camera and the plan view overhead. Check whether one hooked end can masquerade as two. Try centered entry, then approach progressively from either side and each end up to the 20 mm test radius. Include near-sideways and diagonal offsets. Count each initial miss even if it works after resetting by hand.

For every attempt log the two offsets, all four hook contacts, final seat, any unintended touch, whether the fork comes away empty and how far the brick moves. Stop if the brick is dragged, the lower course shifts or a failed engagement does not release. See [recovery limits](../gripper-support/gripper-allround-7b/run7b.py) for comparison. A hand test can reject this geometry and identify sticking. It cannot establish an airborne success rate.
