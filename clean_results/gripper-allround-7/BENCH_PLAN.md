# G7 bench checks

**Use an inert sled over padding. Leave the vehicle disconnected.** A jammed fork can overturn the carrier when pulled. The [unguarded run](results/unguarded/summary.json) includes a simulated guard strike. The [travel check](cycle7.py) is an experimental bench condition. Its accuracy and usefulness on a vehicle are unknown.

## Before a lift

1. Use a plain level surface. Mark the brick pose on paper without touching the sides. No fixtures may hold, locate, or right the brick. Use a loose overhead catch for the sled so a jam cannot overturn it. Keep hands out of the suspended path.
2. Weigh the complete gripper, cleaned brick and positioning hardware. Compare with the [budget](SHOPPING_LIST.md). Stop if a joint slips, a guide bows, a flat rocks, the assembly exceeds 5 g, or the combined payload exceeds 35 g with the deck.
3. Follow the [dry fit](ASSEMBLY.md). Record the actual four slot widths, flatness, fork spacing, guide offset, tab engagement and centered clearance. Compare to the [CAD gaps](verification.json). Use separate witness marks for the guards, frame, mock rotor discs, nearby courses and table. Any witness transfer outside the fork or skid contact with the intended brick fails the trial.
4. With the sled supported, slowly introduce a small skew. Watch for a single hook catching while its mate remains above the ledge. Stop on binding. Never use the full load to free a partial engagement.

## Check the short pull first

- Measure carriage motion with a dial indicator or calibrated side video. Record the rise from the end of the slide through slack take-up. Inspect all four tips independently and note whether the brick rotated, moved sideways or lifted at one end.
- The [model](cycle7.py) tests 1.7–6.0 mm of rise during a 0.24 s light pull. These are proposed rejection limits derived from simulated cases. A reading inside the window does not prove engagement. Compare successful and deliberately incomplete dry fits before trusting a threshold. Stop if these groups overlap or measurement uncertainty masks the difference.
- Reject a short or excessive rise. Lower and support the sled, inspect the toes and free them manually. The simulated side motion during rejection has no hardware evidence. Do not use it to force a jam loose.

## Progress only after an even hand lift

- Start centered and lift just clear of the table over padding. Check load sharing and slow stops in both directions. Log creep, cracking, tilt, slip, remaining clearance and permanent set after unloading.
- For placement, use two free lower bricks in the running bond with both long sides open. Check seating at both ends before lowering the carrier another 4 mm. Reverse slowly under light downward pressure. Verify the brick remains seated during withdrawal. Record motion of each support. A re-lift, caught toe or disturbed lower course is a failure.
- Repeat at modest offsets first. Use the [level ring samples](results/rings/summary.json) to choose subsequent positions, including both signs along X. Stop escalating after a missed engagement or unsafe contact. Check yaw separately and then in combination with translation.
- Record every attempt, including refusals, first contact, key measurements, reason for stopping, before/after photos and the condition of all bonds. Separate first-pass outcomes from retries. Recheck after wear and any change in print or glue. Keep the result on the bench pending a separate review.
