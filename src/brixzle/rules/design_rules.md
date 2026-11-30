# Design rules

The designer, the critic and the director read this file. Each rule states a mechanism, says what to do about it in a brick design, and cites its source by key from [`citations.md`](citations.md). The rules explain the mechanics; none of them describes a design to copy. Use papers for mechanics and principles, never for brick, joint or structure designs (CLAUDE.md).

**How to cite a rule in a brief.** Name its id, for example `DR3`. A brief that proposes a change must say which rule it rests on.

**Labels.** A rule's evidence is one of:

- **paper:** stated in the cited source, and read in this repo (`citations.md` says how far);
- **principle:** standard mechanics that the cited source sets out; not checked against the source's text in this repo;
- **user observation:** found by the maintainer on hardware; not in any paper.
- **simulation:** found in this repo's sim and geometry, simulated, uncalibrated contact (#178). It cites the closest
  mechanics source and lists its runs on a Runs line; it holds until hardware or a paper says otherwise.

Results the loop produces are "simulated, uncalibrated contact" or "predicted, quasi-static 2D". A rule is not a result,
except a **simulation** rule, which the maintainer accepted from several results in a reviewed PR (#178).

<!-- Each rule starts with "## DR<n>." and has "Cites:" and "Evidence:" lines; tests/test_rules_corpus.py checks them. -->

Rules DR12, DR15, DR16 and DR17 were found on the twinhook line only and are in [`twinhook_notes.md`](twinhook_notes.md) (#206). DR20 (bias the aim) was retired when the drone came to aim at the drop zone's centre (#239) and is in [`retired_rules.md`](retired_rules.md). Their ids are not reused.

**The drop zone (#239).** The drone aims at the centre of a drop zone and drops the brick freely. The release may be off by up to 40 mm in x and y, between 5 and 40 mm above the seat, tilted up to 5° and yawed up to 5°; the score counts releases within 16 mm in x and y over two maps, the nominal release and the worst corner (`docs/requirements.md`). "The drop-zone error" below means all of this.

## DR1. A guide face must be steeper than its friction cone

- **Mechanism.** A brick sliding on a face under gravity alone keeps sliding only if the face's angle from horizontal is larger than atan(μ). At a shallower angle the friction cone holds the brick still: it sticks on the face (a one-contact jam).
- **In a design.** Make every guide face steeper than atan(μ_max) with margin. R6 asks for 8° above atan(0.4) ≈ 21.8°. A one-contact jam band in the jam analysis points at a face that is too shallow for its friction.
- **Cites:** balkcom-trinkle-2002, mason-1985
- **Evidence:** principle

## DR2. Two-point contact wedges when the friction cones see each other

- **Mechanism.** With two contacts on opposite sides of a part, the part can be held by contact forces that point straight at each other. That happens when the line between the two contacts lies inside both friction cones. For a peg in a hole, wedging needs two-point contact early in the insertion, at a depth below about μ times the diameter (Whitney 1982, eq. 49, l_w = μ·d).
- **In a design.** Keep two-point contact from forming while the brick is shallow: let one face guide it alone until it is deep, widen the clearance at the mouth, or set the two faces at angles whose friction cones cannot both contain the line between them. A band named "wedged" in the jam analysis is this rule.
- **Cites:** whitney-1982
- **Evidence:** paper

## DR3. Jamming is a matter of force proportions; wedging is a matter of geometry

- **Mechanism.** Whitney separates jamming, where the applied forces and moments are in the wrong proportion for the contact state, from wedging, which the geometry alone causes. A jam can clear if the push changes; a wedge does not.
- **In a design.** A dropped brick has one push, its weight, and no control of it. So treat every jam as geometric for the brick: change the contact geometry (face angles, where the centre of mass sits relative to the contacts) rather than hoping the load will vary.
- **Cites:** whitney-1982
- **Evidence:** paper

## DR4. A seat should hold without friction

- **Mechanism.** A rest that only friction holds is weakly stable: some solution of the dynamics stays still, but others move. If the normal forces alone can balance the load, the rest is strongly stable for every μ (Pang & Trinkle 2000, Theorem 1). Equilibrium alone can give false positives, and designing with weak stability is "not recommended".
- **In a design.** Shape the seat so its faces carry the brick's weight with normal forces alone: two faces that lean against each other under the centre of mass, not a ledge that holds by friction.
- **Cites:** pang-trinkle-2000
- **Evidence:** paper

## DR5. A rest that needs no friction, away from the seat, is a wrong valley

- **Mechanism.** The same test, applied to a rest in the wrong place: if the contacts there balance gravity without friction, the brick is stably at rest for every μ, so lowering friction or steepening one face will not free it. The jam analysis reports this as `needs_friction: false`.
- **In a design.** Remove the second valley: cut away or slope the ledge the brick sits on, so there is no stable rest between first contact and the seat. A friction jam (`needs_friction: true`) is DR1 or DR2 instead.
- **Cites:** pang-trinkle-2000, berretty-2001
- **Evidence:** principle

## DR6. Seat robustness is the room around gravity inside the stable wrench cone

- **Mechanism.** The set of external wrenches under which a part stays in a contact mode is a cone. A biasing wrench inside the strongly stable cone resists disturbances up to "the radius of the largest ball that would fit in the cone, centered on the biasing wrench" (Balkcom & Trinkle 2002, §8). For many shapes no constant wrench guarantees seating; the shape has to change (§10).
- **In a design.** Gravity is the biasing wrench. Contacts that are wide apart, and faces whose normals spread around the vertical, put gravity deeper inside the cone and make the seat tolerate more. If no seat holds across the drop-zone error, change the shape, not the parameters.
- **Cites:** balkcom-trinkle-2002, balkcom-gottlieb-trinkle-2002
- **Evidence:** paper

## DR7. Capture is the set of starts that end in the seat

- **Mechanism.** A compliant motion (here, sliding under gravity) succeeds from a region of starting poses, its preimage. A strategy is good when that region covers the whole uncertainty. Planning fine motion means growing the preimage until it contains the error.
- **In a design.** The drop-zone error is the uncertainty. Widen the region that slides into the seat until it covers that error in x and y, release height, tilt and yaw: lengthen guide faces and widen the mouth on every side, since the drone aims at the centre and the error has no preferred side. A capture limit inside the 16 mm disc in the jam analysis is this rule.
- **Cites:** lozano-perez-mason-taylor-1984, erdmann-mason-1988
- **Evidence:** principle

## DR8. Shape alone can sort a part into one resting orientation

- **Mechanism.** Without sensing, a sequence of actions can bring any polygonal part to one orientation up to symmetry, because the part's shape fixes a finite set of stable rests and how each action maps them (Goldberg 1993). Tilting a tray does the same with gravity (Erdmann & Mason 1988).
- **In a design.** Count the stable rests the brick has on what it lands on, inside the drop-zone error. Each one other than the seat is a wrong valley to remove (DR5). Fewer rests, with the seat's basin the widest, means more of the box seats.
- **Cites:** goldberg-1993, erdmann-mason-1988
- **Evidence:** principle

## DR9. Every contact transition from first touch should lead to the seat

- **Mechanism.** The contact states between two parts and the transitions between them form a graph. A task is reliable when every path the motion can take through that graph ends in the goal state.
- **In a design.** For the first contacts the maps show inside the 16 mm disc (corner on face, face on face), follow what the brick does next. A transition into a two-contact state with no exit is a jam (DR2) or a wrong valley (DR5); change the face it starts on.
- **Cites:** xiao-ji-2001, brost-1991
- **Evidence:** principle

## DR10. A longer engagement jams less (user observation)

- **Mechanism.** The maintainer found on hardware that lengthening a voxel like A/B's, by inserting a rod horizontally, reduced jamming. It was not measured further. It is consistent with DR2: a longer engagement relative to the clearance narrows the range of depths at which two-point contact can wedge.
- **In a design.** When two-point jams recur along X, try a longer brick or a longer engaging face before steeper ones.
- **Cites:** whitney-1982
- **Evidence:** user observation

## DR11. Systems that build with flying or climbing robots shape the parts to correct the robot's error

- **Mechanism.** Robotic construction systems put passive alignment into the parts themselves (TERMES's blocks; magnetic nodes and members; foam modules placed by quadrocopters), so a robot's positioning error is corrected by geometry at contact.
- **In a design.** Context only: these systems motivate R5 and R11. Do not copy their parts, joints or structures.
- **Cites:** petersen-nagpal-werfel-2011, lindsey-mellinger-kumar-2011, augugliaro-2014, jenett-2019
- **Evidence:** principle

## DR13. Keep the centre of mass over the supported side of a half-supported seat

- **Mechanism.** A brick that sits partly over its supporter's edge pivots about that edge. The more of its mass lies over the supporter, the larger the moment that holds it level while it engages. In the twinhook campaigns (#184), adding material on the supported side widened the error at which a corbel still built, with the full seat unchanged (simulated, uncalibrated contact).
- **In a design.** Bias mass toward the end of the brick that sits on its supporter in an overhang step (thicker walls or ribs there, lightening at the reaching end) before adding guide features. Check it on every reaching placement the score uses (overhangs 1, 2 and 3), at the nominal release and at the tilted corner.
- **Cites:** balkcom-trinkle-2002
- **Evidence:** simulation
- **Runs:** runs/rsi/all-placement-codex-20261122/iter-01/verified.json, runs/rsi/all-placement-codex-20261122/archive.json, runs/rsi/all-placement-20261122/iter-03/verified.json

## DR14. Stop a reaching brick's pitch before its first load-bearing contact

- **Mechanism.** A half-supported brick that has started to pitch outward keeps pitching through whatever it meets next. In the twinhook campaigns (#184), guides added downstream of the first contact took load only after the pitch had begun, and the brick still jammed short (simulated, uncalibrated contact, free drop). In a free drop nothing holds the attitude at any point, and a release tilted toward the reach (the corner map, #239) starts the pitch before the first contact.
- **In a design.** Give a reaching brick a reaction against outward pitch at or before its first contact with the supporter, not a guide downstream of it. Follow the load from first touch to seating (DR9) and check the net pitching moment at release, level and tilted.
- **Cites:** xiao-ji-2001, balkcom-trinkle-2002
- **Evidence:** simulation
- **Runs:** runs/rsi/all-placement-codex-20261122/iter-02/verified.json, runs/rsi/all-placement-codex-20261122/iter-04/diagnosis.md, runs/rsi/all-placement-codex2-20261122/iter-03/diagnosis.md

## DR18. A seat must hold the brick against the release twist

- **Mechanism.** Applies once the gripper is chosen (R10; a magnet released by yawing is the plan, #206). The drone releases a seated brick by yawing about 30 deg, so the passive magnet shears off its steel target (#206). The shear needs a torque about the vertical axis, and only the seat can supply it: contacts whose normals have a component around that axis, at some distance from it. A seat that holds against gravity and sideways pushes but not against twist lets the brick turn with the drone.
- **In a design.** Give every seat, including a half-supported one, faces that resist rotation about Z (walls or keys across the brick, not only a round or symmetric nest). Check it on the seat a reaching brick has, where engagement is shortest.
- **Cites:** balkcom-trinkle-2002
- **Evidence:** principle

## DR19. Joint clearances the printer can hold

- **Mechanism.** A joint that seats in simulation at a gap below what an FDM printer holds will not seat when printed: the printed faces meet early and the brick sits proud. The maintainer found gentle's seated gaps (0.08 and 0.15 mm) below what the lab's printer reliably holds (#190), and expects about 0.2 mm or more to work. A wider gap also widens the range of depths at which two-point contact cannot wedge (DR2).
- **In a design.** Keep every gap a brick seats into at about 0.2 mm or more, and buy back any lost hold with geometry (deeper engagement, DR10) rather than tighter fits.
- **Cites:** whitney-1982
- **Evidence:** user observation

## DR21. Hold a half-supported brick down between its pivot and its far contact, in both directions

- **Mechanism.** A brick that lands partly past its supporter's edge pivots about that edge. It settles level only if a reaction above it, a hold-down, pushes down on the far side of the pivot from the overhang, between the pivot and the contact farthest from it. A hold-down beyond the far contact, or one that bears only when the brick tips one way, leaves the other tilt free, and the brick perches or pitches out. A reaching brick can tip either way about its pivot, depending on which side of its aim it lands, so it needs a hold-down for each direction. In campaign 2 (#220) three designs without one tipped or perched on the reaching placements even near the aim (simulated, uncalibrated contact).
- **In a design.** For every half-supported seat, name the pivot, the far contact and the hold-down that stops each direction of tilt, and check that each hold-down's reaction acts between them. Work it out together with DR13 (mass over the supported side) and DR14 (stop the pitch before the first load-bearing contact).
- **Cites:** balkcom-trinkle-2002
- **Evidence:** simulation
- **Runs:** runs/rsi/radius-scratch-2/iter-02/diagnosis.md, runs/rsi/radius-scratch-2/iter-03/diagnosis.md, runs/rsi/radius-scratch-2/iter-05/diagnosis.md

## DR22. Retention engages only after y has centred

- **Mechanism.** Features that lock a brick in place along x (rails, keys, lips) also catch whatever they meet first. When a brick lands off in y as well as x, a retention feature that reaches its counterpart before the brick has slid to the middle in y lands on the wrong face, often a neighbour's, and holds the brick above its seat. In campaign 2 (#220) loomrail's interleaved rail tips caught the back brick on diagonal misses and held the reaching brick above its seat (simulated, uncalibrated contact).
- **In a design.** Order the contacts: the y guide acts first, and retention features start to engage only once the brick is inside the y tolerance they need. Check diagonal misses, not only misses along x or y.
- **Cites:** xiao-ji-2001
- **Evidence:** simulation
- **Runs:** runs/rsi/radius-scratch-2/iter-01/diagnosis.md

## DR23. The guide faces set the seat; retention walls stand clear during capture

- **Mechanism.** If retention walls also guide the brick, two opposing walls can take load at once, and their friction cones overlap (DR2): the brick is clamped above its seat, sometimes at many times its weight. If only the guide faces locate the seat, and the retention walls stay a clearance away until the brick has seated, the walls cannot wedge it. In campaign 2 (#220) edgekeel's opposing blade-lane walls clamped the corbel back brick above its seat even at the aim, and switchlip's socket walls caught the entry lips at the aim (simulated, uncalibrated contact).
- **In a design.** Let one set of guide faces define where the brick ends up. Give every retention wall at least the joint clearance (DR19) from the brick along the whole capture path, and check the contact forces at rest for opposing walls that both bear.
- **Cites:** whitney-1982, pang-trinkle-2000
- **Evidence:** simulation
- **Runs:** runs/rsi/radius-scratch-2/iter-04/diagnosis.md, runs/rsi/radius-scratch-2/iter-06/diagnosis.md

## DR24. The last part of a retention guide runs parallel to the insertion stroke

- **Mechanism.** A guide that is still sloped where the brick seats leaves the brick free to ride back up it, and it turns any sideways load at the seat into a lifting force. A last stretch parallel to the insertion stroke (the direction the brick moves as it seats) carries sideways load without lift, and the brick seats at a depth set by the stops, not by where the friction happened to hold it.
- **In a design.** End every retention guide with a short straight segment along `insertion_axis`, at least as long as the clearance it has to take up, after the sloped lead-in.
- **Cites:** whitney-1982
- **Evidence:** principle

## DR25. Capture is bounded by U/2 along x and D/2 across y

- **Mechanism.** On a lattice of pitch U, a release more than U/2 off along x is nearer the next seat than its own, so the brick ends in the wrong valley whatever its guides do. A release more than D/2 off across y misses the brick below and falls. So a cell smaller than twice the error the brick must catch cannot catch all of it: with the 16 mm floor, U and D must each be at least 32 mm. In campaign 2 (#220) yawsaddle (U = 22 mm, an 11 mm bound) and switchlip (U = 25 mm, 12.5 mm) could not reach the floor. The rules check this before any simulation (`R11.capture_x`, `R11.capture_y`).
- **In a design.** Choose U and D at least twice the floor, with room for the guides inside them, and keep the solid inside the cells (R2): wings that reach past D must be declared as part of D.
- **Cites:** lozano-perez-mason-taylor-1984
- **Evidence:** principle
