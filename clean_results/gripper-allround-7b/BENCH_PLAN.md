# Unpowered G7B trial

**Start with a single dry fit.** Use the [editable two-plate project](gripper7b.3mf), one loose brick on a plain table and a hand-supported dummy at the mount. The goal is to find out if the toes clear the slots and release without disturbing the brick. No powered carrier, radio, flight or autonomous movement is part of this test. See [assembly](ASSEMBLY.md) and the [simulation limitations](REPORT.md).

## Fit and release

1. Remove supports and check both feet on a flat surface. Check both pairs of slots with calipers against [the CAD](brick/flat-key-x1.step). Mark the wide end. Check that the 58 mm fork spacing and the 7.5 mm guide offsets are square. If the brick rocks or needs a fixture to stand, record a failure.
2. Dry-fit and perform the [centered hand stroke](ASSEMBLY.md#hand-stroke) with the carrier supported. Watch all four tips enter, slide beneath both crests, and go slack on reversal. Try a few millimetres of lift over the empty surface only after confirming four engaged toes. Support the load to recover any partial catch. Do not pull a jam free.
3. After the dry fit, bond and weigh the complete gripper, hardware and optical marks. Check the [mass budget](SHOPPING_LIST.md). Only then make two more bricks for a full seat. Leave the nearest rows empty. Place the lower bricks one pitch to either side of the intended center, with matching wide-end orientation. Check whether they move during release. The simulation fixes them in place.
4. With the hand support centered, confirm the same pickup, placement, 4 mm unload, 6.4 mm reverse and empty withdrawal on the stack. Check that the spine, guard envelope and mount stay clear and that no gripper part touches the lower course.
5. Mark offsets on paper beneath the surface, with no raised edges or locating holes. Try ±5 mm along each axis, then diagonals, then 10 mm only if the previous steps are clean. Use the larger 20, 30 and 40 mm offsets first as **no-contact camera rejection tests**. The [maps](results/capture.png) contain forbidden contacts during ungated attempts. Never push through a veto.

For each first attempt record both commanded and measured XY offsets, height and yaw, video timestamps, toe contact at all four corners, any unintended contacts, release, withdrawal, brick displacement and tilt. Use an independent side view or manual inspection for ground truth. Record a refusal, a stopped lift or an assisted recovery as a miss. A clean abort must leave the gripper empty and the brick upright on the pickup surface. A snag, fall, false engagement indication, disturbed lower brick or unexpected contact ends the series. Save the recording and inspect the interference before proceeding.

## Using the fixed cameras

![Projected overhead and side views](views.png)

The [pinhole model](sight7b.py) uses millimetres. The reference point of the pickup brick is (174, −236, 0) and the target is (174, 0, 11). X runs along the crests. These are proposed camera locations, with illustrative intrinsics. Measure the actual usable depth range and field of view at **both** ends of the stroke.

- Place the D455 overhead looking down. Survey both lower bricks before approach. Identify the asymmetric openings and the seam. The target lies between those bricks. In the model a correctly identified pair is supplied. An ambiguous or reversed pair must be rejected on the bench. Track two visible carrier references after the brick disappears beneath the carrier.
- Fix the D405 beside the work area, looking along +Y at the near wing and both stems. Keep the fixed cameras off the moving carrier. The [landmark check](results/screen.json) compares the planned stem and wing points with the STL. The D405 cannot see the far toes directly. Verify their engagement independently.
- Use a shared Lighthouse coordinate frame with +Z up. Use existing surveyed references or recordings. Do not connect to any aircraft from this repo. The maintainer's earlier `aerial-assembly/flight/README.md` (camera registration and projector sections) notes interference with Lighthouse when the D455 projector was enabled. Check passive illumination, depth texture, shadows and synchronization with the actual rig. No assumption of projector compatibility is built into the model.

## Recorded or streaming features

[bench7b.py](bench7b.py) reads externally detected 3-D **points**, not images. It prints advisory proof classifications. It contains no device drivers or commands for a vehicle. Supply a JSON file with keys `d455` and `d405`. Each value has `camera_m` and `world_m` arrays of the same four or more surveyed, spread-out 3-D points in metres. The fit estimates a rigid transform for each camera. Hold out additional points to check it. A 1 mm registration RMS limit is a proposed bench requirement, not measured accuracy.

Run `python bench7b.py calibration.json < observations.jsonl` from this folder. Each line is an object with `now_s`, optional `reset` (true at the beginning of each proof) and `frame`. Submit null for a missing frame. Use one synchronized clock. A frame contains the following fields.

|Field|Meaning|
|---|---|
|`d455_s`, `d405_s`, `lighthouse_s`|Acquisition times in seconds|
|`d455_m`|Two deck points in D455 camera coordinates|
|`fork_m`, `wing_m`|Two stem and two wing points in D405 camera coordinates|
|`lighthouse_m`|Carrier origin in the common surveyed frame after applying the deck offset|

Match the order and reference coordinates in [sight7b.py](sight7b.py). The template assumes the nominal heading and deck offsets. Re-check the offsets against the actual deck. The adapter rejects stale frames, time skew, bad geometry and disagreement. It shares the final engagement rule with the simulator. Its calibration and live input path have only been tested on [synthetic points](test_7b.py). The dynamic panels use synthetic delayed landmarks and idealized carrier state feedback, without measured Lighthouse or camera logs.

`hold` means insufficient evidence. `unload` means a partial or unstable grip. `empty` means the fork rose clear. `lift` means the visible features passed the test. Always confirm by hand. None of these messages certifies hidden toe engagement or authorizes a flight.
