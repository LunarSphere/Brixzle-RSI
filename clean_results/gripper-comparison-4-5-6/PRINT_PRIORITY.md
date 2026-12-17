# Print priority for an unpowered bench

**Start with the [fixed fork, G4](../gripper-allround-4/print/gripper4.3mf).** If the upper brick must be unmodified, start with the [gravity gripper, G6](../gripper-allround-6/print/gripper6.3mf) instead. Test release before committing to station printing. The projects are editable and were actually sliced on the X2D profile. No physical print or printer connection was attempted.

|Build in order|Print now|Estimated cost in existing PLA|Continue only after|Remaining plates|
|---|---|---:|---|---|
|[G4 fixed fork](../gripper-allround-4/print/PRINT_GUIDE.md)|6 gauge, 1 airborne, 2 keyed brick • 30.42 g, 2 h 57 min|$0.61|Clean 4 mm drop and 6.4 mm reverse without re-lift. Check tilt under side load|3 receiver, 4 stops, 5 saddles|
|[G6 gravity](../gripper-allround-6/print/PRINT_GUIDE.md)|6 gauge, 1 airborne • 6.73 g, 38 min|$0.13|Free pivot return and release on a supported original brick|2 tray, **both** 3 and 4 ribs, 5 closure|
|[G5 spring](../gripper-allround-5/print/PRINT_GUIDE.md)|2 gauge and leaf, 1 airborne • 5.83 g, 35 min|$0.12|Measured spring moment within the fixture's closing and return limits|3 floor, 4 and 5 guides and closure|

[Mass and time basis](mass-comparison.json) · [Order once](COMBINED_SHOPPING_LIST.md) · [Decision and comparison](COMPARISON.md)

## Before any print

Open as a project, with embedded presets, dry 1.75 mm Bambu PLA Basic in slot 1, primary 0.4 mm nozzle and textured PEI. Keep parts flat as supplied. Re-slice locally after checking the active X2D firmware-compatible machine preset and bed. Studio's CLI accepted all plates but logged invalid T65279 and T65535 commands in the inherited machine sequence. The same messages appeared on the legacy control. Inspect the local start/end sequence, extruder assignment and Preview. If unresolved in the installed release, stop before sending. There is no raw machine job here.

Inspect first contact, hole continuity, support and seam placement. G5 uses a 0.20 mm layer override for the three-layer leaf. G4's upright modified brick uses tree support. Check the [short internal closure](../gripper-allround-4/print/slice/shells.png) and clean all wing surfaces. G6 has support-free arm bearings. Check the bridge over the stand holes. Coupons determine needed compensation. Weigh printed parts and the assembled mechanism. The simulations cannot certify printed clearances.

## G4 gates before printing the receiver

Use the [fork bench procedure](../gripper-allround-4/BENCH_PLAN.md) over padding. Verify all four slots are clear, fork spacing 58 ±0.2 mm and tip height mismatch ≤0.25 mm. Hold 20 mm above the tray for 60 seconds, ten times. Set the brick on both seats, lower just the carrier 4 mm, reverse 6.4 mm and lift through the slots. Stop on any re-lift, binding, whitening or bond shift. Sliding force must be below both 0.03 N and half the measured force that moves the brick 0.5 mm. If a partly supported brick comes away with the fork, withhold the receiver.

## G6 gates before printing the station

1. **Free return.** On a level inert board template, measure the diameter of the carbon at each bearing and check gauge fit. Open both pairs from closed to at least 27° unaided within 0.65 s for 20/20 attempts. Repeat at each end of the axial clearance. Any sticky pivot disqualifies the assembly.
2. **Release stroke.** Hold a real, unmodified A brick over padding. Lower it onto a completed test course. Once both ends are supported, permit only the carrier to move down. Use 0.25 mm steps and a hard jig stop at 3.5 mm. Check hooks clear without touching a lower wing. Repeat with only one end initially supported and ±5° skew. Stop at any scrape, re-lift, catch, drop or early release. The actual hook geometry can intersect the lower course if still closed at 5 mm. No onboard vertical stop is claimed.

Follow the full [assembly guide](../gripper-allround-6/ASSEMBLY.md) and [bench checks](../gripper-allround-6/BENCH_PLAN.md). Require both long sides clear on all three designs. A template keeps the aircraft out of this procedure.
