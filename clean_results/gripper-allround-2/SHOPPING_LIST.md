# Shopping list for the fallback gripper and pickup base (#249)

Every non-printed part. The suppliers, sizes and prices are **copied from gripper 1's [SHOPPING_LIST.md](../gripper-allround/SHOPPING_LIST.md) (prices as seen on 2026-12-03); I did not look anything up in this session, so check prices and stock before ordering.** The two M2 screws and nuts of gripper 1 are gone (the plate is held by rubber bands); the bands are new.

## Buy

| Part | Need | Order | Mass each | Supplier, as in gripper 1's list |
|---|---|---|---|---|
| M4 hex nut, DIN 934, 7 mm wide, 3.2 mm high, 18-8 stainless (McMaster 91828A231) | 8 (4 gripper, 4 base) | 1 pack of 100, $7.25 | 0.73 g (steel DIN 934, Fabory 01100040001; weigh one) | [McMaster-Carr](https://www.mcmaster.com/product/91828A231/) |
| Carbon rod, **round, solid**, 2 mm x 48 in (DragonPlate FDPR.080*48), $7.06 | 280 mm in all (66.6 + 63.6 + 57.6 + 18.3 + 21.3 for the gripper, 53 for the base; the cuts are in ASSEMBLY.md) | 1 | 0.0049 g per mm, 1.1 g for the gripper's rods (from `design.CARBON`) | [DragonPlate](https://dragonplate.com/dragonplate-carbon-rod-2mm-x-48) |
| Rubber bands, small (about 2 mm wide, loops that stretch round the Crazyflie body) | 2 on the drone, a few spares | any pack | about 0.15 g each, a **guess**: weigh them (0.3 g for two is in the weight total) | no supplier chosen; you have used bands for mounts before. A local shop will have them. |
| Medium CA glue, 1 oz (Bob Smith BSI-107) | 1 bottle | 1 | not weighed (about 0.1 g in a gripper, not counted) | [Squadron](https://squadron.com/bsi-107): page not opened by me; any medium CA will do |

The nuts and the rod come to **$14.31** at the prices above (7.25 + 7.06), before bands, glue, shipping and tax (gripper 1's screws and nylon nuts are gone). A local hardware or hobby shop will likely have all of it.

## Why these fit

- **Nuts:** the arm and see-saw pockets are cut for a 7 mm hex. Use plain nuts, not lock nuts or nylon ones: their weight opens the arms.
- **Rod:** it must be round. Several cheap listings are square or flat. The SKU says 0.080 in, which is 2.03 mm.
- **Bands:** the plate's two end slots are 3.4 x 5 mm. A band needs to pass through a slot and round the drone: any band that is thin enough to go through and long enough to stretch about 80 mm.

## Print, don't buy

`fallback-g1/gripper1-rubberband-and-base.3mf` (four plates). The brick is not in it: `../22-allround/fable_allround-A.stl` and weighs 24.65 g (solid PLA, from `design.brick_body()`).

CAD masses of the printed parts at 100% infill (PLA 1.24 g/cm^3; the slicer will use less where the 3mf sets 15% infill; I did not run a slicer): gripper parts 8.4 g (4 arms 0.90 g each, 2 hubs 0.60 g each, spine 1.69 g, plate 1.95 g); base 402 g (plate 83.2, nest 54.9, ribs 8 x 23.8, stand 62.2, see-saws 2 x 5.8).

## Tools

2.0 mm and 2.2 mm drill bits, a fine saw or cut-off wheel, a ruler or calipers, fine sandpaper, a scale that reads 0.1 g, a dust mask for cutting carbon.
