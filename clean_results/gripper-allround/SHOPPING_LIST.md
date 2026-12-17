# Shopping list for the gripper and pickup base (#249)

Prices and stock as shown on 2026-12-03. Check them before ordering.

## Buy

| Part | Need | Order | Price seen | Link |
|---|---|---|---|---|
| M4 hex nut, DIN 934, 7 mm wide, 3.2 mm high, 18-8 stainless (McMaster 91828A231) | 8 (4 gripper, 4 base) | 1 pack of 100 | $7.25 a pack | [McMaster-Carr](https://www.mcmaster.com/product/91828A231/) |
| Carbon rod, **round, solid**, 2 mm × 48 in (DragonPlate FDPR.080*48) | 280 mm | 1 | $7.06 | [DragonPlate](https://dragonplate.com/dragonplate-carbon-rod-2mm-x-48) |
| M2 × 8 mm nylon pan-head screw (Essentra 50M020040P008) | 2 | 10, for spares | $0.14 each, $0.11 at 10 | [DigiKey](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927) |
| M2 nylon hex nut, 1.2 mm thick (Essentra 04M020040HN) | 2 | 10, for spares | $0.16 each, $0.13 at 5 | [DigiKey](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098) |
| Medium CA glue, 1 oz (Bob Smith BSI-107) | 1 bottle | 1 | not checked | [Squadron](https://squadron.com/bsi-107) (**page not opened**; any medium CA will do) |

About **$17** before glue, shipping and tax. A local hardware or hobby shop will likely have all of these and save three shipping fees.

## Why these fit

- **Nuts:** the arm and see-saw pockets are cut for a 7 mm hex. Use plain nuts, not lock nuts or nylon ones: their weight opens the arms. The design assumes 0.73 g each (a steel DIN 934 figure from Fabory). I expect stainless to be close, but weigh one.
- **Rod:** it must be round. Several cheap listings are square or flat. The SKU says 0.080 in, which is 2.03 mm.
- **Screws:** plate and boss (3.7 mm) plus the board (about 1.5 mm, from the frame mesh) plus the nut (1.2 mm) make 6.4 mm, so 8 mm leaves about 1.6 mm spare.

## Print, don't buy

- `gripper-and-base.3mf`: about 242 g of PLA in total (Bambu Studio estimate).
- The brick: `../22-allround/fable_allround-A.stl`. It is not in the 3mf. The mass budget assumes 24.7 g (solid PLA).

## Tools

2.0 mm and 2.2 mm drill bits, a fine saw or cut-off wheel, a ruler or calipers, fine sandpaper, a scale that reads 0.1 g, and a dust mask for cutting carbon.
