# Shopping list: gripper 1 and the heart-cam gripper 2 (#249)

Gripper 1 here is the fallback (gripper 1 plus the rubber-band plate). Both grippers share one pickup base, so its parts are bought once. Everything not listed is 3D printed.

**Three online vendors: McMaster-Carr, DragonPlate and Lee Spring.** Pick up glue and rubber bands locally. The springs are stock catalogue parts: a first version needed custom 0.05 N/mm springs (McMaster made-to-order, $250 a pack of 10), and the heart latch was redesigned around Lee Spring's stock springs instead.

## Buy

### Lee Spring ([leespring.com](https://www.leespring.com))

| Part | Qty to buy | Used for | List price (page table, 1-19 pieces) |
|---|---|---|---|
| [CI 008C 05 M](https://www.leespring.com/product/compression-spring-ci008c05m-music-wire), music wire, OD 0.102 in, wire 0.008 in, free length 0.5 in, 0.907 lbf/in | **4** (2 used, 2 spare: pick the two nearest 12.7 mm long) | Toggle springs | $7.68 each |
| [CI 008C 07 M](https://www.leespring.com/product/compression-spring-ci008c07m-music-wire), music wire, OD 0.102 in, wire 0.008 in, free length 0.625 in, 0.718 lbf/in | **3** (1 used, 2 spare) | Plunger return spring | $7.68 each |

About $54 for the seven before shipping and tax. The pages show prices (and "Product Category: Stock") but no stock count or minimum order, so check the cart. Ends are squared and the free-length tolerance is +-0.02 in (0.5 mm).

### McMaster-Carr

| Part | Qty to buy | Used for |
|---|---|---|
| [M4 hex nut, 18-8 stainless, 91828A231](https://www.mcmaster.com/product/91828A231/) | 1 pack of 100 (8 needed) | Gripper 1 and the base. The heart gripper uses none. |
| [M2 x 0.4 x 6 mm pan head screw, 18-8 stainless, 91200A102](https://www.mcmaster.com/91200A102) | 1 pack | Rocker pivot (check the page says M2 x 6 mm) |
| [M2 thin hex nut, 1.2 mm, stainless](https://www.mcmaster.com/products/uncoated-316-stainless-steel-hex-nuts/) | 1 pack | Rocker pivot (it must be the thin one) |
| [Stainless spring-temper wire, 0.024 in (0.61 mm)](https://www.mcmaster.com/products/wire/diameter~0-024/) | 1 foot | Cut to 3.5 mm for the follower pin |

### DragonPlate

| Part | Qty to buy | Used for |
|---|---|---|
| [Carbon rod, round, solid, 2 mm x 48 in](https://dragonplate.com/dragonplate-carbon-rod-2mm-x-48) | 1 (1219 mm) | **680 mm** needed: gripper 1 227.4 mm, heart gripper 400.0 mm, base 53 mm |

### Local

- Medium CA glue (1 bottle).
- Small rubber bands, about 2 mm wide.
- PLA for the printed parts (the heart gripper's part set is about 11.2 g with the light print settings in its 3mf) and a scrap of TPU for the 0.1 g strip.
- A few 0.2 and 0.4 mm shims (print them, or cut plastic card) to set the return spring's preload.

## Alternatives

| If you can't get | Use instead |
|---|---|
| The Lee springs | There is no tested substitute. The toggle's fixed end (A) was solved for CI 008C 05 only; another spring needs `g2_toggle_cad.py` re-run for it (and the CAD changed). The return spring tolerates any spring of about 0.09-0.14 N/mm whose free length matches the gap (15.8 mm), by changing the shims. |
| Carbon rod from DragonPlate | A hobby shop's 2 mm round carbon rod (RC aircraft). McMaster has no 2 mm round rod. |
| The 0.024 in pin wire | [0.6 x 4 mm dowel pins, 20 pack (Walmart)](https://www.walmart.com/ip/0-6x4mm-Dowel-Pins-20-Pack-Round-Head-Flat-Chamfered-End-Dowel-Pin/1637168844), or a dressmaker's pin. Measure with calipers. Amazon has no listing I could find. |
| The M2 screw and thin nut | [M2 x 8 mm nylon screw](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927) and [M2 nylon nut, 1.2 mm](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098) (DigiKey). Cut the screw to 6 mm. |
| CA glue | [Squadron BSI-107](https://squadron.com/bsi-107) or any medium CA from a hobby shop. |

## Carbon rod cuts for the heart gripper (mm)

Pin pieces 14.0 and 14.0; tie P 63.6; tie M 57.6; stub P 18.3; stub M 21.3; lobe rod P 63.6; lobe rod M 57.6; plunger rod about 75.6; two post rods about 7.2 each. Check the plunger and post lengths against the printed parts before cutting. Gripper 1's cuts are in `ASSEMBLY.md`.

## Tools

2.0 mm and 2.2 mm drill bits, a fine saw or cut-off wheel, calipers, fine sandpaper, a scale that reads 0.1 g (0.01 g if you can), a dust mask for cutting carbon.
