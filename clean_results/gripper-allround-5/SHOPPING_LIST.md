# G5 • shopping list for one bench build

US catalog checks on 2026-12-17. Prices in USD before tax, shipping and minimum-order fees, which are unknown. The links were checked online or via indexed supplier listings. Confirm live stock and basket price before ordering. No order has been placed.

## 1. Buy these components

| Supplier and direct link | Item and compatibility | Needed / order | Unit and order cost | Estimated installed mass |
|---|---|---:|---:|---:|
| [DragonPlate FDPR.080*48](https://dragonplate.com/dragonplate-carbon-rod-2mm-x-48) | Pultruded unidirectional solid **round 2 mm** carbon, 48 in. Pivot, ties, station followers and axle. Supplier lists 0.214 oz for the length | 275.4 mm plus kerfs / 1 rod | $7.06 | 1.107 g airborne, 0.264 g station |
| DigiKey [Essentra 50M020040P008](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927) · [family pricing](https://www.digikey.com/en/products/base-product/essentra-components/145/50M020040/485472) | M2×0.4 nylon Phillips pan head, 8 mm below head, 4 mm head diameter. Secures mount | 2 / 2 bulk singles | $0.14, $0.28 | 0.07 g each allowance |
| DigiKey [Essentra 04M020040HN](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098) | M2×0.4 nylon hex nut, 3.81 mm across flats × 1.2 mm | 2 / 2 bulk singles | $0.16, $0.32 | 0.03 g each allowance |
| [Bolt Depot #4784](https://boltdepot.com/Product-Details?Category=Nuts&Color=&ExtraLabelText=Wrench_size%3A_%7BWidth_across_the_flats%7D&Height=3.2mm%0D&Height_Max=3.20mm&Height_Min=2.90mm&Subcategory=Hex_nuts&SupplierInstructions=DIN_934_Class_8_Zinc_plated&Thread_density=Coarse&Thread_direction=Right_hand&Units=Metric&Width_across_the_flats_Max=7.00mm&Width_across_the_flats_Min=6.78mm) | Zinc-plated steel DIN 934 M4×0.7 full hex, 6.78–7.00 mm AF, 2.90–3.20 mm thick. Two weights in each station lever. Maker unspecified | 4 / 4 singles | $0.05, $0.20 | 2.92 g station allowance |
| Home Depot [Loctite Professional 2239853](https://www.homedepot.com/p/302291490) | Liquid cyanoacrylate, 20 g. Rigid joints only | one shared bottle | $7.98 | 0.08 g airborne and 1 g dock budget |

The rod mass follows the catalog's approximate linear mass. Screw and nut masses are **allowances**. The inherited station calculation uses 0.73 g per nut. A [DIN 934 alternative from Accu](https://accu-components.com/us/hexagon-nuts/456433-HPN-M4-C8-Z) lists 70 g per hundred. Check the complete lever's lift, even for nominally identical nuts. No actuator, steel ballast on the aircraft, purchased spring, bearing or battery.

## 2. Reuse before ordering

Reuse clean #1 carbon offcuts, M2 hardware, four of its M4 nuts and CA. An intact #1 nest, lever pair, stand and **ribs** match the shapes if their pitch and height match the supplied STLs. The complete #1 base has a different guard-center datum. Use G5's pocket plate and locate the ribs at G5's datum. An old plate may introduce a few mm of station error. Use the [unchanged reference brick](../22-allround/fable_allround-A.stl).

## 3. Print list

One [editable G5 project](print/gripper5.3mf) contains four jaws, two leaves, one each spring-hub, stop-hub, spine and mount. It also contains a spare test leaf, fit gauge, pocket plate, eight ribs, nest, stand and two levers. See the [print guide](print/PRINT_GUIDE.md).

## 4–7. Filament, consumables, tools and spares

- Load unfilled PLA Basic, 1.75 mm. Reserve 230 g for the 208.68 g slice and starts. About 6 g suffices for the test coupon and airborne set before starts. Cost below assumes $20/kg of existing stock. A new spool is outside the hardware estimate.
- Use fresh CA and a toothpick. Keep away from pivots. Test the bond on offcuts before loading a rod. Bob Smith BSI-107 medium CA can replace the liquid product after a bond test.
- Already-owned tools assumed at zero additional cost. Calipers, small vise, steel scale, fine saw suitable for carbon, eye protection, carbon dust control per supplier safety instructions, fine file, pin vise, 2.0/2.1/2.2/2.3 mm bits, small Phillips driver, tweezers, 0.01 g scale, thread and test weights. A kitchen scale alone may lack resolution.
- Optional replacement leaf can use the coupon if it survives calibration undamaged. A fresh pair consumes about 0.15 g. One spare jaw is about 0.47 g. Add one spare fastener pair for $0.30 at single-unit pricing.

## 8. Rod cuts

| Label | mm | g from supplier length |
|---|---:|---:|
| Pin | 64.6 | 0.321 |
| Tie P, outer pair | 61.6 | 0.307 |
| Tie M, inner pair | 57.6 | 0.287 |
| Stub P | 18.3 | 0.091 |
| Stub M | 20.3 | 0.101 |
| Station axle | 53.0 | 0.264 |

Aim for ±0.1 mm on length. Allow saw loss. No wire cuts. Reject tubes, rectangular stock and splintered rods. Confirm a sample runs freely in finished pivot holes and the arc slots. Data from [CAD dimensions](print/gripper5.json) and [mass budget](results/mass-budget.json).

## 9. Why the order fits

- Nominal Ø2 mm stock in 2.25 mm jaw bores and 2.30 mm arc tracks. The hub fixed bores are 2.05 mm. Ties and stubs use 2.10 mm fixed bores. The SKU's .080 in could mean 2.032 mm. Measure actual diameter and finish the gauge by hand before touching working parts.
- Two 2.20 mm bores 30 mm apart. The mount and pad stack is 3.7 mm, leaving 4.3 mm under each screw before a representative 1.5 mm board and 1.2 mm nut. Confirm actual board thickness and headroom on a dummy fixture. A matching nylon M2 pan head is an acceptable substitute.
- Lever pockets are 7.1 mm AF through 13 mm. Center a plain steel nut in each. Do not install locknuts. The lift check in the [bench plan](BENCH_PLAN.md) determines acceptance.

## 10–11. Cash and consumed cost

Minimum hardware order $7.86 across three suppliers, $15.84 with new glue from a fourth. One rod covers four full sets before excessive kerf loss. Airborne consumed hardware $1.89 ($1.29 carbon + $0.60 nylon), dock hardware $0.51 ($0.31 axle + $0.20 weights), CA allowance $0.43 and PLA $4.17. Total consumed about **$7.00 per complete set** or **$2.02 for a replacement gripper** ($1.89 + $0.03 CA + $0.10 PLA). No brick, tax, shipping, electricity or tool purchases included.
