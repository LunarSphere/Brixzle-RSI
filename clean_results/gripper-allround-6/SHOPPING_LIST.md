# G6 · Gravity tongs and pickup station

**Buy one 2 mm solid rod, two M2 screw/nut sets and one bottle of gel CA.** Check existing supplies first. No steel balance weights, magnets, wire, springs, bearings or additional electronics. Use an existing [allround A](../22-allround/fable_allround-A.stl). Do not buy a custom brick.

## Buy these components

US listings checked online 2026-12-17. Prices are point-in-time public listings in USD. Confirm stock, length and checkout total before ordering. No order placed. Hardware masses below are calculated allowances pending weighing. [CAD dimensions](g6_design.py) and [budget](results/mass-budget.json) govern fit.

|Supplier and direct product|Exact variant and job|Minimum pack purchase|Installed air / ground|Cost used air / ground|
|---|---|---|---|---|
|[DragonPlate FDPR.080*48](https://dragonplate.com/dragonplate-carbon-rod-2mm-x-48)|Round, solid pultruded carbon, nominal Ø2 mm × 48 in. One main pin, two ties, two follower stubs and one station axle|1 × 48 in, $7.06|1.107 / 0.264 g|$1.29 / $0.31|
|[DigiKey • Essentra 50M020040P008](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927) · [price family](https://www.digikey.com/en/products/base-product/essentra-components/145/50M020040/485472)|Nylon M2 × 0.4 Phillips pan, 8 mm under head, Ø4 head. Through plate to board|2 loose × $0.14|2 × 0.070 / 0 g|$0.28 / $0|
|[DigiKey • Essentra 04M020040HN](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098)|Nylon M2 × 0.4 hex, 3.81 mm flats, 1.20 mm high. Above board|2 loose × $0.16|2 × 0.030 / 0 g|$0.32 / $0|
|[Home Depot • Henkel Loctite Gel Control 234790](https://www.homedepot.com/p/100371839)|0.14 oz nominal 4 g gel cyanoacrylate. Small dots on static PLA/carbon interfaces|1 × $3.98|0.12 / 1.00 g allocated|$0.12 / $1.00|

Three vendors if starting empty. Add two spare screws and nuts for $0.60 if shipping individual small parts. Shipping, tax, minimum order rules, availability by ZIP and adhesive losses are unknown. The unit prices assume singles. Existing compatible gripper hardware and adhesive are reusable if clean, straight, uncracked and the screw threads remain intact. Use the same rod stock as other prototypes. Reuse the original brick and test bases. Check [G1 station](../gripper-support/gripper-allround) against the new geometry before salvaging individual pieces. Its old guard ledges, weighted levers and assembly height cannot be assumed interchangeable.

## Rod cutting and compatibility

[Cut lengths and mass factors](results/mass-budget.json), dimensions in mm. Allow kerfs in addition to 275.4 mm. Use a dry fit before glue. Target ±0.10 length, end faces square. No wire required.

|Piece|Count × cut|Mass each g|Fit|
|---|---:|---:|---|
|Main pin|1 × 64.6|0.321|Fixed in 2.05 hub bores, free inside 2.25 arm bearings|
|P tie|1 × 61.6|0.307|Outer arms, 2.10 holes fixed, through both 2.30 arc slots|
|M tie|1 × 57.6|0.287|Inner arms, same fits|
|P follower|1 × 18.3|0.091|Fixed to outer arm at rocker end, 2.10 hole|
|M follower|1 × 20.3|0.101|Fixed to inner arm at rocker end, 2.10 hole|
|Station axle|1 × 53.0|0.264|Stand cheeks 2.10 fixed, 2.30 rocker holes free|

A sealed, smooth 2.00 ±0.02 mm **solid** round rod is the design target. Measure stock throughout. Do not infer actual diameter from the inch-based part code. Commercial nominal 2 mm stock may need light hand sizing of fixed bores. DragonPlate's approximate 0.214 oz over 1219.2 mm is consistent with the [model density](g6_design.py). A hollow tube changes the balance and bearing durability. Test the gauge first. Matching M2 nylon parts may substitute if the stack and head clear. The 3.7 mm plate and pad, assumed 1.5 mm board and 1.2 mm nut leave about 1.6 mm of screw protrusion. Gauge against the unpowered board outline and cable paths. Never force a nut against electronics. Nylon weights and cured adhesive uptake have not been verified. A [medium CA alternative](https://www.trainz.com/products/bob-smith-bsi-107-insta-cure-gap-filling-ca-glue-1-oz-bottle) is BSI-107, 1 oz, listed at $6.08 special order. Lower viscosity increases wicking risk. Coupon-test first.

## Print, tools and consumables

* [X2D project](print/gripper6.3mf) and [printing instructions](print/PRINT_GUIDE.md) cover four identical arms, two hubs, one spine, one plate, eight guide ribs, one each of base, stand and nest, two rockers and a separate pin gauge. Single material. Reserve 270 g of dry PLA. [Sliced total](print/slice-summary.json) 237.168 g including gauge, excluding the existing brick, purge overhead and spares. PLA cost allocation $4.74 at the embedded $19.99/kg. An optional spare arm costs about $0.015 in PLA.
* Existing tools assumed. Calipers, 0.01 g scale, narrow Phillips driver, small smooth pliers, fine saw and miter block, adhesive pick, 2.0–2.3 mm hand drills or reamers, masking tape, square, spacer shims, paper template, release film. Use eye protection, dust protection and protective clothing per [DragonPlate guidance](https://dragonplate.com/faq). Keep conductive dust away from electronics. Use ventilation and follow adhesive label and cure precautions. Bench jig and force measurement tools are in the [test plan](BENCH_PLAN.md). Tool and PPE prices excluded.
* Minimum initial hardware and glue spend **$11.64** plus existing filament allocation, or $16.38 counting that allocation. Additional assembly uses about **$2.13 airborne** including CA and PLA, **$5.91 ground**, $0.02 gauge, approximately **$8.06 complete** from stock. Theoretical linear consumption excludes saw losses and spoiled glue. A fresh set of fasteners is needed per installed device. No spare, new spool or optional tool purchase is included.
