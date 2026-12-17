# G4 shopping list

## Buy these components

US listing check on 2026-12-17, before freight and sales tax. Stock and prices can change. Counts below are for one complete fork plus receiver. No order placed.

|Item and source|Required and suggested buy|Listing price|Consumed|Installed estimate|
|---|---|---|---|---|
|[Essentra 50M020040P008 at DigiKey](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927), nylon 6/6 M2 × 0.4 Phillips pan, 8 mm under head, board attachment|2 bulk singles, buy 2|$0.14 each|$0.28|budget 0.07 g each, 0.14 g|
|[Essentra 04M020040HN at DigiKey](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098), nylon M2 × 0.4, 3.81 mm across flats, 1.20 mm high|2 bulk singles, buy 2|$0.16 each|$0.32|budget 0.03 g each, 0.06 g|
|[Loctite Gel Control 234790 at Home Depot](https://www.homedepot.com/p/100371839), clear cyanoacrylate, 0.14 oz, nominal 4 g|1 applicator|$3.98|~$0.60 for 0.60 g|0.10 g airborne and 0.50 g on ground, estimated|

The [DigiKey family listing](https://www.digikey.com/en/products/base-product/essentra-components/145/50M020040/485472) and [Essentra drawing, p. 37](https://media.digikey.com/pdf/Data%20Sheets/Richco%20Inc%20PDFs/Fasteners.pdf#page=37) back the bulk screw thread, head and length. [Bagged 50M020040P008B](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008B/26886614) at $0.16 per single is equivalent. The company has not specified installed weights here. These are conservative allowances based on small molded nylon fasteners. Check by weighing the pair and the bonded assembly. Use BSI-107 medium CA from the [combined list](../gripper-comparison-4-5-6/COMBINED_SHOPPING_LIST.md) to consolidate purchases, or a compatible gap-filling medium or gel CA only after verifying adhesion on spare printed PLA. Allow the label's full cure time.

## Reuse and compatibility

1. Reuse the first tongs' same nylon pairs if straight and undamaged, and usable CA from another build. No purchased station mechanism, rods, nuts for balance, springs or bands.
2. A 2.3 mm printed clearance bore passes the M2 shank. A 3.7–4.0 mm head bears on the underside, inside the 10 mm plate width. With 3.7 mm of mount including boss, approximately 1.5 mm board and 1.20 mm nut, nominal thread left over is 1.6 mm. Check actual board and deck clearance with a template. Do not shorten the bearing stack or force a deck over a screw. Substitute nylon of the same pitch, head footprint and grip length. Recheck mass and clearance for all substitutions.
3. Cut list is empty. No wire, rods, or custom fabrication.

## Print, tools and spares

- [Project and plate order](print/PRINT_GUIDE.md) cover two forks, one spine, one mount, one keyway brick, one nest, one frame, four stops, four saddles and one gauge. Only the new brick has the entry keyways. Keep the existing foundation and lower bricks.
- Plan for 190.40 g PLA with supports and coupon. Reserve at least 220 g of dry 1.75 mm PLA Basic including calibration and losses. The project cost model uses $19.99/kg from [Bambu settings](bambu-x2d-settings.json), not a new retail quote. Use the filament you have after validating the gauge. No color changes.
- Tools assumed on hand include calipers, flat plate, square, small Phillips driver, smooth-jaw pliers, side cutters, fine abrasive, disposable CA applicator, eye protection, 0.01 g balance, ruler, a small push/pull gauge or thread and measured hanging masses for the bench. No tool or shipping prices assumed.
- Optional spares include one extra screw and nut ($0.30 at single prices) and two extra forks (~1.72 g PLA). Bonded assemblies may be more practical to reprint whole.

## Cost

- Initial hardware and adhesive checkout **$4.58** at two suppliers if nothing is reused. Of this, $0.60 is fasteners. No shipping estimate.
- Air hardware per fork $0.60 plus ~$0.10 CA, station ~$0.50 CA. At the profile rate, PLA costs ~$3.81 including the brick, gauge and supports. Full prototype consumed estimate **$5.01**, initial checkout plus that filament allocation **$8.39**. A new complete build consumes about $5.01 if adhesive remains usable. An additional airborne fork alone consumes about $0.78 including fasteners, CA and plate 1. Excludes electricity, tools, test structures, taxes, freight and purge losses. See [material accounting](print/slice-summary.json).
