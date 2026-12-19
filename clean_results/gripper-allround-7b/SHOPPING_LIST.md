# One G7B gripper and one modified allround brick

The [toolpath audit](audit.json) uses Bambu PLA Basic. The [G4 supplier list](../gripper-allround-4/SHOPPING_LIST.md) is the source for the nylon hardware, glue and their mass allowances. Those listings were recorded earlier. Prices and availability were not checked here.

|Part|Quantity|Use|
|---|---:|---|
|PLA Basic, dry, 1.75 mm|28.79 g plus calibration and waste|Both plates, including support and brim|
|[Essentra 50M020040P008](https://www.digikey.com/en/products/detail/essentra-components/50M020040P008/11639927)|2|M2 × 0.4 nylon pan head, 8 mm|
|[Essentra 04M020040HN](https://www.digikey.com/en/products/detail/essentra-components/04M020040HN/9677098)|2|M2 nylon nut|
|[Loctite Gel Control 234790](https://www.homedepot.com/p/100371839) or compatible CA tested on scrap PLA|1 applicator|Bond the seven lap and shoulder joints|

Use the existing lower courses for a dry fit. To reproduce an all-G7B stack, print two more copies of plate 2. No base, pickup stand, actuator, springs, magnets, rods or wiring are needed for pickup.

## Carried mass estimate

|Component|Estimated grams|Basis|
|---|---:|---|
|Two forks|1.395|Labeled extrusion|
|Two long guides|0.559|Labeled extrusion|
|Two short heels|0.333|Labeled extrusion|
|Spine|1.448|Labeled extrusion|
|Mount|0.795|Labeled extrusion|
|Complete first plate|4.531|Slicer total, used for budget|
|Nylon pairs and cured glue|0.300|0.20 g and 0.10 g allowances|
|Assembled gripper|4.831|First plate plus allowances|
|Clean brick|23.406|Labeled extrusion without support and brim|
|Positioning deck|2.700|[Prior deck allowance](../gripper-allround-4/REPORT.md)|
|Total with deck|30.936|[Audit](audit.json)|

The plate times in the audit are estimates of about 23 minutes for the gripper and 143 minutes for one brick. No printer or scale measurements were made. The remaining gripper allowance is 0.169 g. Weigh any paint or markers too. Do not cover the optical sensors. The overhead and side cameras stay on the bench. Their mounts and a supported dummy carrier are test equipment.
