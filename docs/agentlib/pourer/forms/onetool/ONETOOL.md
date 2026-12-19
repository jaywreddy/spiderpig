# Fork · One tool

**Study only. Hold fabrication and use with glass.** Keep both sides assembled. The shop uses one adjustable wrench and the guard shoe as a counterhold. The user fits the five crosspieces by hand. The design eliminates ten SKUs and edge drilling, at the cost of four more glue-ups.

![Assembled machine at 16 degrees with the guard omitted](assembled.png)

| Measure | T12L | One tool |
|---|---:|---:|
| 12 mm wood pieces / profiles | 35 / 30 | 47 / 31 |
| Glue-ups | 12 | 16 |
| Bought SKUs / pieces used | 42 / ≈156 | 32 / 145 |
| Fastening tools, shop / user | 4+ / 1 | 1 plus shoe / 0 |
| Shop operations / user operations | 50 / 26 | 49 / 26 |
| Two-person setup, estimate | 6–9 min | 5–7 min |
| Least calculated jam SF, 2 kN | 1.46¹ | 1.45 |
| Two locally routed panels, pickup | $100–145 | $100–145 |
| Upstate per-piece law, before freight | $187.33 | $237.60 |
| Hardware and consumables | $122.81 | $97.21 |
| Extra guard blank / shipping reserve | $18.98 / $0 | $0 / $25 |
| **Local total with 7% tax** | **$258.72–306.87** | **$237.76–285.91** |

¹ T12L’s published screen omits the couples at the offset pivots. The new screen includes them. Neither number qualifies a prototype.

The [baseline tally](baseline.csv) uses the [original basket](../fork-basket.csv), T12L’s $7.32 net changes and the separate guard blank. The earlier $252–297 range omitted most of that increment. Both tallies count a distinct purchasable product once, individual parts used from packs, supplies by container and individual sanding sheets. The $3 extra washer allowance represents nine pieces. The [new basket](hardware.csv) includes source links, purchase quantities and an unquoted allowance for three shipments. The guard now comes from the panels. At those prices **$158.16 before tax caps the local wood job**, including pockets. Verify pickup, freight and small-part workholding. The per-piece law excludes pocket fees and several parts are below the shop minimum. Labor, tools, case and physical qualification are excluded.

## Shop changes

- Keep the [five settings](../fork-settings.csv), T12L’s tenon locations and the 1/2-13 screw. Use the full 24 in rod, from −410 to +199.6 mm relative to A. The far stop pair leaves 6.0 mm to the end of the rod, the near pair clears the thrust collar by 28.7 mm and the free rod stays 43.4 mm above the table. Check hand access past its protruding end. Use 1/4-20 for all small fasteners. The 1/2 in pivots carry the bending load and would leave too little wood in the seat slots.
- Turn each drive block so its two identical plates meet in the plane of the screw and trunnion. Route 7 mm deep from one face. Bolt each pair through diagonally opposite holes. The screw load now bears on plywood edges. Drop two [1 in pins](https://www.wdscomponents.com/en-us/1-2-inch-x-1-inch-steel-precision-dowel-pin) into the swivel, 2½ in and 1¼ in pins into the thrust case. Solid backers and one blind pocket capture them. Use one mount pattern for all four layers and the cap. Check 0.45–1.08 mm nominal end play against the actual sheet and pin ends.
- Glue six identical 64 × 72 mm plates side by side across the fork gap in one fixture. Centre the 72 mm square end at (9.5, −60.5) mm in the bell frame, turned 8.94°. The old tie has just 4 mm for each end fitting. Use pivot bolts as alignment mandrels and keep glue out of the bores.
- Glue three identical link plates. Add two continuous stiffeners from the lip to X and another two from O2 to K. Glue one bearing ring to the inboard face of the drive post. Align the park holes. The 36 mm members occupy z 131–167, 171.2–207.2 and 210–246 mm. The drive frame moves inward 12 mm, with its doubler on the inside. Both lips, X and K now use one bolt length.
- Slide the six [square nuts](https://boltdepot.com/Product-Details?product=7310) into face-cut slots. Check their retention before fitting [thumb screws](https://boltdepot.com/Product-Details?product=23996). The plain tower moves out 22 mm. Its 27 mm window passes the neck screw and washer at level.
- An ordinary hex bolt head would crush the runner at 400 N. Four [elevator bolts](https://boltdepot.com/Product-Details?product=14848) cost $0.60 more. Each broad head fits a 26.2 mm recess. A 7.5 mm slot traps the [square neck](https://www.asmc.net/product_images/ASMC_reference_full/capscrewelevblt.pdf). At 400 N per wing nut or seat screw the outer thrust dowel bearing governs. Tighten by hand only. Confirm the shallow head cone bears across at least half the available footprint.

| Pivot | Bolt | Wood-to-wood span | Spacers and washers inside the gap |
|---|---:|---:|---|
| Plain lip | 4½ in | 55 mm | 15/16 in + 3 washers, another 15/16 in outside under lock |
| X | 4½ in | 76.2 mm | 2 thin washers |
| K | 4½ in | 74.8 mm | 1 washer |
| Driven lip | 4½ in | 75 mm | 1 washer |
| O2 | 8 in | 156 mm | 2 washers, then 2 + 15/16 in, then 2 thin washers |

Start with one washer at each head and three at each lock. Eleven inside the gaps and three for the drive give 34 [SAE washers](https://boltdepot.com/Product-Details?product=2980). Select thickness for thread take-up and running play. Put heads toward the tray on the lips and X, toward the bell on K and toward the shield on O2. Gauge stock [Grade 8](https://boltdepot.com/Fastener-Information/Materials-and-Grades/Bolt-Grade-Chart) bodies at 12.3–12.7 mm in final 13 mm bores. Reject threads in bearings or stock that binds. No drilling. Check the shoe jaws against locknut torque before bonding the shoe to the stationary plate at (140, 171) mm, long axis along O2–A. A failed counterhold or later service may require a second wrench.

## Why the plates grew

The first revision put rings on 12 mm arms. That supported the pins but left the single link carrying 61 N·m at K, roughly 53 MPa against a 30 MPa rating. The revised calculation assumes equal rotational restraint. Each pair of bearings takes its load halfway between centres. The link transfers 1,957 N across 39.5 mm of offset in 307 mm of length. This adds 252 N of axial thrust at the washers. Resolve both O2 reactions from that load and the screw. With the arms reinforced, the nominal jam factors are 5.89 for link compression and bending, 1.91 for twist and shear on the rib arm, 1.98 on the bell arm, and 2.50 on the O2 axle. The O2–K and lip–X arms are parallel and equal throughout the stroke. Adding the peak in-plane stress to the peak weak-axis stress gives 1.72 for the rib and 2.11 for the bell.

The original two-plate bridge missed 166 N·m of torsion. Balancing the outer plate against the same O2 reaction used for the axle puts 170 N·m on the relocated six-plate bridge. Its end bonds screen at 1.88 for bending plus direct and torsional shear. The swivel clears it by 19.2 mm and the screw with stop nuts by 13.0 mm.

Equal restraint is an assumption. If the link took all of both end couples, thrust would double and the drive post’s nominal 2.33 would fall to 1.17. Verify how the fork, washer stack, O2 bolt and drive plate return thrust in both directions. The strip calculations do not resolve local stresses or flexible joint contact.

The smaller partial guard, Ø156 mm receiver pad and 664 mm runners fit the two-panel order. Check stability, receiver support, guard coverage and hand access on a mock-up. The $25 shipping allowance and the local panel estimate require quotes.

## Pack and setup

![Two nested panels and the proposed bundle](flat-pack.png)

The 669 × 810 × 272 mm bundle uses the original two-half arrangement. Check actual stack clearance, packing restraints and hardware projections. The illustration simplifies hardware and omits loose items.

Keep the bridge bolts with the runners. Fit both bridges loosely. Pin the empty ribs level. The wing nuts on the long park pins act only as keepers and can stand off the posts. Sling the three seats, bring the sides together and tighten four wing nuts and six thumb screws by hand. Match the two neck marks. Remove pins before movement. Check each size empty.

A shop operation sets one joint or subassembly. T12L has two doublers, two runner joints, receiver pad, rear saddle, cheek, swivel, case, mount, cap and bridge glue-ups. Drop the swivel and case, add the link, two arm reinforcements, one lip ring, fork bridge and guard. The other operations count ten pins or pivots, one rod, one traveller, four stop or thrust pairs, two hub faces, spinner, pawl, four shield screws, four eyes, four tee nuts and six seat fittings. This arm drops one pin, shield screws, eyes and tee nuts, adds four clamp bolts and four recessed base bolts. Setup counts two lifts, unwrap, two bridges, six pin moves, one crank adjustment, three seats, one slide, four wing locks and six seat screws. Estimates exclude bottle fitting and need timing trials.

## Verification and limits

Run `mise run fork-onetool` for the DXFs, checks and [parts list](parts.csv). The [first](panel_24x48_1.svg) and [second](panel_24x48_2.svg) panels show through cuts. Use the individual DXFs for pocket depths. Specify 12 mm finished stock and a quarter-inch cutter. The two layouts leave 13.34 and 13.57 mm edge trim, with 8.34 and 8.61 mm minimum gaps. These are tighter than the initial 15 and 10 mm targets. Confirm tabs or vacuum hold-down with the shop before ordering.

The 496 N screen covers the 415 N working load. The fork and thrust bridge end bonds are unbacked. The model uses 5 MPa as a screening limit, which needs a flatwise pull test on the actual joint. The jam model assumes intact bonds, equal restraint at paired journals and trunnion end moments shared to equal peak bearing stress. Bench-test those assumptions, fit, cyclic wear and moisture sensitivity. The side shield gives partial coverage. The positive hold, clutch ceiling below 2 kN, shoulder restraint, wet strap grip, indexing and all five bottle fits still need physical proof. Spring and pawl allowances in the basket do not complete those designs.
