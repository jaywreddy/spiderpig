# Fork • merged design review

**HOLD for fabrication and use with glass.** This is a dimensional and mechanical study. The renderings show the proposed machine. No physical prototype, proof test, confirmed CNC quote or purchase is implied.

[Explore all 17 views in the offline 3D viewer](assembly.html) · [Review the checks](checks.csv) · [Inspect the hardware](hardware.csv)

![The assembled Fork, six-litre bottle at 16 degrees](hero.webp)

## How the design fits together

The two sides stay assembled between trips. At LEVEL the screw holds the drive rib, a spring plunger engages the handwheel and a temporary strap restrains the other rib. There are no rigid transit pins to crank against. The two side-entry bridges slide under captive wing nuts. Three dark crosspieces set the seat positions. The shoulder ring passes over the mouth before the shoulder legs are tensioned. The pitch, body diameter and shoulder profile still need checking on each physical bottle.

The one-wrench arm supplied the split blocks, routed channels, common pivot sizes, square nuts and laminated moving fork. The cassette supplied the concept of a spring-indexed disc independent of thread friction, the numbered cutting key and witness marks on a shop-set drive. The disc is integral to the wheel. The knockdown arm supplied the LEVEL packing sequence. The frame retains its continuous posts and runner joints. There is no friction-clutch allowance in the strength calculation.

[Rest](rest.webp) · [Full pour](pour.webp) · [Drive detail](drive.webp) · [Kit inventory](kit.webp) · [Packed dimensions](packed.webp) · [Assembly sequence](setup.webp) · [Panel key](panels.webp)

Dark background — [Assembly](hero-dark.webp) · [Rest](rest-dark.webp) · [Full pour](pour-dark.webp) · [Swing](swing-dark.webp) · [Drive](drive-dark.webp) · [Kit](kit-dark.webp) · [Bundle](packed-dark.webp) · [Setup](setup-dark.webp) · [Panels](panels-dark.webp)

![Rest and full pour at the same scale](swing.webp)

## Comparison

Geometry **9d3714e13455**. The scene, hardware quantities, cutting key, pocket depths and illustrations share this identifier. The sizing calculation covers a **2.0 kN design jam, limiter unproven**.

| Measure | T12L | A · one tool | B · cassette | C · knockdown | Merged | Council / brief |
|---|---:|---:|---:|---:|---:|---:|
| Wood pieces / profiles | 35 / 30 | 47 / 31 | 38 / 32 | 45 / 30 | 57 / 37 | ≤49 pieces |
| Glue-ups, estimate | 12 | 16 | 13 | 8 | 17 | ≤16 |
| Through cut, m | 30.5 | 36.8 | 34.1 | 37.9 | 50.52 | ≤36 |
| Pocketed profiles | 0 | 5 | 0 | 2 | 9 | — |
| Installed SKUs / pieces | 37 / 148 | 27 / 137 | 36 / 133 | 33 / 116 | 28 / 138 | ≤23 / ≤140 |
| Thread systems | 4 | 2 | 3 | 4 | 2 | 2 |
| Paid shipments | 0 | 3 | 2 | 2 | 3 | ≤2 |
| Shop / user tools | 7 / 1 | 1–2 / 0 | 5 + rig / 0 | 3 / 0 | 1–2 / 0 | 1 / 0 |
| Shop / setup steps | 38 / 18 | 37 / 18 | 40 / 18 | 29 / 12 | 39 / 11 | ≤37 / ≤13 |
| Hand cutting or drilling | 7 | 0 | 1 | 1 | 0 | 0 |
| Bonded nuts | 2 | 0 | 2 | 2 | 0 | 0 |
| Fasteners turned at setup | 10 | 10 | 10 | 4 wedges | 10 | by hand |
| Two people, minutes | 10–18 | 7–15 | 7–15 | 4–9 | 3.7–8.3 | 4–8 |
| Packed, L | 139.6 | 147.4 | 155.4 | 148.7 | 148.1 | ≤150 |
| Minimum jam SF | 1.456 | 1.450 | 1.429 | 0.062 | 1.410 | ≥1.4 |
| Basket, USD | 141.79 | 122.21 | 131.55 | 129.89 | 131.52 | ≤125 |
| Taxed total at $145 wood | 306.87 | 285.91 | 295.91 | 294.13 | 295.88 | ≤300 |
| Wood ceiling for $300 | 138.58 | 158.16 | 148.82 | 150.48 | 148.85 | firm quote |
| Upstate per-part model, wood | 187.33 | 237.60 | 238.05 | 279.09 | 311.30 | — |

The council counted installed sizes once and separated consumables. A glue-up is one clamped group. A shop operation is one glue-up, pivot or pin stack, subassembly, group of identical fittings or test. Tools exclude clamps, abrasives and the knife for soft goods. The earlier safety factors reproduce the arms' own screens. T12L omitted pin couples and the other arms used different support assumptions. The C volume includes wood only.

## Cost and stock

At a fixed $145 for all the cut wood the machine is **$295.88** with 7% tax. That price is hypothetical. The council model treats one third of the $100–145 baseline as fixed and scales the rest by 50.52/30.5. Wood becomes $143.75–208.44, so the machine costs **$294.54–363.75**, up to **$63.75 over**. Added stock and blind cuts may cost extra. The per-part model has 7 profiles below the service minimum and is only a comparison.

The basket misses by $6.52. The high estimate needs an all-in wood quote of $148.85 or less, or a cut path near 31.7 m at the same rates. The first trims to try are a smaller receiver pad, a shorter upper edge on the guard outside the full swing and less area below O2 on the third post ply. Check the contacts and stiffness again before counting any saving. The test trims fell well short of the area needed. The pin seats, tenons and outriggers set the safety margins. They stay in the estimate.

The [basket](hardware.csv) includes five supply lines and a $25 freight reserve for three paid orders. Verify local pickup, quantities, shipping, steel grade, actual grip, spring availability and cutoff stock with suppliers. The spring assortment is a budget allowance. The working spring needs at least 13.2 mm inside diameter, a free length of 16–22 mm and a solid height no greater than 5 mm. The return force remains to be established. Labor, tools, case, shop trials and the receiving vessel are excluded.

![Numbered through cuts on the two requested blanks](panels.webp)

**The two-panel target is impossible for this cut list.** The numbered drawings place 42 pieces, 21 on the first panel and 21 on the second. The other 15 fit on 859 × 609.6 mm of additional stock. That extra length is a feasible layout, with no claim of optimality.

With 12.7 mm trim and 8 mm gap, enlarge each actual outline by 4 mm. Those areas must be disjoint and fit within two blanks with 8.7 mm trim. Even allowing parts inside holes, the pieces require 1,447,408 mm² against 1,423,412 mm² available, a deficit of at least 23,996 mm². Reordering the same outlines cannot make up the difference.

The [panel 1](panel_24x48_1.svg) and [panel 2](panel_24x48_2.svg) outlines use the [per-copy coordinates](nest.csv). The separate [extra-stock layout](overflow.svg) and [its coordinates](overflow.csv) keep the same numbers. Use [the part list](parts.csv) for quantities, through lengths and pockets. The layout is a quote drawing. Shop tabs, vacuum hold-down, the order of nested cuts and a trial on measured sheet still need agreement. The router screen uses a 6.35 mm cutter, 6.5 mm minimum holes and slots, 5 mm minimum webs and r3.2 mm inside corners. The block channels come from the mating faces. No wood edge needs a drilled hole.

## Load path

The lower bell drives the link at K, the link loads the rib at X, and the rib swings about the lip. Each pin has an offset between its two journals. For reaction F, bearing length b, diameter d and applied couple M, one-dimensional elastic edge pressure reaches F/(db) + 6M/(db²). The model combines vectors at the two edges and checks a plastic pressure distribution separately when a single journal takes the couple. It carries the lateral component through the X and K washers to the drive post. Gauge the lip stack below 0.5 mm axial play. A loose stack transfers thrust into the other side of the tray.

Two stationary ties connect the outer drive plane to 60 mm sockets through the frame and mount column. The outer plate, cap and shoe form the other sockets. The two column bolts and the O2 axle clamp the stack. At O2 the axial reaction depends on a full washer bearing directly against the inner post. From the post outward the order is SAE washer, 15/16 in spacer and nylon lock nut. Reversing the washer and spacer reduces the supported area from 363 mm² to about 80 mm² and fails the column check. Inspect thread engagement through the insert and gauge the 185.6 mm minimum smooth shank. The moving fork uses six face-bonded plies with one triple tenon and one double tenon. Tongues and bearing faces must take the moments. An exposed ply edge has no adhesive pull rating. A zero factor in the ledger denotes an unqualified tension path.

The continuous three-layer bands run through the 36 mm journals. Both rib bands measure 63.6 mm across the neck, above the 60 mm requirement. The part label rounds this to 64 mm. The bell arm is 68 mm wide. The arm calculation resolves each pin couple into bending and torsion at successive sections. The 2 kN calculation uses 30 MPa bending, 40 MPa bore bearing, 7 MPa panel shear and 5 MPa compression under a permanent clamp. No original rating was increased. [Koskisen's plywood handbook, table 3-5](https://koskisen.fi/wp-content/uploads/materials/HandBook-of-Koskisen-Plywood-2.pdf#page=8) lists planar shear of 2.78 and 2.22 MPa at 12 mm. The lower characteristic value is a provisional rolling-shear ceiling. Applying the panel-shear reduction 7/9.5 as well gives 1.64 MPa and would reduce those margins by about 26%. Verify veneer orientation, grade, wet condition and coupons. No adhesive or plywood face-tension strength is assumed.

The [Grade 8 proof stress](https://www.portlandbolt.com/technical/specifications/sae-j429/) of 120 ksi gives a 546 MPa screen at 0.66 of proof. Check that plain shanks extend across every bearing. The [9 inch O2 bolt](https://boltdepot.com/Product-Details?product=28658) must measure at least 12.50 mm across the body. A 16 mm relief in the inner post ply keeps the reaction on the 24 mm journal in the frame and doubler. The [stock trunnions](https://www.wdscomponents.com/en-us/dowel-pin-inch) seat in one 6.35 mm frame pocket and two 7 mm bell pockets. At outer thrust the cap and plate provide 24 mm and the shoe retains the pin.

![Drive subassembly with the guard and frame omitted for inspection](drive.webp)

## Council requirements

The structural sweep covers 81 positions in each direction. The following decisions explain which parts carry load and which results still need physical evidence.

| No. | Requirement | Result or limit |
|---:|---|---|
| 1 | Outer drive plane | Two shouldered ties spaced 165 mm apart. The free body includes both the in-plane couple and normal reactions on the pads. |
| 2 | Moving fork | The keyed six-ply block carries the bell couple in its two sockets. Spacer sleeves have no tie credit. |
| 3 | Doubled journals | Three-ply X, K and driven lip journals have 39.6, 39.4 and 39.0 mm spans. Check elastic pressure at equal sharing and plastic capacity at both extreme shares. |
| 4 | Torsion | **Provisional.** Panel and rolling shear are separate checks. The weaker edge value needs testing on the stock. |
| 5 | Continuous arm bands | The full section runs through each eye including O2. |
| 6 | Side thrust | X and K thrust returns to the drive post. The assumed shim setting leaves 0.1 mm at the lip. Verify it on the entire assembly. |
| 7 | Alignment | The lip and X centres of pressure differ by 0.3 mm at equal sharing. |
| 8 | Axle bending | Grade 8 plain shanks at the lip, X, K and O2. Both bell reactions act on O2. Gauge the grip and nut ends. |
| 9 | Glue in shear | The column bolts, shoulders and mortises back the joints that could peel. No face-tension allowance. |
| 10 | Screw blocks | Routed split plates, captive pins and 24 mm outer thrust bearing. Check neck capture and clamp preload. |
| 11 | Jam and hold | **Open.** All modelled structural checks pass at 2 kN without clutch credit. The spring-indexed hold has an independent 8 N·m check. The overload release can re-engage. |
| 12 | Post | Two continuous plies run from foot to lip across O2. The third provides extra lateral stiffness. |
| 13 | Stability | Minimum sampled support-polygon factor 1.448 with the machine empty. A helper supports the loose halves. |
| 14 | Numerical gate | A missing load case or factor below 1.4 fails the export. The separate two-panel check still fails. |

## Inspection ledger

**The lowest calculated margin is 1.410 at the pawl support on the shield**, for 8 N·m against the engaged hold. The internal 2 kN path governs at the nut cheek, SF 1.439. No load is deducted for slipping or breaking a washer. There are 859 entries in the combined ledger and 322 jam entries. The static frame and moving fork are checked separately.

| Member or joint | Governing calculation | Case | SF |
|---|---|---|---:|
| Shield ear | pawl couple and 67 mm arm at the root | jam | 1.410 |
| Hold pawl | plain shank edge bearing in the 12 mm ear, with overhang | jam | 1.671 |
| Drive wheel | keyed nut on 3 flats, 3 mm strips, 4 mm arm | jam | 2.003 |
| Fuse washer | bridges at the 496 N screen, rolling shear | work | 1.418 |
| Block clamp | washer (14.3 mm) on the plate face at the declared 400 N preload (MPa) | work | 1.527 |
| Trunnion seats | swivel-out block seat 17.4 mm, elastic edge bearing, stiffness split @tol (MPa) | jam | 1.441 |
| Trunnion pins | thrust-in bending and shear, stiffness split (MPa) | jam | 2.925 |
| Driven lip sleeve | pin on sleeve ID, link takes all, lip drive 0.5 (MPa) | jam | 2.644 |
| Driven lip journal | post 34.8 mm, plastic bearing, link takes all, lip drive 0.5 (MPa) | jam | 1.623 |
| X journal | link 34.3 mm, elastic edge bearing, split 30/70 @tol (MPa) | jam | 1.476 |
| K journal | link 34.3 mm, elastic edge bearing, split 30/70 @tol (MPa) | jam | 1.482 |
| O2 pin | beam on frame and plate, both bell reactions, split link (MPa) | jam | 1.457 |
| X-K link | axial plus end couples, weak axis, Euler, split link (MPa) | jam | 3.368 |
| Rib arm | lip-X twist, rolling shear on the edges, plus side thrust, split eq @tol (MPa) | jam | 1.815 |
| Bell arm | O2-K twist, rolling shear on the edges, plus side thrust, split eq @tol (MPa) | jam | 1.698 |
| Column | out-of-plane balance of the outer stack and the mount stack on the tie shoulders, column bolts, O2 bolt (tension only) and frame-face patches: plastic lower bound @tol (MPa on the face rating) | jam | 1.484 |
| Column bolt 1 | head bearing on the shoe face, less the neck pocket (220 mm2) (MPa) | jam | 1.521 |
| O2 bolt | washer under the nut on the post's inner ply around its 16 mm clearance hole (363 mm2) at the column's governing state (MPa) | jam | 10.863 |
| Tie (lower) | shoulder pad -x (135 mm2) in compression at the governing state (MPa) | jam | 1.623 |
| Tie (upper) | shoulder pad -x (135 mm2) in compression at the governing state (MPa) | jam | 1.521 |
| Drive plate | O2 bore shear-out | jam | 2.630 |
| Fork block | outer tenons on the mortise end walls, sway shared equal @selected stock, elastic (MPa) | jam | 1.469 |
| Nut cheek | in-plane cut sweep, pin to tenons (MPa) | jam | 1.439 |
| Bond: Mount stack | face-bond shear with the ties' inner tenon shares and the thrust pin's torque (MPa) | jam | 12.581 |
| Bond: Nut cheek | face-bond shear on the veneer (MPa) | jam | 28.186 |
| Drive frame | net drive couple at the runner tabs: edge bearing and tab couple (MPa) | jam | 1.573 |
| Plain tower | tabs in the runner: sway moment as edge bearing | jam | 2.487 |
| Machine | tipping toward the drive side, empty, 50 N sideways at the lip (N mm) | jam | 1.644 |
| Base bridge | plain root bending beside open channel | work | 1.466 |
| Seat tenon | prong root shear beside the T-slot (9.75 mm) | jam | 1.922 |
| Shoulder ring | lug root bending, two rim ligaments | work | 4.262 |

The full [calculation ledger](checks.csv) gives each demand, allowable, factor and source. The working load is 415 N, the sustained envelope 496 N, and the internal jam 2,000 N. The travel sweep covers both directions. The original 496 N rows are marked as the screen in the structural ledger. Auxiliary drive and fixture checks using the inherited two-case convention label 496 N as work. The export rejects a missing load case, a nonfinite calculation or a factor below 1.4, using unrounded values.

**Pending coupon tests.** The rib arm, bell arm and fork block have rolling shear factors of 1.815, 1.698 and 1.544 at 2.22 MPa. At 1.64 MPa they fall to approximately 1.34, 1.25 and 1.14. All three would fail. The provisional column in the ledger flags 111 rows. These cover rolling shear, assumed clamp loads and material assumptions. The fuse band and seating preloads also need physical tests.

The column calculation balances the outer plates and the mount stack on four compression pads, two tension bolts, a tension-only O2 reaction and finite contact patches against the frame. The thin-sheet case scales contact area down to 11.44 mm. This is a plastic equilibrium bound. It assumes load redistribution without splitting. No tension is assigned to a glue line. The cheek pin pushes through the mortises into the bell. The outer swivel uses the [one-inch dowel](https://www.wdscomponents.com/en-us/1-2-inch-x-1-inch-steel-precision-dowel-pin) retained by the blind floor in the bell and the nut flat. It has 17.4 mm of block engagement.

## Drive, fit and remaining risks

The [partly threaded plunger](https://boltdepot.com/Product-Details?product=246) rides through the shield ear. Select three washers so the actual projection from the outer face is 44.45 mm, with the plain grip across the entire ear. At the 81 sampled angles the placed wheel has at least 0.87 mm of clearance to the flat pawl tip in the wheel plane. This assumes nominal dimensions and a fully indexed wheel. Verify free spring return, full seating at all ten indexes, wheel retention and wear. A full-thread substitute changes the contact area. A separate positive hold must catch even if the screw back-drives.

A jam can occur at an internal travel stop. Only about 2.07 N·m at the wheel can reach 2 kN at low friction. The notched wheel is **not a torque limit**. The two thrust washers have intentionally weak bridges. Their provisional break range depends on unverified rolling shear and must be tested in both directions on the actual stock. A broken washer provides only 3 mm of lost travel. Continued cranking can take up that clearance and restore full force. A trip calls for stopping and supporting the tray. A reliable disconnect and repeatable release remain open.

A swollen, doubled or glued fuse can carry more than intended. A weakened one can release too early. Test at least five samples of each orientation before rating the release. The lock nut at the rod end covers the thread tip. The exposed projection beyond the wheel nut is still 110 mm. The swept knob comes within 20.5 mm of the cap, less than the 25 mm finger-room goal. The pawl nut clears the cap by 4.05 mm. The moving drive clears nearby fixed wood by at least 4.85 mm. Check finger access with a mock-up.

| Bottle | Neck lift, mm | Closest fit, mm | Mouth clearance, mm | Shoulder capture, mm |
|---|---:|---:|---:|---:|
| Standard | 9.95 | 0.32 | 11.78 | 5.10 |
| Magnum | 9.81 | 0.32 | 8.76 | 16.30 |
| Jeroboam | 5.77 | 0.32 | 7.45 | 37.30 |
| Imperial | 0.55 | 0.32 | 4.62 | 49.00 |
| Methuselah | 0.00 | 0.32 | 4.57 | 53.80 |

The five settings cover 0.75, 1.5 and 3 L and two 6 L shapes. The model checks tenon insertion, screw and washer access, webbing, collar and bottle envelopes. Actual fills, strap retention, wet slip and flow into the funnel remain untested.

![Every wood piece and installed hardware item](kit.webp)

## Shop and two-person setup

The estimate counts 17 clamped groups. These are the two posts, two post-to-runner joints, two ribs, link, bell with cheek, six-ply fork block, fork-to-bell assembly, thrust column, cap and plate, shield and shoe, two bridges with feet, rear saddle and the final tie assembly. The other 22 operations group nine pin and pivot stacks, two split cases, two collars, traveller, handwheel, plunger, stops, bridge fittings, seat fittings, liners, marking and proof. The setup uses six loose thumb screws with six washers. Counting each washer loose gives 12 loose fasteners. Keep them bagged in pairs and check the square nuts stay captive.

At O2 fit the **SAE washer directly on the inner post, then the 15/16 in spacer, then the nylon lock nut**. Verify the insert is fully engaged. Select the bell shims for free rotation with no perceptible lateral movement. Record the measured clearance at each face. Do not substitute the swivel pin’s axial travel for bell clearance.

Gauge the actual sheet before cutting. Use 12.00 mm stock at any 7 mm pocket to preserve a 5 mm floor. Reject sheets below 11.95 mm at the fork sockets. A full 11.44 mm ply is unsuitable for the equal-split fork model and the lip stack. Check every gap on the assembled stack. Use 2.5–2.9 mm of washer at the nominal 3 mm drive lip gap. The [6061 sleeve](https://www.aluminumspacers.com/as75-22-88) has nominal 19.05 mm OD and 12.93 mm ID in a 19.25 mm routed bore. Check the alloy, diameter, ovality and wear against the zinc shank. Oil the journal and reject rocking fits.

Both [7 in column bolts](https://boltdepot.com/Product-Details?product=2766) seat a [3/8 SAE washer](https://boltdepot.com/Product-Details?product=2978) in a 3 mm counterbore in the shoe. Route the square-neck pocket 6 mm deep from the same face. The selected 1.35 mm head washer, 1.25 mm fender, 7.8 mm lock nut and 165 mm grip leave 2.40 mm beyond the insert at nominal bolt length. At the selected minimum length of 176.8 mm, projection drops to 1.40 mm. Reject projections under one pitch (1.27 mm). Confirm neck capture and measure preload before relying on those columns. The assumed 400 N per bolt is a seating load. Excess torque can crush the face.

Before handoff the shop would fit the matched blocks, check counterhold torque using the shoe before bonding it, set both travel stops on a fixture, mark the rod and nuts across each joint and mark LEVEL at a verified index. Check running play through the full arc. A single adjustable wrench depends on the routed counterhold surviving locknut torque. A second wrench may be needed. Use dummy loads behind a barrier for qualification, including moisture, cycling, release, tip resistance, pinch access and accidental reversal. The exposed rod end and partial shield require a guarding review.

![Packed envelope at LEVEL](packed.webp)

![Eleven steps from the bundle to an empty motion test](setup.webp)

The unpadded bundle measures **833.0 × 640.0 × 277.8 mm**, 148.1 L. A case, foam and tolerance allowance can exceed the targets. Volume readback of every pocketed wood mesh against its DXF differed by at most 0.0301%. The scene sweep checks five swing poses, all eleven setup positions, the kit and the packed layout. Geometry IDs detect stale exports. The collision screen uses a 1 mm grid and a 0.25 mm allowance at each surface. It can miss thin overlaps. The glass, soft straps and carafe are outside this rigid-part test. Manual access needs separate verification.

A 39 mm extension of the front drive runner improves diagonal stability without spreading both packed halves. At 680 kg/m³ wood density the empty mesh estimate is 12.91 kg. Its centre of mass is 132 mm toward the drive at rest. Against 50 N at the lip, the nearest floor edge gives SF 1.448 at rest, 1.578 at LEVEL and 1.560 at full pour. Weigh the actual assembly and confirm the margins. The plain half alone tips under about 2.7 N. Keep a second person supporting the halves until secured.

1. Stand the drive half and keep it supported.
2. Unstrap the loose seats and bridges.
3. Start the landing bridge on the drive side.
4. Bring in the supported plain half and slip its front bolt into the bridge slot.
5. Engage the rear bridge with all four wing nuts loose.
6. Hang the three seats in the drive rib at the chosen marks.
7. Close the sides by 10 mm and inspect all six shoulders.
8. Hand-tighten the four base wings.
9. Fit and snug the six thumb screws in opposite pairs.
10. Support the tray, release the transport strap and remove the temporary slings.
11. Check the empty swing in both directions and verify the hold seats.

Loading, restraint checks and placing the receiver follow setup. At 20–45 seconds per operation the planning estimate is 3 min 40 s to 8 min 15 s with two people. It excludes unpacking a protective case and adjusting for a particular bottle.

## Reproduce

Run from the repository root. Generated DXFs and calculations live under build/fork/merged. The study export deliberately writes the drawings on HOLD and then returns a failing status. Run the other commands independently to inspect the failed design.

```sh
mise run fork-merged
mise run fork-data
mise run fork-merged-scene
mise run fork-page
mise run fork-plates -- --samples 64
out=docs/agentlib/pourer/forms/merged
cp build/fork/assembly.html "$out/"
cp build/fork/merged/{parts/parts.csv,checks.csv,nest.csv,overflow.csv,overflow.svg,panel_24x48_{1,2}.svg,panels*.webp} "$out/"
mise run fork-merged-audit -- --published
mise run test-fork-merged
mise run test-viewer
mise run lint
mise run doc-check -- --strict
```

The standalone page is build/fork/assembly.html. The published copy is [assembly.html](assembly.html). Open it offline and use the slider or the step list. The separate Travel reference remains available at fork.html?design=travel in the development viewer. The render task uses Playwright with networking disabled and produces both themes from the same meshes. The sweep and setup are position studies. Only the solved swing follows the linkage between key poses. A tween between assembly steps does not prove insertion clearance.

## Independent review and disposition

Fable reviewed the architecture, then the integrated load path, CNC geometry and both render themes. Its recheck found all five study conditions met on paper. It independently reproduced the column equilibrium, including the 1.484 thin-sheet case. It also found that reversing the washer and spacer would drop the nominal column factor from 1.521 to **1.0005**. Review of some image thumbnails preceded the final reshoot. Fable verified their updated geometry identifiers separately.

**Fabrication remains on hold.** Fable requested a passing Fork suite, explicit O2 order in the shop instructions and a final audit after the geometry freeze. The remote runner had excluded SVG inputs. The tests now exercise the three drawings when generated, and the published-file audit reads the actual drawings and all 18 images as well as the offline page and CSVs. The report retains the drive, geometry and qualification holds independently of panel count. The frame pocket layer now retains 6.35 mm precision. The drive detail shows the shoe beneath the two heads.

Before loading any bottle, resolve the stock and quote, demonstrate a release that cannot re-engage, verify the hold, qualify rolling shear and confirm all purchased dimensions. Check the column necks under locknut torque. The head washer leaves only about 2 mm of square-neck engagement. The column model checks equilibrium and contact pressures. A separate check of local frame bending between the O2 washer and the column contacts remains open. At the outer swivel, test the pin at the inward limit of its approximately 1 mm travel as well as seated against the blind floor. The design has one counterbore per column bolt on the shoe side. Adding a second counterbore would require a new pocket and bearing assessment.

Supplier costs are planning values. The independent reviewer encountered a 403 response from Bolt Depot and stopped there. Confirm current price, dimensional tolerances and the actual spring before treating the basket as orderable.

### Final verification after the recheck

At geometry **9d3714e13455** the 160 Fork tests passed on the offload runner. A subsequent regression test of the indexed wheel and pawl also passed there. All 159 viewer tests passed. Lint, the import layers and the strict documentation check passed. The final publication audit returned zero mismatches across the scene, DXF readback, parts and hardware counts, pack dimensions, ledger and both sets of illustrations. Playwright opened all 17 views offline without a page error. The 11 setup snapshots, five swing poses, packed bundle and kit passed the sampled interference checks. The export deliberately exits with HOLD for 15 unplaced pieces and 10 unresolved qualification items. These last changes and the final reshoot were verified by the integration lead after Fable's recheck.
