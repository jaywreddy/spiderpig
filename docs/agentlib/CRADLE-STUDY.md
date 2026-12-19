# Cradle B supplier and joint study, 13 December 2026

The [acrylic follow-up](CRADLE-ACRYLIC.md) checks thicker stock, paired
skins, cross-bracing, pivot bores and the load path through the gearbox mount.

Keep the aluminum links and crank drive for the 6 L machine. **A longer lead time
can cut the cost of the current design.** With the same edge finishing, OSH Cut
Standby leaves $75.76 for extra freight on one set. For five, SendCutSend
costs $32.25 less per machine. The updated post calculation rules out the
previous 16 mm sleeve in 18 mm Baltic birch. Test the joint in a measured
21 mm coupon before considering four large plates.

This follows [the four design reviews](DECANTER.md#simplification-round-4-2026-12-13-a-study-nothing-drawn-changes).
The construction, order, pack and operating limits have not changed. **A front saddle
obstruction still overloads every drive studied.** Guard the sweep and verify the
obstruction cases on a fixture before loaded use. A regular jam rating alone cannot
clear this machine.

## One set is four stand plates and eleven links

All eight original millimeter DXFs were priced as a guest. The two frame files and
b2 through b6 each need two pieces, b1 needs one. Five machines need ten of each pair
and five b1s. The order uses 5052-H32 at 0.187 in, except 0.250 in 5052 for b1 and
0.187 in 6061-T6 for b3. OSH Cut lists 3/16 in as 0.188. Verify actual stock, hole
quality, thickness and the assembled spacing before switching shops. No order, RFQ
or account was created.

| Aluminum supplier and service | One set | Per set at five | Finish and timing at quote |
|---|---:|---:|---|
| [OSH Cut](https://app.oshcut.com/cart) Standby | $394.31 | $371.28 | Deburred except b1, b3, b5. Ships by Dec 30 for one, Dec 31 for five |
| [SendCutSend](https://app.sendcutsend.com/customer#/quote) | $473.01 | $341.77 | Current order finish, b1 and b3 as cut |
| [Fabworks](https://www.fabworks.com/quotes/new) | $526.14 | — | All deburred. Economy including delivery to example ZIP 94103 was $537.35 |
| OSH Cut Standard | $571.02 | $471.67 | Same finish as Standby. Three business days to ship one set |

Prices in USD exclude freight and tax. These are dated instant prices. SendCutSend
uses the displayed quantity tiers on each drawing, with the material price on b1 and
b3 and default services on the other six files. The prices in the first two columns
are parts only. OSH Cut prices the entire cart. Its Standby totals were $394.31 and
$1,856.40. Removing parts can change the rest of that quote. Shipping required sign-in.

* The initial OSH Cut $375.03 included deburring on b3 alone. The all-as-cut recheck
  was $371.15. Deburring the two plates and b2, b4 and b6 raised it to $394.31.
  The b5 finish control was disabled. With b5 as cut at SendCutSend too, the
  comparable totals are $470.07 and $339.03 per set. That gives OSH Cut a **$75.76**
  advantage on one or SendCutSend a **$32.25** advantage at five, before freight.
* The existing $950.75 BOM estimated $465.77 for these files. Holding the other
  $484.98 fixed gives **$879.29 with OSH Cut Standby** or **$957.99 with SendCutSend**
  for one machine. These are partial repricings. The base, crank laminations,
  hardware and other purchases still use estimates. No guard, labor, tax, delivery,
  consumables or redesign allowance is included.
* The [quote data](../../spiderpig/data/cradle_quotes.csv) preserves USD per part
  at each quantity, with a separate b5 as-cut unit price for SendCutSend and
  OSH Cut's whole-order Standby amount separate. OSH Cut's line
  prices are Standard. Fabworks rotated two parts in its preview. Verify orientation
  before purchase. The [Pololu](https://www.pololu.com/product/749) service was
  closed to new work and [Xometry](https://www.xometry.com/capabilities/sheet-cutting/)
  required an account. No prices from either enter the comparison.

## The low prices have two traps

**Sheet size.** [Ponoko](https://www.ponoko.com/) displayed prices for oversized
parts. The nominal 516 × 464 mm outer plate has a minimum width of 445.2 mm over all
rotations, measured against each convex hull edge after flattening arcs to 0.002 mm.
Ponoko's listed wood and plastic stocks were 795 × 395 mm. Even rotating cannot
fit that width. The apparent $249.86 for 3 mm acrylic and $583.34 for 9 mm acrylic
are unusable totals. The 9 mm links alone were $278.98. The 3.2 mm aluminum stock
fits, while 0.188 in 5052 required sales contact.

[FSH Labs](https://www.fshlabs.com/laser-cutting/online-quote) accepts 35.6 × 17.6 in.
Rotating the outer profile 27.736° modulo 180° gave 603.6 × 445.2 mm. FSH read the
same 3,443.9 mm of cut and 16 pierces. The bed has about 1.9 mm total width to spare.
The other seven files needed no rotation. Its $25 minimum matters for separate small
orders. None of these prices transfers to a widened member or a new hole pattern.

**Strength.** The screen holds the 6 L machine's geometry, spans, metal masses, pins
and drive loads fixed. It checks a sustained safety factor of at least 1, a regular
jam factor of at least 1.30, and at most 5 mm sway under 20 N. The regular jam holds
the mechanism by a couple and omits the original ±30° toggle windows. The obstruction
checks below apply a force at a point. Trial stock uses the project's material values
without extra bosses for fabrication rules. The original catalog acrylic can therefore
give slightly different factors. A side past buckling has no credible linear stress
margin. The table reports the limiting check instead.

| Same profiles throughout | Frame | Links | Set | Why the swap fails |
|---|---:|---:|---:|---|
| FSH 3.2 mm birch | $173.28 | $100.79 | $274.07 | 69.3 mm modeled sway |
| FSH 3 mm clear acrylic | $184.50 | $109.45 | $293.95 | Over 100 mm modeled sway |
| SendCutSend 3.175 mm 5052 | $158.32 | $146.05 | $304.37 | 6.72 mm sway, side buckling factor 0.62, rod jam 0.25 |
| FSH 6.3 mm birch | $246.84 | $153.39 | $400.23 | 11.64 mm sway |
| Ponoko 3.2 mm 5052 | $207.18 | $277.59 | $484.77 | 6.62 mm sway and rod jam 0.25. $262.59 per set at five |
| Ponoko 3.4 mm A1008 | $265.20 | $310.69 | $575.89 | Link jam 0.89 |
| Ponoko 3.2 mm 6061 | $318.10 | $334.74 | $652.84 | Same sway and rod buckling as 5052 |
| FSH 9.5 mm clear acrylic | $473.24 | $290.69 | $763.93 | 5.93 mm sway, link jam 0.30 |
| FSH 12.7 mm clear acrylic | $585.42 | $360.79 | $946.21 | 4.05 mm sway, frame 0.66 sustained and 0.88 jam, link jam 0.40 |

SendCutSend's thin set includes default services throughout. On its thin 5052 frame
alone, retaining metal links at current gauges, doubling every member width gets
4.70 mm sway but only 1.20 against buckling. At 2.25 times width those become 4.48 mm
and 1.34. O1–D1 already runs up to tie Tf2. Both cases need a different outline,
clearance study and quote. Higher yield at the same aluminum thickness hardly moves
elastic buckling. The Fabworks steel mix at $410.76 uses 1008 and an A36 rod. It falls
outside the project's material choice and would require new mass and drive calculations.
MDF, bamboo and Delrin have no sustained ratings in this study.

## Where a metal insert helps

The two parallel sheets on each side have a 71.45 mm face gap on five posts. Their
spacing helps only if the joints transmit the reactions. A 4 N·m M6 screw can put
112.8 MPa under the bare head against a sustained face allowance of 5 MPa. A washer
under the post still sees 27.9 MPa. As the sheet creeps the joint loses preload.

**Put metal at the stationary post ends first.** A fitted shoulder or sleeve through
the wood would let the screw clamp metal to metal while the wood reacts shear and
moment over the depth of the bore. A plain off-the-shelf spacer between the sheets
still loads their faces. The existing four pivot posts also need a wear surface.

![Section of the proposed sleeve and screw through a birch coupon](cradle-post.svg)

For a first coupon, use a 16 mm bearing diameter through measured 21 mm Baltic birch.
Keep the current metal links, member widths and crank. Make the compression stop
to measured thickness and control axial play. For shear V in N, moment M in N·mm,
diameter d and thickness t in mm, projected pressure is V/(dt) + 6M/(dt²).
The [acrylic joint review](CRADLE-ACRYLIC.md#why-fixing-only-the-screws-is-insufficient)
found that M must include the distance from the post face to the center of
the bore. The revised envelope uses peak face moment plus Vt/2 at each end.
It solves for d at 20 MPa sustained or
40 MPa short-term with the corresponding safety factors. The structural model
uses 6.8 GPa across the grain and includes the 16 mm holes in the plate section checks.

| Actual birch thickness | Member width | Frame SF sustained / jam | Sway | Diameter required by bearing, sustained / jam |
|---|---:|---:|---:|---:|
| 12 mm | 1.5× | 2.67 / 1.60 | 3.54 mm | 13.89 / **35.70 mm** |
| 15 mm | 1× | 2.25 / **1.14** | 3.34 mm | 9.49 / **24.15 mm** |
| 17.4 mm | 1× | 2.94 / 1.31 | 3.10 mm | 7.45 / **18.96 mm** |
| 18 mm | 1× | 3.04 / 1.35 | 3.06 mm | 7.06 / **17.95 mm** |
| 21 mm | 1× | 3.56 / 1.58 | 2.91 mm | 5.60 / 14.23 mm |

Both the 12.7 and 16 mm shoulders fall short at 18 mm thickness. A separate
20 mm bore run on 18 mm stock gives 2.68 / 1.35 in the frame model, but leaves
only 2 mm per side on an isolated 24 mm strip. In the 12 mm wide-member case
even an ideal 1 kN rod limit needs 21.79 mm in the jam. For 12.7 mm acrylic
with 1.5× members, the bearing screen alone needs 29.80 / 30.78 mm.
At 10% under nominal thickness the jam figure becomes 39.80 mm.
These diameters indicate the scale of load spreading needed. A larger hole requires
a fresh section check.

**What could invalidate the 18 mm result.** The jam margin above 1.30 is only 4%.
The model retains the original spans and post restraint. It does not resolve
localized contact, movement in clearance, edge splitting, withdrawal, humidity or
creep. The separate screwed-end results still describe the original joint. A pair of
18 mm plates adds 26.5 mm to each side assembly if the gap stays fixed. Check the
gearbox mount, tie lengths, knobs, feet, full swing and packed thickness in section
before redrawing the machine. With a front obstruction the 18 mm frame's inner plate
still rates 0.29 and b4 rates 0.25. A rear obstruction also fails at 1.09.

**Test before scaling up.** Compare a through sleeve with a shoulder machined on
the post. Test both ends of a post in representative material and edge distances.
Record thickness and fit, preload, indentation, slip and rotation at assembly,
24 hours and seven days under sustained moment and shear. Repeat after wet/dry
exposure and removal cycles. Reject any growing play, split veneers or loss of
preload. Check short-term loads on a shielded fixture. Rerun with measured joint
stiffness, material, masses, clearances and tipping before considering the design.

## A torque hub and the source of peak force

* **Enlarging the eyes works locally.** On 12.7 mm acrylic the original 24 mm eyes
  around 13 mm holes leave too little net section. Widening the eye to 35 mm raises
  the sustained factors on b1 and b2 from 0.68 and 0.64 to 1.36 and 1.28. The b1
  jam factor is still 0.74, b3 is 0.40 and the box link is 0.68. Metal cheeks at
  every eye add an estimated 14–18 pieces and $15–25 per eye. Keep those links metal.
* **A single hub can spread torque at the driven pivot O2.** It would require moving
  the drive. As a hand check for that option, take six 8 mm shoulders on a 30 mm
  radius in 12.7 mm acrylic. Adding the peak 340 N radial force to the 51.8 N·m
  torque divided by radius gives 2,067 N. If one, three or six shoulders share
  equally, projected pressures are 20.3, 6.78 or 3.39 MPa. The sustained bore
  allowance is 7.41 MPa. Laser-cut clearance holes do not establish equal sharing.
  Fitted or bedded shoulders, a metal clamp path, a slip test, an arm section check
  and room for the flange are essential. The drive must also transmit a 92.2 N·m
  jam. The present 85 N·m gearbox misses the required 115.3 N·m rating, and the grip
  rises to 31.4 N against 22 N. This design cuts turns from 14.6 to 6.7 per pour.
* **On the existing crank the largest pin force comes from a shrinking lever arm.**
  The rod carries 409 N in operation. At a jam, 63.7 N·m divided by the crank's
  perpendicular arm on the rod reaches 1,875 N at the edge of the rated range.
  It can rise further near alignment. A hub cannot remove this amplification.
  An ideal two-way 1,000 N limit at the rod's far pin improves the regular minimum
  factor from 1.33 to 1.59. About 34.3 mm of geometric travel is needed, rising to
  43.8 mm at 900 N. This calculation samples 360 starting poses including the
  toggles. It does not simulate the moving cartridge or rebound. Spring preload
  alone cannot set an upper force bound throughout a stroke.
* **A blockage at the front saddle still governs.** The current crank reaches
  3,527 N there and a minimum factor of 0.20. The ideal rod limit reduces it to
  2,518 N and 0.36. The pivot drive gives 1,973 N and 0.50. All miss 1.30. The
  limiter helps the rear and base cases on aluminum. It cannot replace a guard.
* **A spring-balanced hand lever is more plausible for a smaller product.** Compare
  full and empty glass at the same tilt and center of mass. Half the largest torque
  gap is the smallest worst residual for one setting per bottle, even with an ideal
  torque curve. At a 200 mm lever, the resulting grip forces are 3.5 N for standard,
  8.5 N for magnum, 23.9 N for 3 L, 46.9 N for impériale and 57.4 N for methuselah.
  The last case changes from 51.8 to 28.88 N·m over the pour. A full-load setting
  with the bottle removed can leave 42.47 N·m unopposed. A holding brake, setting
  interlock and unloading procedure are unresolved. Slosh and friction are excluded.

## Cost, assembly and flat packing

The following local routing examples combine [Indianapolis sheet prices](https://www.northwestlumberco.com/plywood)
with [Ann Arbor shop access](https://www.maker-works.com/membership). They show break-even
budgets. Neither is a local delivered quote. Confirm grade, actual thickness, work area,
tooling and whether the job fits one booking. A [first class](https://www.maker-works.com/wood-classes)
at $99 alone can erase a single build's savings.

1. **Try the existing 9 mm wood kit first.** A nominal 3/8 in 5 × 5 ft sheet at $39
   plus $50 of certified router access costs $89 against the estimated $134.90 board
   and $11.91 of panels. That leaves $57.81 before travel, tooling and labor. Check
   fit at the actual thickness. Together with the $394.31 Standby quote this would
   model **$821.48** for the machine, subject to both sets of exclusions.
2. **Set a stop price on the birch experiment.** Four current frame blanks fit a
   5 × 5 ft sheet. The old 3/4 in price is only a comparison. Measured 21 mm
   stock needs its own price. A nominal 3/4 in sheet at $65 plus $50 access leaves $137.86
   against the old $252.86 frame estimate. The better comparison now is $115 plus
   $216.17 for the SendCutSend links against $394.31 for the whole aluminum Standby
   set. Only **$63.14** remains for all 20 post ends, setup and redesign before
   freight differences. That is about $3.16 per end if nothing else costs extra.
3. **Preserve the two side assemblies for travel.** The rail-and-node alternative
   estimates $252–326 in plates before rail or fasteners, adds 128 holes and keeps
   the same footprint. Bought steel spacers would add about $43 under the earlier
   estimate and violate the material choice. Try guides for batching the posts,
   pins and brace instead. The earlier reviews target 70–105 minutes saved on
   repeat builds. Three indexed trays could replace 15 spacer placements. These
   are untimed proposals. Today's hand split uses a thumb screw, four captive knobs,
   four clips and a supported lift. No smaller pack than 734 × 591 × 356 mm inside
   has been demonstrated here.

## Reproduce the study

Run from the repository root. The commands use saved prices and the local model.
They do not contact vendors, change the build or generate production drawings.

```bash
mise run cradle-study
mise run cradle-study -- --kits 5
mise run cradle-study -- --rate --birch --balance
mise run cradle-study -- --rate --frame-width 2.25
mise run cradle-whatif -- --sheet acrylic_12p7mm --widen eyes=1.4583333333
mise run cradle-whatif -- --frame birch_12mm --widen frame=1.5 --post-bore 16
mise run cradle-whatif -- --rod-limit 1000 --blocks
mise run cradle-whatif -- --both --blocks
```

The width option changes only the strength model. The quote always belongs to the
original profiles. The script flags blocked sizes and identifies unrated materials.
See [the study](../../spiderpig/cradle_study.py) and
[the force and joint model](../../spiderpig/cradle_whatif.py).
