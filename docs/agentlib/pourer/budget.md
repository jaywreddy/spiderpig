# A hand-cranked 6 L pourer on one sheet of birch

**Prototype study · $284.13 estimated against a $300 cash limit.** The
[interactive drawing](panel.html) shows the new mechanism and stock layout.
The [worksheet](target.csv) includes planned purchases, freight, a
local pickup trip and tax. A complete delivered price and a loaded test
are still outstanding. No production drawing or order has changed. The
renders show a representative pouring pose. They simplify the mounts and
omit the latch details and the positive shoulder stop.

Two short pins in the plywood sides share an axis through the bottle mouth.
There is no shaft across the neck. The handwheel turns a stock ½-10 single-start
Acme screw beside the bottle. The traveling nut pulls on a deep extension of
the tray itself. There are **no moving metal links, gearbox or machined pivots**.
The steel screw, nuts, bearings and fasteners use the agreed hardware exception.
The real pivot replaces the virtual hinge. Returning to rest takes another
81 turns. Removing the two towers takes tools, and the assembled tray remains
a box.

## What fits the cap

| Complete DIY estimate | USD |
|---|---:|
| One 5 × 5 ft sheet of B/BB Baltic birch, nominal ¾ inch | 95.00 |
| Screw, ten nuts, radial guides and two thrust bearings | 34.70 |
| Overload release and spring pawl hardware | 16.00 |
| Pivots, bolts, nuts, clips, washers and handle fittings | 44.40 |
| Straps, lining and positive stops | 15.98 |
| LED | 1.99 |
| Food-safe funnel | 6.00 |
| Wood screws, glue and grease | 24.13 |
| Goods | **238.20** |
| Freight allowance and pickup trip | 28.00 |
| 7% Indiana example tax on goods and freight | 17.93 |
| **Total** | **284.13** |
| **Available for changes, tests or rework** | **15.87** |

[Northwest Lumber](https://www.northwestlumberco.com/plywood) lists the birch
at $95 in its B/BB table. The $65 amount on an older part of the page is
superseded. [Nutty's rod](https://www.nutty.com/threaded-rod/acme-threaded-rod/acme-threaded-rod-3-foot/)
and [nuts](https://www.nutty.com/nuts/acme-thread-nuts/) add $22.07. [Harbor Freight's LED](https://www.harborfreight.com/30-lumen-key-chain-led-flashlight-64886.html)
includes batteries for $1.99. These four lines are $119.06. Of the balance before tax, $47.64 uses older or secondary
prices and $99.50 consists of allowances. All values are USD for one machine.
The hub, limiter, pivot grip, food-safe funnel and shipping are the least certain
lines. If the allowances run 20% high, the total reaches roughly $305 even
before any other price change. Steel thrust backers have their own line.
The $5.63 thrust kit is a secondary reference whose listing could not
be confirmed. Two complete sets must cost **$20.46 delivered or less**
if other estimates hold. [VXB](https://vxb.com/search?q=NTA815) shows a
four-set pack for $39.99. Buying that pack would put the project at
about $321 before any extra freight.

Assumes pickup in the Indianapolis area, owner labor, owned tools including
a drill press, scales and clamps, test pieces from the sheet and water and
dummy weights already available. Excludes glassware and wine. Any tooling,
rental, shipping, guard changes or failed parts requiring cash count against
the $300. At this tax rate and $10 travel the most that can be spent on goods
and freight together is **$271.03**. Reject a basket over that amount. A
second sheet or outsourced machining would break the budget.

### Alternatives checked

* Two 2 × 4 ft boards provide 16 ft². These rectangular blanks need 20.83 ft²
  before saw cuts. A single 5 ft square fits them including the guards.
  The packing allows 90° rotation, 8 mm trim all round and 4 mm between
  blanks. Inspect the sheet, grain orientation, voids and actual thickness.
  This is a stock allocation. It has no hole pattern or tool paths.
* [Canal's 12 mm acrylic](https://www.canalplastic.com/products/clear-colorless-acrylic-sheet)
  was $475 per 4 × 8 sheet in the [previous study](../CRADLE-ACRYLIC.md).
  Even at a perfect area rate the 20.83 ft² of blanks would cost about $309.
  With 6.8 GPa across the birch grain and 3.2 GPa for short-term acrylic,
  an 18 mm strip has about 7.2 times the bending stiffness of a 12 mm acrylic
  strip of the same width. This compares bending stiffness only. Acrylic also
  needs allowance for creep and cracks at holes. Panel seams add joints.
* The [WG1500SR](https://www.dutton-lainson.com/proddetail.php?prod=10952)
  split-reel worm winch lists at $134.99. Even removing the $34.70 drive,
  $16 safety parts, $3 thrust backers and all $18 rod freight, this substitution
  reaches about $352 before the cable drive. The previous gearbox was already a worm.
* The [earlier acrylic design](index.html) started at $1,968 DIY. The 11
  metal links and original worm drive alone cost $315.52 before shipping.

## Dimensions and iterations

Use mm, with x toward the heel, y up from the table and z across the tray.
Tray coordinates u and v coincide with x and y at level, with the origin at
the mouth. At tilt θ, x = u cos θ − v sin θ and y = 550 + u sin θ + v cos θ.

1. The first vertical screw had a tail that passed through the table. A
   higher pivot cleared the table at the cost of a wheel that traveled 230 mm.
2. A rear handwheel at (375, 430) and a nut at (0, −125) took 62.9 turns.
   At 60 N·m and 500 N/mm for the two mounts together it deflected 0.90°,
   beyond the 0.5° design target.
3. The next trial moved the rear pivot to (400, 430) and the traveling nut to (25, −159)
   on the drive-side cheek. That trial used z = 220. Anchor both the lip pin and
   the rear trunnion in one continuous tower. This closes most of the force
   through the side panel. Through-bolt the gusseted feet to the base instead
   of screwing into end grain.
4. The 74 mm wheel reached 3 mm into the moving side. Reduce the radius to
   46 mm including spinner sweep, with the grip axis at 36 mm. This gives
   25 mm lateral clearance to the bare wheel. Bring the rear support to **(240, 430)**,
   retaining the **(25, −159)** nut position. Shortening the maximum span by
   160 mm more than doubles the ideal reverse-jam buckling load. Terminate
   the upper drive tower at x = 285 above y = 265. Flare the rear edge out
   to x = 445 at y = 133 for the same wide foot. The projected wheel clears
   the end of the shortened guard by at least 16.9 mm before hand clearance.
5. **Move both ends of the screw out to z = 245** for the hand. The wheel
   now clears the tray by 50 mm. A 35 mm radius hand envelope centered on
   the grip, 52 mm behind the wheel, clears the tray by 25 mm and the
   guard by 51 mm. This is a geometric allowance. Test knuckles, the
   release lever and wrist through the cycle with the guard installed.
   The wider offset needs a reinforced tower and moving fork.

| Calculated over −50° through +30° | Full methuselah | 60 N·m throughout |
|---|---:|---:|
| Largest pull | 415 N | 496 N |
| Hand force at 36 mm radius | 19.9 N | 23.8 N |
| Predicted elastic rotation at 500 N/mm | 0.371° | 0.476° |
| Combined mount stiffness needed for 0.5° | 370 N/mm | 476 N/mm |

The drive shortens from 345.7 to 138.9 mm. A 2.54 mm lead takes **81.4 turns**
each way, about 81 seconds at one turn per second. The wheel center moves
about 33 mm as its housing rocks. The screw allowance is 514 mm before
confirming the hub stack. The projected lever stays between 121 and 161 mm.
The two shaped sides, remaining moving blanks at 750 kg/m³ and 0.75 kg
of moving fittings give 7.76 kg at (212, −70, 32). Round this to a 7.8 kg
tray centered at (212, −70, 35). Use the full 11.1 kg bottle at (390, 0, 0),
thread friction 0.20 and rolling resistance equivalent to 0.015 at 8 mm
radius. The resulting peak gravity moment is 58.9 N·m. The 60 N·m trial
has little spare capacity for heavier parts. Weigh the build. At 300 N/mm
combined mount stiffness the same 60 N·m trial deflects about 0.79°.
Backlash of 0.25 mm could add 0.118° if the force reverses. Elastic rotation
does not account for backlash or settling.

### Joints and alignment

* The 760 × 510 base spans x = −210…550 and z = −220…290. Each tower is a
  single sheet with a continuous header from y = 510 to 590. Its forward
  edge at the drive is x = 155 below that header. The rear support is part
  of the same tower as the hinge. Bolt centers are x = 177 and 420 on the
  drive side, 105 and 348 on the other. Glue and gusset the foot rails.
  Seat low-profile bolt heads and load-spreading washers flush underneath.
  Verify remaining thickness and pull-through with the real stack.
* On the drive tower, bond a 130 × 450 mm reinforcing panel from x = 155
  to 285 and y = 110 to 560 on the outer face. Save this piece from the
  200 × 492 mm waste rectangle under the header before rounding the corner.
  End the gussets below y = 110. This doubles the 130 mm neck at the
  rear pivot. The single ply would exceed the trial stress limit in a jam.
* The tray sides span z = ±131 to ±149, leaving a 262 mm bay. Allow 3 mm to
  the towers. Double the wood locally at the two ½-inch mouth pins on both
  the tray and the towers. Put the added thickness away from the running gap.
  Drill the two sides together and align with a temporary axle, then use
  separate captive pins, keeping one side free to float axially. Keep threads
  outside the bearing surfaces. The four plies plus gap consume 75 mm before
  washers and retention. A 3-inch clevis pin is too short.
* A closed cross box between the cheeks spans u = 0…108 and v = −175…−58.
  Its four glued walls resist the twist from pulling on just one side.
  The box surrounds the nut axis in projection. The hub extends beyond
  that corner. Use three inner fork laminations and one outside the nut.
  Bond the inner pad over a full 100 mm of height and verify that at least
  54 mm of effective wood thickness acts together locally. Use the box ends to spread that load.
  On the moving cheek a wooden fork straddles the nut block. Two opposed
  short pivot stubs enter from either side and stop short of the screw.
  A bridge across the fork occupies u = 5…45 and v = −103…−85. The nut
  must turn with the screw line while its hex stays captive in the block.
  The housing at the other end also pivots. Fit radial guides and opposed
  ½-inch thrust races with steel backing. The 12 mm 51101 bearing is too small.
* Keep the fork hub inside a 37 mm radius. The hood spans x = −210…300,
  with inner limits x ≥ −192 and y = 323…512. The smallest nominal gaps in
  the projected sweep are 5.5 mm from bridge to a 15 mm radius stop, 6.9 mm
  from screw tip envelope to hood and 11.1 mm from fork to header. These are
  two-dimensional bounds. The fork width, head projections, moving slots,
  guard fastening and finger exclusion need a real mock-up. Relieve the
  top and bottom returns at both bonded doublers. Keep the screw on the
  outside of the tray. It appears over the funnel in some views because
  they are in different planes.

### Tray settings and swept space

Fit two padded cam straps with a shoulder restraint that arrests forward motion
without bearing on the lip, plus a padded heel gate. Set the heel gate face
2 mm behind the measured bottle length before padding. Aim the LED up at the
shoulder from a side clip. Use 120° lined V supports with 2 mm pads. Shim the
neck seat over the box and move the two-ply rear seat on paired removable
pegs. Fit to the actual bottle with a mouth alignment jig. Nominal diameters
alone do not set the lip precisely on tapered or irregular glass.

| Bottle | Rear station u, mm | Wood below peg, mm |
|---|---:|---:|
| 750 mL Bordeaux | 225 | 70.5 |
| 1.5 L magnum | 260 | 57.5 |
| 3 L jeroboam | 345 | 33.3 |
| 6 L impériale | 370 | 19.7 |
| 6 L methuselah | 440 | 14.2 |

The bare, centered 37 mm radius decanter neck can miss the stream. A
0.5 m/s point jet along the bottle axis lands 82–130 mm forward at rim
height. Set the receiver center **75 mm forward** of the pivot, on the
18 mm base. Use a food-safe funnel with a clear opening of about 200 mm
and rim 318 mm above the table. Support it securely and leave an air path.

Test the entire 240 mm diameter × 225 mm receiver and the 200 mm diameter
× 300 mm funnel envelope separately as solid cylinders at x = −75. All
five sizes clear the first vertically by at least 101 mm and the second
by 26 mm. Tray sides clear the wider cylinder by 11 mm laterally and the
base by 33.5 mm. These are projected gaps. They exclude deflection, LED,
straps, peg tips and hands. Do not add a riser without another sweep.

For a point jet released from the bore axis to the bottom of a 24 mm
radius lip, the 0–0.7 m/s samples land within the opening with at least
13 mm to spare. At 0.8 m/s the worst sample misses by 12 mm. Exit speed,
wetting, glugging, sideways drift, splash and funnel drainage need water
trials at controlled pour rates. No ordinary decanter takes all 6 L.

The tray edge initially left too little wood below the pegs. Use the lower
edge through (−35, −195), (80, −195), (160, −145), (475, −145), (592, −70).
It leaves 14.2 mm below a 10 mm hole for the largest setting. Keep peg ends
flush on the running side. The 42 rectangles include two 18 mm plies for
the rear block.

### Holding and overload protection

A spring-loaded pawl engages a 24-tooth plywood ratchet fixed to the screw
**between the bearing and the overload release**. A fixed bracket on the
rocking housing carries the pawl. Gravity acts toward rest throughout this
sweep. Cranking up advances the ratchet. Lowering requires holding the
release while controlling the crank. Releasing the lever should re-engage
within one tooth, 0.106 mm of screw travel or about 0.05° before lash and
impact. Add rotary end dogs on the screw and a captive parking pin. The
thread alone can back-drive below a friction coefficient of 0.0685.

The trial overload release couples the wheel to the ratchet hub via two
opposed spring ball plungers at 20 mm radius running in steel dimples.
Target 1.2 N·m, with a fixture check in both directions between 1.05 and
1.40 N·m. The hardware allowance requires home fitting. No part fit, cost
or repeatability has been proven. At 1.4 N·m and thread friction 0.10 the
screw could exert 1.40 kN, rising to 2.00 kN at 0.05 even before impact.
No single torque setting guarantees a force ceiling.

A dry thread at friction 0.30 can demand about 1.16 N·m, above a low
release setting. Stop on premature release and check alignment and
lubrication. Never increase the setting to overcome a bind. Require a
measured release before 2 kN in both directions, as well as reliable
lifting and arrest. At very low friction even this release may overload
the frame. If repeatable limits cannot be demonstrated, redesign the
release to sense axial force directly.

| Opposing couple screen, worst direction | 1.4 kN axial | 2 kN axial |
|---|---:|---:|
| Base bolt uplift | 2.01 kN | 2.85 kN |
| Bearing at doubled hinge | 4.08 MPa | 5.80 MPa |
| Bearing on two ⅜-inch pivot stubs in 18 mm cheeks | 4.08 MPa | 5.83 MPa |
| Fork bending at 105 mm offset on 100 × 54 mm section | 3.03 MPa | 4.32 MPa |
| Tower bending, single 130 × 18 mm section | 16.75 MPa | 23.93 MPa |
| Tower bending, reinforced 130 × 36 mm section | 4.19 MPa | 5.98 MPa |
| Box shear with half the drive moment transferred | 0.35 MPa | 0.50 MPa |
| Ideal pin-ended screw buckling factor in reverse | 4.33 | 3.03 |

Assume 8 MPa bearing, 10 MPa bending and 0.8 MPa rolling shear for trial
comparisons. The doubled section needs full shear transfer through the
bond. Test the 210 N·m fork and 168 N·m tower cases. At working load the base bolt sees
about 353 N. These estimates exclude a local obstruction, asymmetric
contact, dynamic arrest, glue-line failure, fastener pull-through and
tower twist. The limiter cannot protect fingers. Exclude access to the
entire swept region, including under the neck.

## Before a loaded pour

1. Confirm delivered cost and actual sizes. Make the fork, bearing, wheel
   and latch first. Verify both load directions, release, spring return,
   missed-tooth arrest, retained setting, stops and wear on a protected
   fixture. Measure force directly as well as hand torque.
2. Check the complete sweep with guards and an empty dummy. Measure combined
   mount stiffness against 476 N/mm, the pin fits, bite of the shoulder
   restraint, frame twist and mouth movement. Check every receiver and bottle.
3. Test with restrained inert weights and water on a protected stand.
   The assumed mass distribution tips at a horizontal force of about 82 N
   at y = 530 mm on a fully supported flat board. Check real stability,
   board flex, bolt pull-through, slip, local obstructions and accidental
   release before considering glass or wine. If protection, testing or the
   receipt exceeds the cap, this candidate fails the brief.

Run `mise run cradle-budget` for the estimate, sweep and stock coordinates
in `build/cradle_budget/design/`. Run `mise run cradle-budget-drive -- --pull --x 240 --y 430 --r 25 --offset -159 --crank-radius 36`
for the bare geometry with the drive module's default bearing and hub settings.
