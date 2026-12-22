# Build and test the Sickle Easel

**Prototype. Nobody has built or load tested it.** Read the [design record](README.md)
before ordering. Plan for a helper and a bench test of the brake. Keep the
tray supported until it can hold itself. Keep clear of the gears, the
closing ribs and the gap between the crank, reaction arm and post.

Look from the bottle mouth toward its base (heel). The crank is on your
right. Judge clockwise **from the knob side**. Inside means toward the
bottle. Red marks the work in each picture. See the [whole assembly](exploded.webp).

## Get ready

Order the [coupon](sheet-coupon.svg) first. Use the same 6.2 mm birch and
laser settings as the job. Ask who compensates for the width burned away
(kerf). Order actual size in millimetres. Follow the grey grain arrow.
Cut only the blue outlines.

After step 1, order sheets [one](sheet-1.svg), [two](sheet-2.svg),
[three](sheet-3.svg) and [four](sheet-4.svg). Keep the [gauge](parts.csv).
Mark each outward face and side in pencil before separating the parts.
Use the [layout](nest.csv) and the [labelled previews and metal cuts](README.md#reproduce-it).

- Set out a flat board, clamps, square, straightedge, pencil and paint pen.
- Get calipers, feeler gauges, a tilt gauge, a timer and a luggage scale.
- Have a vise, hacksaw, files, abrasive paper, hollow punches, scissors,
  an end-grain block, masking tape, clean gloves and isopropyl alcohol.
- Try two thin 9/16 in wrenches and a torque wrench in the frame before gluing.
- Arrange a calibrated press or a shop to test the springs and lining.
  The luggage scale alone cannot measure the spring force.
- Get empty bottles, water and a basin big enough to catch a full pour.

Use the [shopping file](hardware.csv) for sizes, grades and links.
“Use” counts pieces on the machine or supplies needed. Order the **packs**
column. Zero means cut from stock already listed. Include the spare discs.
A fender is a wide washer. A nylock has a nylon ring. A jam nut is thin.

| Part | Use | Packs | Shop and code |
|---|---:|---:|---|
| Arm axle bolts | 2 | 2 | Bolt Depot 14865 |
| Tray link bolts | 2 | 2 | Bolt Depot 14865 |
| Hinge and tail bolts | 4 | 4 | Bolt Depot 14861 |
| Lip bolts | 2 | 2 | Bolt Depot 221 |
| Post bolt | 1 | 1 | Bolt Depot 621 |
| Left shaft bolt | 1 | 1 | Bolt Depot 14999 |
| Thin nylocks | 12 | 12 | Bolt Depot 18199 |
| B7 rod | 1 | 1 | Bolt Depot 23749 |
| Left coupling | 1 | 1 | Bolt Depot 12116 |
| Inner hex nut | 1 | 1 | Bolt Depot 2650 |
| Jam nuts | 3 | 3 | Bolt Depot 2662 |
| Right coupling | 1 | 1 | Bolt Depot 12116 |
| Disc A | 1 | 1 | SendCutSend custom A |
| Discs B and C | 2 | 4 | SendCutSend custom B/C |
| Bushes | 2 | 2 | SendCutSend custom bush |
| One-way bearing | 1 | 1 | Bearings Direct CSK25 |
| Carbontex rings | 4 | 1 | Smooth Drag Carbontex .030 |
| Left fender | 1 | 1 | Bolt Depot 7631 |
| Hardened dowels | 14 | 15 | Olander 18R112DOWA |
| Short sleeves | 7 | 2 | Grainger 786HZ0 |
| Long sleeves | 3 | 0 | Grainger 786HZ0 |
| Pinion sleeves | 2 | 0 | Grainger 786HZ0 |
| Link and post spacers | 3 | 3 | Bolt Depot 13769 |
| Middle post spacer | 1 | 1 | Bolt Depot 13769 |
| Trimmed post spacer | 1 | 1 | Bolt Depot 13769 |
| Axle spacers | 2 | 2 | Bolt Depot 13769 |
| Thin nylon washers | 77 | 140 | Olander FWN-50-750-032 |
| Fine shims | 10 | 1 | Walmart 20093853072 |
| Small fenders | 6 | 6 | Bolt Depot 2970 |
| SAE washers | 21 | 21 | Bolt Depot 2978 |
| Disc springs | 8 | 8 | Olander B0750-040S |
| Clevis pins | 2 | 2 | Ziegler Bolt 31N112PCL |
| Clevis shims | 2 | 2 | Bolt Depot 2977 |
| Lock pin | 1 | 1 | Grainger 410F19 |
| Hitch clips | 2 | 2 | Bolt Depot 27196 |
| Ball knob | 1 | 1 | Grainger 3GDD8 |
| Knob bolt | 1 | 1 | Bolt Depot 195 |
| Light | 1 | 1 | Walmart 20841407354 |
| Cam straps | 2 | 1 | PowerTye 45004-2 |
| Pads | 2 | 1 | Walmart 20006217013 |
| Feet | 6 | 0 | Walmart 20006217013 |
| Cork | 1 | 1 | Walmart 19229566802 |
| Elastic loops | 4 | 1 | Walmart 10320282 |
| Wood glue | 1 | 1 | Walmart 46356954 |
| Knob washers | 2 | 2 | Bolt Depot 2976 |
| Epoxy | 1 | 1 | Walmart 46356949 |
| Threadlocker | 1 | 1 | Walmart 19868954 |
| Stain | 1 | 1 | Walmart 17300047 |
| Wax | 1 | 1 | Walmart 21469752 |

## 1. Measure before ordering the cut

![Coupon with the separate test tongue in red](step-01.webp)

1. Measure each sheet at several places. Accept **6.0 to 6.5 mm** only.
   Thinner stock fails the strength requirement.
2. Put the loose tab to the right of the coupon, wide slot row on top.
   The centre column matches the cuts. Left is 0.15 mm tighter, right
   0.15 mm looser. Measure the middle openings against the table.
3. If the shop cuts on the line, subtract the drawing width from the cut
   opening to find full kerf. Check against the loss on the loose tab.
   Run `mise run easel-cut -- --kerf WIDTH` with that width in mm.
   Repeat the coupon from the matching folder under `build/easel/cut`.
   Compensate only once.
4. Work up from the bottom. Seat the tongue edge first. It must go in square
   without splitting or rocking. Fit thick tabs on scrap before committing.
5. Dress the steel tube to 12.70 mm outside diameter (OD). It must turn
   freely in the running hole. Try a dowel in the small round hole. It must stay snug.
6. Measure the square neck under every flat bolt head across its flats.
   Accept 9.35–10.29 mm. File the fixed squares just enough to seat each
   neck without rotation. Check the sliding neck passes the top slot.
7. Confirm a plain-bore CSK25. Measure the inner and outer diameters of
   the **flat ring on each face of the inner race**. Exclude the chamfer
   and gap. Record the smaller usable land before cutting any Carbontex.
8. Check each Ziegler clevis pin on receipt. Measure from under the
   head to the hole centre. Reject any outside the limits in step 8.
9. Measure both couplings across flats. Check for 9/16 in and a sliding
   fit in the hex holes in step 11. Check the uncut length is 44–45 mm.

| Check before glue | mm | in |
|---|---:|---:|
| Coupon centre slot | 6.40 | 0.252 |
| Panel tab slot | 6.40 | 0.252 |
| Sleeve bore in pinion flange | 12.75 | 0.502 |
| Running bore in tray rib | 12.90 | 0.508 |
| Clevis bore in wheel | 7.95 | 0.313 |
| Clevis bore in link | 8.10 | 0.319 |
| Elevator bolt square | 9.70 | 0.382 |
| Prop arc width | 10.90 | 0.429 |
| Crank bore | 25.10 | 0.988 |

### Choose the washers

Count thin nylon washers **per joint**, after the fixed spacers.
Each unit is 0.032 in (0.813 mm). Measure the stack you actually have.

| Pivot / ply in mm | 6.0 | 6.2 | 6.5 |
|---|---:|---:|---:|
| P lip | 15 | 15 | 15 |
| A arm | 4 | 3 | 3 |
| K link | 3 | 3 | 3 |
| Post | 3 | 3 | 3 |

| Joint | Space before wood, mm | Subtract |
|---|---:|---|
| P | 19.050 | single rib and sleeve trim |
| A | 15.875 | glued wheel and sickle |
| K | 9.525 | link |

For intermediate thicknesses, fill the space left after subtraction.
Keep **0.30 to 1.10 mm** of end play after tightening. If another unit
would leave too little but the gap exceeds the maximum, add a 0.10 mm
shim. Recheck after glue-up. The shaft and post have their own settings.
Finish the fenders to 1.6 mm. Measure the SAE washers and use only
1.30–2.00 mm thickness. File the tube ends square and remove burrs.

## 2. Glue the layers

![Matching side, tray, wheel and rear seat layers](step-02.webp)

Dry fit both mirror sets first. Stain the exposed sickles and links walnut.
Leave all glue faces bare. Spread wood glue over the full mating faces.
Use bolts and sleeves to align holes, then pull them before the glue sets.
Clamp flat until cured.

- Glue the short side layer inside the long plate, square A hole inward.
  Centre the round backing pad outside over A. Sight through the bore.
- Glue the two rectangular post crossboards together with edges flush.
- Glue the short notched rib inside the long rib, square K hole inward.
  Check both strap hooks (horns) line up and the lip end stays single.
- Glue each dark sickle outside its spoked wheel. Match every tooth.
- Glue the doubler on the **lip face of the wide fixed rear V**.
  Run face grain across the tray (z) on both pieces. Line up the two
  2 mm holes with temporary pins. Check both slopes are flush. The cork
  in step 14 must span both plies so they share the landing load.

## 3. Seat the captive bolts

![Captive bolts on the inside of the plate and rib](step-03.webp)

1. Trim the long elevator bolts to 2¼ in measured from the **top of the
   head**. Dress the ends. Try a nut past each cut.
2. From inside, seat one at A on each plate and one at K on each rib.
   Fit a short bolt at H beside each curved slot.
3. Epoxy the fixed square necks into the wood. Draw the heads flat with
   temporary washers and nuts. Keep the threads clean. Check each head
   fits within 38.1 mm and clears the belly panel.
4. Slip the remaining short bolts into the arcs from inside. **Leave these
   necks free.** Turn each square with the curve. Check both flat stops.
   Fit these now while you can still reach behind the panel.

## 4. Join the sides

![Panel, post crossboard and hand bridge between side plates](step-04.webp)

1. Stand the plates on edge with short layers facing inward.
2. Glue in the belly panel, hand slot toward the rear feet. Seat all four
   tabs on each side. Wet the entire front joint with glue. It carries
   the load from the brake post.
3. Glue the double crossboard into the broad slots below the post.
4. Fit the bridge between mouth and shaft. Glue its paired tabs flush.
5. Pass the straight rod and journal sleeves through the B holes.
   Put a bolt through each lip hole P. Check square and parallel.
6. Slide both tail bolts to each end. Check the heads clear the cutaways.
   Clamp, cure and remove the alignment hardware.

## 5. Stand the prop

![Folding front legs and arch with the left lock pin](step-05.webp)

1. At H and the sliding tail bolt, fit a ⅜ in SAE washer, prop rib,
   another SAE washer and thin nylock. Put the short end on the slider.
   The comb tabs face forward.
2. Snug each nut, then ease it a quarter turn. Check the ribs swing
   freely with at least one complete thread through the nylon.
3. Swing the toes forward until both squares reach the slot ends.
   Push the tethered pin through the left rib and plate from outside.
   The stops should take the load before the pin does.
4. Glue the arch over both combs, crosspiece up. Stand all four feet flat
   until cured. Check the pin locks fully both open and folded. Reopen and pin.

## 6. Hang the tray on its stops

![Tray ribs, fixed seats and the two rubber stops](step-06.webp)

The picture sets the tray aside so you can see where both pads go.

1. Glue the narrow neck V in the slots nearest P. Glue the doubled V
   farther back. Both open upward. Bring the other rib onto the tabs.
2. Align both P holes on sleeves and a straight rod. Check parallel ribs
   and try the loose boards in matching notches. Cure and pull the rod.
3. Cut two **structural rubber pads** to the table. Bond one under each
   rib on the belly panel. Measure along the plate from P and across from
   the machine centreline. The short dimension runs along the plate.

| Each rest pad | mm |
|---|---:|
| Length × width × thickness | 10 × 12.4 × 5 |
| Centre from P | 420 |
| Centre either side | 107.2 |

4. Set the tray on both pads. At each P put an SAE washer and a ¾ in
   steel sleeve on the 1¾ in bolt. Insert from inside.
5. If the bolt is short, shorten the sleeve by the shortage. Also remove
   any excess of the washer pair over 3.30 mm. Face square and recalculate
   the head-side packing.
6. On the sleeve fit head-side nylon washers, the single rib and plate-side
   washers. Start with 6 units against the plate and the balance at the head.
7. Pass the bolt through both plate layers. Add an SAE washer and nylock.
   Centre the tray by moving units between sides of each rib.
8. Lower slowly. Both pads must touch together at -50° within 0.15°,
   before either rib hits the panel or either wheel reaches its lower stop.
   Check again after fitting the drives. Never use crushed or missing pads.

## 7. Make two pinions

![Pinion spread apart to show the pins between the flanges](step-07.webp)

| Pinion check | mm | in |
|---|---:|---:|
| Steel sleeve length | 32.25 | 1.270 |
| Between inner faces | 18.60 | 0.732 |
| Maximum outer recess | 0.10 | 0.004 |
| Minimum inner inset | 0.30 | 0.012 |

1. Dry fit two flanges and seven hardened pins on each long hub sleeve.
   The sleeve already includes the extension.
2. Keep the outer flange flush with the sleeve end or slightly recessed.
   Check the gap with the gauge edge-on at several points.
3. Measure the steel projecting past the inner flange. With the outer face
   flush expect 1.65 mm at the thinnest stock and 0.65 mm at the thickest.
   Reject anything below the table minimum.
4. Remove the gauge. Epoxy both flanges to the sleeve and centre the pins
   between the outer faces. Keep the bore and steel ends clean.
5. Clamp parallel. After cure, roll each pinion along its wheel by hand.
   Check every pin enters a gap freely.

## 8. Dry fit the right drive

![Right link and wheel entering the drive together](step-08.webp)

Have a helper support the tray. The pinion flanges trap the toothed rim.
Offer the link, wheel and pinion together. Rehearse both sides before
locking either. Saw the long rod down to a handy length, but keep it
longer than the maximum in step 12. The bench test uses this same rod.
Let the extra length project outside the right side until the final cut.

| Drive check | mm | in |
|---|---:|---:|
| C head underside to hole centre, minimum | 22.80 | 0.898 |
| C head underside to hole centre, maximum | 23.50 | 0.925 |
| C cross-hole diameter | 3.572 | 0.141 |
| C clip wire diameter | 2.032 | 0.080 |
| Wire centre outward of hole centre | 0.40 | 0.016 |
| Maximum clip radius from pin axis | 16.0 | 0.630 |
| Shaft packing each side | 1.90 | 0.075 |
| Total shaft end play | 0.40 | 0.016 |

1. At C push the clevis from inside through the small link eye, wheel and
   sickle. Fit the 1 mm shim outside, then the clip through the cross-hole.
   Check the link pivots, the pin stays snug in the wheel and both legs
   stay within the radius above. Fit the shim to the actual grip.
2. On A fit the ¾ in steel sleeve. Slide the ⅛ in nylon spacer and A
   washers over it.
3. At K fit two small fenders against the rib and a 1 in steel sleeve.
   Fit the 15.875 mm nylon stack and K washers over it. Make the fixed
   nylon stacks to finished length as listed in the shopping file.
4. Put the shaft jam nut on the rod. From the left end slide on round-hole
   disc A, pinion flush face toward A, then the ¾ in journal sleeve.
   Leave A unbonded for the bench test.
5. Pack the journal between flange and plate with two nylon units and
   fine shims. Stay within 0.05 mm of the table on each side.
6. Mesh the pinion. Slide the wheel onto A, large link eye onto K and
   journal into B. In the bay thread on the full nut, left jam nut and
   left coupling in that order. Snug the full nut against the journal.
   Check metal bears on metal and the plate stays free.

## 9. Match the left drive

![Left pinion and wheel viewed from the left end of the shaft](step-09.webp)

1. Repeat C, A and K on the left. Fit the left bolt from outside through
   the large fender, pinion and packed journal. Start it into the coupling.
2. Adjust the coupling for the total shaft play in step 8. Check that the
   two threaded ends have room between them inside it.
3. Ease both wheels to the +30° pour stops together. Hold the coupling
   with one wrench. Snug its jam and the left bolt in turn.
4. Mark both pinions and the rod. Roll the drive back onto both pads.
   Check the marks track together. Repeat this alignment at final tightening.

## 10. Secure the pivots

![Outer washers and locking nuts at the pivots](step-10.webp)

1. Fit an SAE washer and thin nylock outside A and K on each side.
   Tighten against the steel. Finish P too.
2. Check for a full thread beyond each nylon ring. Recheck the play in
   step 1. Correct the packing if wood drags or rocks.
3. With support, move slowly through the stroke. Watch the clips past
   the flanges and post location. Tooth clearance is only 0.15 mm.
   Stop at any catch. Check both pads meet first on the way back.
4. Before fitting the brake, measure how much the empty tray helps.
   Hold the exposed journal jam and tighten the full nut against the
   steel sleeve to 20 N m. Mark the jam and rod to spot any slip.
   With a helper guarding the level tray, put a thin 9/16 in wrench
   on the jam. Balance the wrench so its weight gives no help.
   Loop the scale 180 mm from the shaft. Pull square, clockwise,
   just enough to hold. Check the marks and record the pull for
   step 13. Remove the wrench and support the tray.

## 11. Test the brake on the bench

![One-way bearing beside its reaction arm and the post that holds it](step-11.webp)

### Match the metal and lining

Read each bore as a diameter for round holes and across flats for hexes.
Use 304 stainless for the discs and mild steel for the bushes. Measurements
are in mm. Cut two of each carbon ring, one for each face.

| Piece | Bore | OD | Thick |
|---|---:|---:|---:|
| Disc A, round | 9.70 | 44.8 | 3.175 |
| Discs B and C, hex | 14.45 | 44.0 | 3.175 |
| Both bushes, hex | 14.45 | 24.75 | 6.35 |
| Bearing | 25 | 52 | 15 |
| Carbontex on race | 27.2 | 31.0 | 0.76 |
| Carbontex on crank | 32.0 | 42.0 | 0.76 |

1. Hold the outer ring. Turn the inner race. Find the face from which
   the inner race turns **clockwise freely and locks anticlockwise**.
   Mark that side of the outer ring FREE with a clockwise arrow.
   It must face the knob. Check again **before any glue**.
2. Look for a groove (keyway) in the inner bore. If present, mask the
   bearing gap, fill the groove flush with epoxy and cure. Check that
   nothing projects into the bore or above the flat land.
3. File both edges of each bush. Sand the OD evenly until each turns
   freely in the race by hand. Check the crank bore too. A tight bush
   couples the shaft to the brake and spoils the setting.
4. Dress any burrs on the discs. Reject a warped disc. Slide B and C
   separately on the right coupling. Hold the coupling and rock each
   disc. Allow **at most 1 mm of free turn at the rim**. More play makes
   the tray land harder.
5. Try a spare if loose. Alternatively, wax just the coupling flats as
   a release coat and bed the hex in epoxy. After cure, slide the disc
   off and remove every trace of wax. It must still slide freely.
6. Compare the race rings with the lands from step 1. The whole ring must
   sit on flat metal, clear of the bore, chamfer and outer race. If the
   land differs, size the rings to the usable flat and recut the crank
   pair to match. Check the **actual torque ratio** on the bench. Disc
   flex makes a ratio of mean radii unreliable. Recheck pressure too.
7. Punch the holes on end grain and trim the outsides to a full-size
   template. Check concentricity on both sides before bonding.

### Bond the faces

1. Wear clean gloves. Lay the bearing face up. Mask the gap around the
   inner race. Wipe only the land with a swab barely damp with alcohol.
   Never spray or immerse the bearing.
2. Coat the **back** of a race ring thinly with epoxy. Centre it and
   press lightly with a clean flat disc against the inner race alone.
   Remove squeeze-out at both edges. Cure, turn over and repeat.
3. Put epoxy inside the reaction arm bore. Centre the bearing through
   the thickness, FREE toward the knob. Keep the gap clear. After cure
   remove masking and check the free direction again.
4. Scribe concentric guides on the crank. Bond the crank pair flat.
   Allow at least 24 h and a full cure before testing. Keep all four
   working faces dry.

### Prove the pack before loading

Support the tray and take out the rod. On the bench, fit these from
the back toward the knob. Leave all wood out of this clamp.

- The full nut from inside the right plate.
- One SAE washer and both 31.75 mm fenders from the post.
- Disc A flat against the fenders, then the journal jam.

Hold the jam and tighten the full nut to **10 N m** on dry threads.
Draw one line across A, the jam and the rod. Dry fit as in step 12,
operations 1–5. After trimming, lock the coupling before refitting the
bearing. Grip the full nut in a vise and hold the jam with a wrench.
Tighten the coupling against the jam to **20 N m**. Leave the threads
dry. If only the jam is held, the rod can turn and loosen A.

Check the line after locking and after every test. If it has broken,
discard the reading. Tighten the full nut to 10 N m again, lock the
coupling again and repeat.

Support the rod so it turns freely. Restrain the arm at its post hole.
For the brake, put a 9/16 in wrench on the back nut. Loop the scale
180 mm from the rod. Pull anticlockwise as seen from the knob.
This tightens the nut. Let the crank follow. For slip, hold that wrench
still and pull the crank clockwise at the same radius. Never grip the
bare rod. Its threads must still pass the sleeves and left coupling.

- **Clamp.** Have the shop measure force against height for the springs
  alone across the possible setting range of 641–1,747 N. Never flatten
  them. A nut position alone cannot tell you the force.
- **Friction.** Start with light compression. Test three increasing
  loads up to the working setting. Stop increasing as soon as the brake
  reaches 5.60 N m or the crank hits its step 13 limit. At each load
  pull square to the lever anticlockwise three times. Record first
  motion and steady pull. With forces in N
  and lengths in mm, divide pull × lever length by twice the clamp force
  times the race ring's effective radius (about 14.57 mm as drawn).
  The starting coefficient must stay in 0.11–0.30. On both pairs the
  starting pull must be at most 1.15 times the steady pull.
- **Ratio.** Divide crank slip by brake breakaway at the same clamp.
  The model gives 1.213–1.254 with disc flex. Match that range when
  recutting. A larger crank hole raises the ratio. Repeat all readings.
- **Pressure.** Divide clamp force by the area of one race ring in mm².
  The model reaches 10.06 MPa mean. Have the shop compress a spare
  sample against clean stainless at that pressure and at the 15 MPa
  proof pressure. Reject crushing, permanent thinning, glaze, bond
  movement or loss of friction. Test a full ring too. Until it beds in,
  the edge can see 12–27 MPa at the low end of the friction range.
- **Working height.** Record the spring height at 5.60 N m brake
  breakaway. Check crank slip against step 13. If the crank reached
  its limit first, correct the ratio and repeat before proceeding.
- **Creep.** Mark rod and arm. Apply **4.25 N m** anticlockwise for
  24 h. Balance the wrench horizontally to the left as seen from the
  knob. Hang 2.41 kg at 180 mm with a catch underneath. Require less
  than 1° movement and no grease ring.
- **Chatter.** Pull slowly through a quarter turn. Keep the scale
  square to the wrench. Steady pull must stay within ±10% of its mean.
  Then turn by hand at one turn a second. Reject jerks or squeal.

If a test fails, check for drag at the bushes, rubbing rings or dirt.
Clean the discs and renew damaged or contaminated pairs. Repeat the
bench tests. If the pressure or friction is still outside limits, stop.
More spring force can overload the drive.

## 12. Fit the pack and cut the shaft

![Coupling, bushes, steel discs, crank and springs in shaft order](step-12.webp)

The picture spreads the pack along the shaft, from A on the left to
the locking nuts on the right. The right coupling drives B and C by
their hex holes. The left one joins the two pinions. Keep them labelled.
These are **reference lengths**.
Do operations 1–5 on the bench first. After the tests, strip the rod:

- Take off the spring nuts, springs, C, crank, B, arm and bearing.
- Hold the jam and undo the coupling. Take off the full nut and A.
- Return the washer and fenders to the post.

Refit the rod, jam, A, full nut and left jam as in step 8. Then repeat
operations 1–5 on the machine. The coupling is already cut, so in
operation 4 just check its recess. Measure before cutting the rod.

| Pack and shaft | mm |
|---|---:|
| Shaft to knob | 180 |
| Right coupling as drawn | 23.99 |
| Recess below C | 1.00 |
| Springs free | 11.989 |
| Springs as drawn | 9.957 |
| Springs flat | 8.128 |
| Rod cut range in model | 306.79–320.55 |
| Add to measured span | 21.5 |
| Rod past final jam nut | 3.5 |

### Dry fit and mark

1. On the bench leave A clamped against the two fenders. On the machine
   snug the journal jam against A on the right outer flange.
   Screw the right coupling up to the jam.
2. Slide on the arm and bearing, FREE outward. The journal jam sits
   inside the bore. Centre a loose bush on the hex in the remaining
   space. Check the race turns freely one way.
3. Fit B, the lined crank with its own loose bush, then C. All slips
   must be carbon against clean steel. Check neither bush takes the clamp.
4. Mark the coupling **1 mm below the outer face of C**. Remove it,
   saw it square, file and chase the thread with a bolt. Rebuild.
   Check C still engages the hex. The first SAE washer must rest on C
   without touching the coupling.
5. On bare rod fit a ⅜ in SAE washer, eight Olander B0750-040S springs
   in four opposed pairs, another SAE washer, thin nylock and jam nut.
   Put the small ends together in each pair. Wide rims meet between
   pairs and rest on the end washers. No two springs nest.
6. Set the springs to the working height measured on the bench. Check
   there is travel left before flat. With the left drive in position,
   measure from the **centre-facing mouth of the left coupling** to the
   **outer face of the last spring jam nut**. Add the allowance above.
7. Remove the rod and cut to that length within ±0.5 mm. Chamfer each
   end at most 1 mm. On refitting leave the projection in the table
   within ±0.5 mm. Check at least 14.29 mm of full thread enters the left
   coupling from each end and the tips do not meet.

### Lock the drive

1. Bond A to the flange. Keep the face flat and clean. Clamp the steel
   sleeve between the journal jam through A and the full nut inside
   the frame. Hold the jam and tighten the inner nut to 20 N m.
2. Repeat step 9. Lock the left jam against the coupling. Bring both rims
   to the pour stops together and hold the coupling while tightening
   the left bolt to 20 N m. Return to the pads and check the marks.
3. Apply Permatex 27100 to the **right coupling thread only**. Hold
   the journal jam with one wrench and tighten the coupling against
   it to **20 N m** with the other. Leave 24 h to cure on zinc.
4. Refit the bearing and bush. Fit the reaction post as below before
   closing the pack. Check FREE still faces out.
5. Refit B, crank and bush, C, seat, springs, seat, nylock and jam.
   Start with light compression. Leave both adjusting nuts dry.
6. Pass the knob bolt from inside through a small washer, crank and
   matching washer. Screw into the ball. The shank must turn freely.
   Check the crank clears the post head all the way round.

### Fit the reaction post

Work from the head inward. Grind the grade 8 head to 4.5 mm.
Put an SAE washer under it. Fit the 1 in and ¾ in steel sleeves end to end.
Over the sleeves, in order, slide on the following.

- Reaction arm slot.
- Trimmed nylon spacer. Start with the length below for your ply.
- Fine shims totalling 0.40 mm, then the post units from step 1.
- The 12.70 mm and 15.875 mm nylon stacks.

| Ply, mm | 6.0 | 6.2 | 6.5 |
|---|---:|---:|---:|
| Trimmed spacer, mm | 4.90 | 5.20 | 5.65 |

Add an SAE washer and two small fenders against the plate. Pass through
the plate pair. Fit an SAE washer and nylock inside. Adjust the nylon so
the arm sits square, centred on the bearing. Face the shorter steel
sleeve until the arm has 0.10 mm end play with the nut tight. Check the
post carries the turning force without pulling the bearing sideways.

## 13. Set both pulls with a scale

![Knob and crank ready for the two pull tests](step-13.webp)

Work empty. Have a helper press down on the bridge and guard the tray.
Loop the scale at knob centre. Pull in the plane of the crank, **square
to the shaft-to-knob line**. Read the peak at first movement. Use N for
the limits. The other columns are approximate scale readings.

| First motion | N | kg | lb |
|---|---:|---:|---:|
| Slip minimum | 35 | 3.57 | 7.87 |
| Slip target | 38.9 | 3.96 | 8.74 |
| Slip maximum | 42.5 | 4.33 | 9.55 |
| Lowering minimum | 27 | 2.75 | 6.07 |
| Lowering target at level | 29.6 | 3.01 | 6.65 |
| Lowering maximum | 32.5 | 3.31 | 7.31 |

1. Ease clockwise to the +30° stop. Pull clockwise until the crank
   slips relative to C. Stop at the upper limit even if it hasn't slipped.
2. Move back to level. Pull anticlockwise until the empty tray starts
   down. The shaft must turn with the crank. Check the lowering band
   elsewhere in the stroke too.
3. At level add the empty pull from step 10 to the lowering reading.
   The model gives **1.55 N** for a fully fitted empty tray. Divide slip
   by the corrected reading. Require at least **1.10 / 0.93**.
   For example, 39 divided by (30 + 1.55) passes.
   If short, check centring and recut both crank rings with a larger
   hole. Repeat the bench test. Tightening changes both pulls together.
4. Adjust the nylock by small fractions of a turn. Tighten for more pull,
   loosen for less. Measure both after every change. Never set by feel.
   Stay within ±10% of 7.00 N m crank slip and 5.60 N m brake torque.
   Multiply slip and corrected lowering pulls by 0.180 m to check.
   Keep the ratio within 7% of the nominal 1.25 as well.
5. Hold the nylock and lock the outer jam against it with a second
   wrench. Retest. Paint a witness line across both nuts and the rod.
6. Raise halfway and release over a support. It must stay. Raising
   should feel light, lowering firm. If reversed, support the tray and
   rebuild with FREE outward. Do not try to cure reversal by tightening.
7. Run in with 20 full empty lowering cycles. Repeat both scale checks
   and inspect the witness line. Continue only if every check passes.

## 14. Fit the seats, light and straps

![Tall bottle with neck loop on front horns and body loop on rear horns](step-14.webp)

1. Stick feet to both toes, both rear feet and both rounded chins.
   Check the open stand sits flat. Wax exposed pale wood only.
   Leave the crank arm and reaction arm bare. Keep wax and rags away
   from the pack.
2. Glue 2 mm cork over each V slope, across **both plies** at the rear,
   and on the bottle face of the heel board. Leave the ears bare.
3. Thread two elastic loops through the small panel holes. Park the
   loose V flat underneath when it isn't in use.
4. Tie the light to the heel side of the neck V with the remaining loops.
   Face it toward the glass. Check it stays clear of the bottle and stream.

| Location from P toward heel | mm | in |
|---|---:|---:|
| Fixed neck V centre | 61 | 2.40 |
| Light centre | 71.6 | 2.82 |
| Front horn slot, closed end | 157.5 | 6.20 |
| Rear horn slot, closed end | 437 | 17.20 |

### Choose the notches

Mark both ribs by bottle name. All distances below are in mm.
Measure along the tray from P to the middle of the rear V and the
lip-facing wood surface of the heel board. With the tray level, check
heights from P to the V point and the ledge under the heel ear before
cork. Negative means below P.

| Bottle | Length × width | Rear V | V height | Heel | Ledge |
|---|---:|---:|---:|---:|---:|
| Standard | 300.5 × 76.6 | 194 | -52.7 | 303.5 | -20.0 |
| Magnum | 356 × 99 | 262 | -64.2 | 359 | 3.9 |
| Jeroboam | 470 × 141 | 432 | -82.7 | 473 | -75.6 |
| Imperial | 493 × 164.6 | 400 | -102.8 | 496 | -76.7 |
| Methuselah | 571 × 174 | 400 | -102.8 | 574 | -80.4 |

Use the lift-out V for the first three profiles. The two 6 L shapes
share the fixed seat. The short Imperial sits 5.4 mm lower there.
The heel ears are 14 mm high. Put the edge 22 mm from them down.
For the Magnum only, put the edge 40 mm away down. Keep cork toward
the bottle. Check both ears sit on their ledges.

### Try the actual bottle empty

Use the two closed cam-buckle loops. Check web thickness at most 2 mm
and buckle no larger than 50 × 35 × 18 mm. Have the straps proofed off
the machine for one hour at 1.5 times the intended pour load. The worst
neck trial at that factor puts 193.2 N on a doubled end (96.6 N per
web). Reject buckle slip, damage or more than 5% stretch.

The collar is the full turn of web around the neck. Measure its rear
edge along the bottle from the lip. **Refuse any bottle that needs the
collar farther back than 148 mm.** The loop settings below are starting
lengths laid flat, half the closed perimeter, in mm.

| Bottle | Collar rear edge | Neck loop | Body loop |
|---|---:|---:|---:|
| Standard | 87.1 | 526 | — |
| Magnum | 93.0 | 481 | — |
| Jeroboam | 108.0 | 484 | 383 |
| Imperial | 90.5 | 557 | 415 |
| Methuselah | 128.0 | 497 | 437 |

1. Lower onto the pads. Support the heel and neck. Set the heel gently
   against its board first, then lower the neck into its V. Never let
   the bottle slide in. Check its mouth lines up with P.
2. Buckle the first loop and flatten it into a double band. Take **one
   full turn around the neck just ahead of the shoulder** on every bottle.
3. Drop each folded end over its front horn through the open slot from
   the heel side. Seat both ends behind the retaining lips. No web runs
   under the tray. Keep the cam off the glass.
4. For the **3 L Jeroboam and both 6 L bottles**, put the second double
   band straight over the body and hook it into both rear slots.
5. Take out slack. Check the neck stays down in the V. Secure loose tails.
   Try to slide and roll the bottle by hand. Neither should be possible.
6. With a helper guarding the tray, move through the stroke. Watch each
   buckle, horn and strap past the frame. Reject any lift, migration or rub.

## 15. Prove it with water

![Water trial at the peak shaft load, ten degrees below level](step-15.webp)

Recheck both scale readings with the finished tray empty. Use a hard
level table away from its edge. Secure the test area and put
a catch under the tray. Have a helper hold the bridge. Keep hands out of
the path of a falling tray. **With 6 L, never exceed one crank turn a
second anywhere**, including entry to the +30° stop and landing on the pads.

1. Start with the small bottle of water. Strap it as in step 14. Raise
   partway, release and check it holds. Lower smoothly to both pads.
2. Repeat with 6 L of water. At -10° let go. After the initial take-up,
   mark the heel position against a fixed rule. Require less than 1 mm
   drift in ten minutes and no continuing creep.
3. Open the bottle over the basin. Run to the +30° stop slowly. Use the
   scale to check first clockwise slip within step 13 limits. Stop pulling
   at the upper limit. Check the crank drives back down without slipping.
4. Refill at rest. With 6 L of water release the moving crank at -10°
   **50 times** under guard. Do 25 while lowering and 25 while raising,
   at up to one crank turn a second. Reset under control between trials.
   Stop at the first failure to hold, hard knock, foot lift or shifted mark.
   Keep the water load full for every release.
5. Unload. Inspect the teeth, pins, glued tabs, rear V, pads, horns,
   post, bonds, bush fit and witness marks. Repeat both scale tests.
   A damaged part or changed setting rules out use until repaired and retested.

## Loading and pouring

Open and pin the prop. Check all feet, seats, pads, clips and marks.
Put the tray down at -50°. Use the empty-bottle trial and strap route
in step 14. Keep the heel supported until it touches the board.

Brace a corkscrew on the lip or hold the neck while uncorking. The strap
is not for the cork's pull. Check the intended receiver with water through
the stroke. P is 550 mm (21.65 in) above the table. Catch splashes.

Press down on the bridge with one hand. Turn clockwise to raise and
anticlockwise to lower. Let go anywhere and the tray should hold.
Stay with it. **One crank turn a second at most with 6 L, both ways,
throughout.** Keep clear of the pinch point between crank, reaction
arm and post, the gear teeth, moving links, folding slots and closing ribs.

## If it creeps, slips early, chatters or loses hold

Keep the bottle strapped. Hold the knob if you still have control.
Keep people clear. Get help to steady the frame and support the tray
from outside its travel. Never adjust a loaded brake. If you cannot secure
the load, keep clear and get qualified help.

Once the tray is independently supported, have a helper support neck and
heel. Release the straps and remove the bottle. Lower the empty tray under
control. Check the witness marks and both pulls.

- For creep or loss of hold, check bearing direction and lock, race bonds,
  grease, glaze and spring height.
- For early slip, check the crank rings, bushes, hex play and shaft marks.
- For chatter, check rubbing, dirt and dried wine. Clean the steel discs
  and replace contaminated lining in pairs.

Repeat the bench, scale and water tests before use.

## Fold and carry

1. Remove the bottle and lower onto both pads. Hold the bridge.
   Wind the crank on through its slip in the lowering direction until
   it lies along the plate toward the rear foot.
2. Put the heel board in the farthest notch. Park the loose V in its loops.
3. Lift the front by the bridge. Pull the left pin. Swing the prop back
   90.6° to the other slot end. Push the pin fully home.
4. Strap a rib to the panel through the hand slot. Check the tray cannot
   open. Carry by the slot. Rest the [folded stand](folded.webp) on its
   chins and the far corners of the arch. Reverse the sequence to open.

## Yearly and after any spill

Unload first. Inspect glue, cork, feet, pads, teeth, clips, strap grip,
lock pin, nuts and witness marks. Look for rust, glazing and a shiny
grease ring at the carbon edges. If wine or grease reached the pack,
remove it, clean the steel and renew affected pairs. Keep solvent out
of the bearing. Repeat the scale and water tests before use, also after
damp storage, impact or a change in pull.
