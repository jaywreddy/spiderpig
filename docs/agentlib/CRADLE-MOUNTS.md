# Positive location for the acrylic wine pourer

[Explore the cutaways, exploded joints and reversal test](cradle-mounts.html) ·
[Where the loads come from](CRADLE-FEET.md)

**Keep the precision joints on the side assembly. Release the side at the
board.** The lower pivot needs three separate functions. A metal pilot in a
filled seat carries shear. Broad backed pads resist rocking. The arm rotates
on a replaceable bearing, independently of the pressure that holds the side
together. This is a coupon study. The CAD represents samples, without
production tolerances, final hardware or a complete moving assembly.

![Section through the proposed lower pivot](mounts/bushed_cut.webp)

## What changed in review

1. A plain 12.7 mm post in a 12.9 mm hole has 0.20 mm diametral clearance.
   With 4 kN nominal preload, 15% scatter, 5% further loss, 77 N axial
   separation and a 0.20 friction coefficient, one face can hold 631 N.
   Friction alone runs out below the inner seat's 1,113 N forward jam.
2. **Dry socket A** locates a 16 mm pilot in a 16.04 mm acrylic hole.
   The straight shaft enters a 12.72 mm socket. The two fits can add
   0.06 mm of free travel if unloaded. Temperature, bore finish and the
   alignment of both panels matter.
3. **Bedded socket B** retains the same removable metal fit. A cast annulus
   between the 16 mm pilot and an 18 mm opening takes up machining error.
   This is the least complex bedded control to test. The red ring in the
   exploded view illustrates cured bedding. It is not a loose spacer.
4. **Draw taper C** removes nominal play at a fully seated cone. With the
   drawn 30° half angle, the frictionless normals intersect the axis over
   a range of about 3.12 mm. The maximum bending moment about the middle
   of that range from normal contact alone is clamp times half that range
   times cot(30°). Even the high clamp case gives only about 12.6 N·m
   against 21.4 N·m of residual demand. Friction, the pilot or bolt can
   help. Their load sharing and galling are unresolved. A wedge against
   acrylic would create hoop tension. Set the taper aside.
5. **Paired pivot D**, the first complete joint to test, makes the inner
   flange, locating pilot and shaft a single piece. This removes the inner
   metal fit entirely. Keep the removable socket on the outside, where
   it can be withdrawn to service the arm. This costs a custom turned
   post. If the saving in play proves immaterial, two B sockets and a
   straight post are the simpler spare-parts strategy.

![Exploded paired pivot](mounts/bushed_exploded.webp)

## How much movement remains

The seat model reverses the full shear along one axis. The clamped face
acts as a spring with a friction limit. A second path through the pilot
engages after the radial gap closes. The detachable shaft's full metal
clearance is a separate allowance in series. Total travel includes that
allowance, clearance take-up and elastic deformation. Face slip measures
sliding at the acrylic interface and overlaps the travel. These values
exclude moving-eye clearance, shaft bending, socket tilt and the rest
of the frame. They are sensitivities at the **inner end only**.

| Inner seat at 20 °C, ±1,113 N | Nominal free travel | Modeled face slip | Total travel with low clamp | Total with friction set to zero |
|---|---:|---:|---:|---:|
| Loose reference | 200 µm | 177 µm | 240 µm | 293 µm |
| A, dry socket | 60 µm | 19 µm | 102 µm | 156 µm |
| B, bedded socket | 25 µm | 0 µm | 75 µm | 125 µm |
| D, integral post | 5 µm | 0 µm | 55 µm | 105 µm |

The 15 mm acrylic sheet gives a 14.5 mm pilot contact length. Use 3.2 GPa
for cast acrylic and 3 GPa for an assumed bedding layer. The model uses
20 kN/mm tangential face stiffness and bearing stiffness E × length / 2,
with the layer in series. It credits compression alone in the filler.
With no friction, projected pressures at 1,113 N are 4.27 MPa on the 18 mm
relief and 4.80 MPa at the 16 mm pilot. The study's nominal bore criteria
are 7.41 MPa sustained and 30.77 MPa in a jam. Local peaks, edge splitting
and bond compatibility need their own checks.

**Zero face slip is conditional.** At 20 °C the assumed 5 µm diametral
cure gap lets the pilot engage early. At a 631 N friction threshold the
model predicts first sliding at about 1,278 N. Reducing friction to 0.15
produces 15 µm of sliding. At 45 °C and 0.20 it predicts 5 µm as the free
gap opens to 25 µm. That is a temperature sensitivity, not an operating
rating. A stiffer 50 kN/mm face can also slide about 23 µm at 20 °C
because it reaches its friction limit before the pilot carries enough.
The nominal zero is a testable prediction, not a guarantee.

A useful bench criterion follows from the parallel load paths. If the
friction limit is F, face stiffness K, bearing stiffness B and positive
diametral gap g, sliding starts at F + B × max(0, F/K − g/2). The reference
jam permits roughly **20 µm** of effective diametral gap at the pilot
before the face slides. Measure it after curing, thermal cycling and
repeat use. A cold interference fit can still load the acrylic in tension.

## Paired sample dimensions and limitations

* Two 15 mm plate samples preserve the 71.45 mm moving gap. Both have
  3 mm conforming pads and 9.5 mm aluminum backing discs. The inner
  seat uses a 50 mm flange. Widen the inner acrylic land around the
  lower pivot to about 30 mm radius before considering this footprint.
  The original land gives only 12.8 mm to the nearest edge, leaving
  3.8 mm beside an 18 mm opening. The upper pivot has only 14.45 mm
  radial clearance to the front tie. Keep its inner end compact.
* The **outer** end sees less shear but more bending, about 24.9 N·m at
  the sheet mid-plane. A 56 mm flange can begin to lift under low clamp.
  The revised coupon uses a 68 mm flange and a 20 mm pilot in a 22 mm
  opening. The original outer outline has 44 mm of radial land. Allowing
  for the chamfer, the rigid annulus check retains at least 0.11 MPa
  compression in a stiff-end sensitivity, a small margin. The maximum
  pressure in the two-end check is about 4 MPa. This assumes rigid backing
  and compares shear entering at the face and at mid-thickness. Actual
  flange bending and pad creep can invalidate full contact.
* A 17 mm deep straight socket takes the journal. Its pilot wall thickened
  from 1.64 to 3.64 mm, with a 1.25 mm root radius and relief in the pad.
  At the outer end the nominal combined section estimate drops from about
  127 to 49 MPa. The 0.02 mm sliding fit can allow roughly 1.2 mrad of
  angular play over 17 mm. Neither the radial model nor that angle is a
  prediction of tip motion under combined bending and shear.
* The arm sample rotates on a flanged insert with a 16 mm OD and an
  **installed** bore of 12.76 mm around the 12.70 mm journal. This changes
  diametral clearance from 0.35 to 0.06 mm. The two spacer rings leave
  0.15 mm on either side. If the full 6.75 mm length carries the 1,845 N
  arm load, projected pressure is 21.5 MPa. With only the plate's 4.75 mm
  engaged it is 30.6 MPa. Verify retention in the arm, its remaining
  section, wear, alignment and free rotation. The metal shoulder must
  bottom before the screw runs out of thread. Clamp force must never
  pinch the moving arm.
* The paired model reserves 5.5 mm for a spring and washer stack. Its
  M6 × 35 envelopes give 11 mm nominal engagement in a 16.5 mm tap.
  No spring or torque has been qualified. Select the actual hardware from
  a load-deflection curve, match lengths to measured sheets and verify
  both engagement and bottoming with the stack fully compressed. The
  reaction disc must bear on the pad. A solid sleeve bypassing the pad
  would change the assumed preload path.

## Quick release at the board

![Two printed cheeks with a metal backing plate and separate shear keys](mounts/foot_exploded.webp)

Two printed cheeks capture the inner panel at the existing lower post
positions 60 mm apart. Metal discs, sleeves and bosses carry the transverse
screw compression. The sample shows cross-bolt envelopes. In a full side
the gap-side attachment has to mate to the existing post. A pair of
12 mm OD keys on the forward stud row engages the 9 mm board, backing
plate recesses and printed feet. One foot has a round opening. The other
is slotted across the width so the two keys can accommodate pitch error
while both resist longitudinal shear. The rear two studs have clearance.
The 104 mm stud pitch can change by about 0.16 mm relative to plywood
over 25 K. Do not make all four holes a tight fit.

At a 15 mm panel and the differentiated post restraints, the modeled
peak longitudinal load is 668 N. A softer post restraint increases it to
817 N. A rigid four-stud calculation across the stiffness trials gives
up to 329 N additional tension on one fastener. Actual sharing depends
on the flexibility of the shoe and board. With all 817 N on one key,
projected pressure is 7.56 MPa on the wood and 9.08 MPa over 7.5 mm
engagement in the printed flange. Two equally engaged keys halve those
figures. Check one-key take-up, slot-edge splitting, print orientation,
corner bending and the underside plate under repeated reversals. The
120 × 84 × 6 mm backing plate leaves about 2 mm under the nominal stack
before foot compression. Check the actual table clearance.

The intended travel split leaves each side assembled. Support the
mechanism and release the foot retainers with no load on the joint.
Lift the shoe clear of its locating studs. This introduces additional
retainers and no verified saving in pack dimensions, build time or BOM.
The current base layout, hand access, spring hardware, anti-rotation
features for the studs and full mechanism motion remain to be drawn.

## Test before making the full plates

1. Fixture both samples at the actual spacing. Try the same cast acrylic,
   machining process and fill material on scrap first. Check cure heat,
   shrinkage and compatibility under stress, including wine and cleaning
   exposure. Mask the threaded and rotating surfaces. The CAD depicts
   the cured volume only. Filling, venting and sealing need a process trial.
2. Compare the dry, bedded and integral seats on a guarded fixture.
   Use independent indicators across the pad, the shaft and the moving
   bearing. Reverse the load, return to zero and record the hysteresis,
   permanent offset, first slip and preload. Repeat after a sustained
   hold and several pack cycles. Stop for cracks, crazing, permanent set,
   increased clearance or binding.
3. Check the captured shoe on the real board. Repeat with one key
   taking the load. Inspect the backing plate, board, holes, printed
   roots and retainers. Verify the front-saddle guard separately.
   The regular jam excludes the ±30° reversal regions and the known
   front obstruction overload. No coupon result clears the machine for use.

Run `mise run cradle-mounts` for the reversal table and
`mise run cradle-mount-cad` for the six nominal assemblies and five
exploded STEP views. Both are isolated from the production drawing and BOM.
