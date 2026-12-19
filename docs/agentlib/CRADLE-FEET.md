# Where the acrylic carries load

[Open the interactive illustrations](cradle-weak-spots.html) · [Original acrylic study](CRADLE-ACRYLIC.md)

[Next iteration](CRADLE-MOUNTS.md) · [Explore the pivot and base designs](cradle-mounts.html)

**The first test should be a short section of one side with two captured feet
and a removable post.** Keep the two profiles already on each side of the
6 L machine. Use broad pads with stiff backing where there is room. Give
the post a fitted metal shoulder so a jam can transfer shear without
depending on friction. Keep the moving rod and the high-load links metal.
This is a design study. No part, order or operating limit has changed.

## The load path explains the tower comparison

An 11.1 kg bottle including glass weighs 109 N. Put it over the center of a
simple tower with a rigid top, supported by two 369 × 88 × 6.35 mm cast
acrylic strips. Each wall carries 54.4 N directly down its length, only
0.097 MPa. For a straight pin-ended strip, the Euler load is π²EI/L² with
I = width × thickness³ / 12. At E = 3.2 GPa the result is **436 N per wall**,
eight times its share of the bottle. With 1/16 inch walls that drops to
6.8 N. An actual tower can also have return walls or braces that shorten
the length free to bow. A tie counts only if it restrains the buckling mode.

In the pourer the bottle rotates about its mouth. The linkage must supply
a moment. Internal forces can be large and oppose each other while the
net support force stays small. In the saved model, moving hardware plus
bottle weighs 156.5 N. The three ground reactions sum to that weight in
the 360 gravity positions. The crank-pin moment agrees with the applied
torque within 0.11 N·m, including a small difference from crank weight.

| What happens | Crank angle | Torque magnitude | Perpendicular distance to rod line | Rod load |
|---|---:|---:|---:|---:|
| Normal pour | 70° | 33.45 N·m | 92.0 mm | 363 N compression |
| Same pose, jammed | 70° | 63.7 N·m | 92.0 mm | 692 N compression |
| Jam near one reversal | 13° | 63.7 N·m | 37.8 mm | 1,680 N compression |
| Jam near the other reversal | 312° | 63.7 N·m | 33.9 mm | 1,874 N tension |

Force is approximately torque divided by that perpendicular distance in
meters. The assumed cap follows from the 3.808 N·m input clutch maximum,
30× reduction and 0.558 moving efficiency. These examples use the original
crank sense. Reversing torque gives about 1,882 N compression at 312°.
Each jam sweep covers 240 positions outside the ±30° windows around
reversals. These samples cannot bound forces inside those windows.

**A concrete buckling case** is the connecting rod if cut in acrylic.
It is 336.2 mm between pins and only 26 mm wide. Even at 12.7 mm
thickness the short-term Euler load is about 1,240 N. It can carry
the modeled 410 N peak operating compression in that idealization, yet
buckle under a 1,680 N jam. The 1,874 N tensile case loads the pin holes
and cannot cause this compression mode. On a different two-cheek rod
the earlier 1.64 forward jam factor assumes rigid cross-ties. In a
sensitivity calculation, 0.14 mm of free movement per screw at 14 mm
spacing reduces it to 1.29, just below the 1.30 target.

A **front-saddle obstruction** is a separate mechanism hazard. At 312°,
a restraint only 73 mm from the mouth can react about 257 N·m as 3.53 kN.
The upper pivot then sees about 6.04 kN in the planar model. This overload
is already present on the aluminum design. Guard the sweep. Never reproduce
a blockage by hand on a loaded machine.

## Two printed feet on a standoff

The original strip calculation put a rotational spring at a point and
let that point engage all 88 mm of sheet width. The recheck lets the
sheet bend locally across its width and the printed feet deform. It uses
a 3D solid mesh with eight-node bricks and condensed quadratic displacement
modes, a quarter model by symmetry, 369 mm simple span, 18 mm overhangs,
two 6.35 mm sheets on 32 mm centers and five stations. A 10 N line load
acts across the upper sheet at midspan. Displacements are load-weighted
averages. This is a sideways bending test, with no simultaneous axial load.

| Joint over the 25.65 mm clear gap | Deflection at 10 N | Stiffness relative to the small post |
|---|---:|---:|
| Two uncoupled sheets sharing the force equally | 0.865 mm | 0.11× |
| 12 × 12 mm aluminum post | 0.091 mm | 1.00× |
| Same section metal core with a 36 × 36 × 6 mm printed foot at each end | 0.063 mm | 1.45× |
| Solid 36 × 36 mm printed spacer filling the gap | 0.046 mm | 1.98× |

These are the 3 mm mesh settings in the illustrations. Reducing the mesh
setting to 2 mm gives 0.093, 0.064 and 0.046 mm for the three connections.
The single-sheet result of 1.730 mm is within 1% of 1.742 mm from
PL³/(48EI). The uncoupled sheets give exactly half the single-sheet
deflection. Point pressures at pad edges are mesh-sensitive. Do not use
them to specify tightening torque.

The print is an assumed isotropic 1.5 GPa solid. At 0.5 and 3 GPa the
two-foot result is 0.080 and 0.056 mm. The metal core is perfectly attached
to the pads. Springs over the full footprint represent a closed, preloaded
face. Each interface has the same total sliding stiffness of 20.3 kN/mm
and a normal stiffness per area of 5,000 N/mm³. Holding the sliding
stiffness **per area** equal instead changes the small-post deflection
to 0.125 mm with the printed feet still at 0.063 mm. With only 0.20 kN/mm
total sliding stiffness on each, the comparison becomes 0.350 versus
0.333 mm, a gain of just 5%. There are no fastener holes, frictional
breakaway, layer lines or contact opening in this local stiffness model.

## Why the face and the shoulder have different jobs

The illustrated pressure comparison holds the clamp at 3 kN and bending
moment at 4.4 N·m. For concentric circular contact with outer diameter D
and bore d, area A = π(D² − d²)/4 and section modulus Z = π(D⁴ − d⁴)/(32D).
As long as the low side stays in contact, pressure extremes are F/A ± M/Z.

* A 12.7 mm end with a 6.6 mm opening has only 92 mm² of face. The ideal
  peak is **56 MPa**. Under the project's 5 MPa sustained face limit it
  could only retain 462 N of centered clamp before any bending.
* A supported 50 mm pad with a 12.9 mm opening has 1,833 mm². Peak
  pressure is about **2.0 MPa**. A thin print alone can cup under a
  narrow post. A plate-on-elastic-foundation estimate for a 50 × 10 mm
  printed disk at 1.6 GPa gives about 4.4 times the ideal peak from
  clamping alone. Test a stiff spreader behind the print on both faces.
* The face limit screens creep, indentation and preload loss. It is
  distinct from tensile fracture strength. A disc spring can help retain
  clamp. A metal compression stop bypassing all pad preload would remove
  the friction and rotational restraint assumed here. Separate the
  fitted shear shoulder from control of the pad preload.

## Anchoring the two plates already on each side

The original inner plate hangs on posts. The outer profile has two feet.
The base trials add a captured shoe at each of the lower inner post
positions E1 and E2, 60 mm apart, or extend the inner sheet to the front
foot and use two supports 280 mm apart. Each new shoe is modeled with
2,000 N/mm translation stiffness in the plate plane, resisting both
upward and downward forces. Post ends have 400 N·m/rad rotational
stiffness in this comparison. All three rows use **15 mm stock and a
40 mm wide inner member just below the lower pivot**.

| Supports | Elastic sway | Sway with old base play | Forward jam buckling factor | Peak gross jam stress |
|---|---:|---:|---:|---:|
| Original outer feet only | 1.40 mm | 4.03 mm | 1.70 | 14.5 MPa |
| Add two inner shoes at 60 mm | 0.88 mm | 3.51 mm | 2.55 | 18.2 MPa |
| Extend inner profile to 280 mm span | 0.61 mm | 3.24 mm | 3.41 | 22.9 MPa |

The wider layout brings stress at the D2 connection above the 20.77 MPa
nominal jam target. The extension also reaches the decanter locator.
Start with the shorter shoe. The 2.63 mm of old base rocking added to
every row is a comparison assumption. Only the elastic change is solved.
The 5 mm sway limit concerns usability. Crossing it does not mean fracture.

This first-order side model uses both plate center planes, the original
71.45 mm gap, a rectangular torsion correction and the drawn load heights.
It includes approximate sheet weights and a 3.45 kg gearbox with center
65 mm outside the original linkage-side face. It checks all 360 gravity
and 240 jam positions per crank sense. Splitting each beam into four
elements instead of two changes the 60 mm case by less than 0.01 mm sway
and 0.01 in buckling factor. Reducing sheet stiffness to 37.5% gives
4.31 mm total sway and a 1.32 forward jam buckling factor. This combines
a soft sheet with a transient jam as a sensitivity. It does not predict
an aged machine's dynamic behavior.

**The load that a loose foot misses** is uplift. In the 60 mm layout,
the same forward jam pushes down 423 N at E1 and pulls up 544 N at E2.
The horizontal reactions at that instant are 353 and 338 N in the same
direction. At a 30.5 mm height above the board those forces add to the
tipping moment. Two assumed anchor lines 80 mm apart see about 686 N
peak uplift in forward operation and 693 N in reverse. Reducing horizontal
restraint to zero brings forward uplift down to 284 N but lets the foot
travel 3.53 mm along the board. With softer post ends at 100 N·m/rad the
restrained case reaches 916 N. Sweeping the vertical stiffness from 200
to 20,000 N/mm at fixed horizontal restraint gives 451 to 1,133 N of
peak anchor uplift. The foot and board must be tested together. These
figures are estimates before joint slip or plate damage.

For scale, a two-cheek printed bracket with 36 mm wide, 10 mm thick ears
and a 16 mm sleeve would see about 2 MPa average projected bearing at the
640 N peak resultant if both ears share it. At 417 N horizontal force the
nominal bending stress at a 30.5 mm high root would be 2.95 MPa before
holes and fillets. A solid cantilever plus shear estimate gives 1.9–5.8
kN/mm at 0.5–1.5 GPa print modulus. This excludes the board, bolt play
and pull-through. A simply supported 40 mm wide strip of 9 mm plywood
at 6.8 GPa gives 1.55 kN/mm over 80 mm and only 0.10 kN/mm over 200 mm.
The actual base is a plate with different supports. Test it with
through-bolts and a removable backing strip, including the actual span.

## What to prototype and what could still fail

A separate model combines the 60 mm support layout with differentiated
post ends. It assumes 50 mm backed faces at both lower pivot seats and
the outside upper pivot, 36 mm faces at the three lower cross-posts,
and a nearly free-turning, fitted inner upper pivot. The upper tie
passes only 14.45 mm from that pivot axis. A large washer cannot fit.
The lower pivot needs a wider circular land for a 50 mm face. The 40 mm
member alone does not provide this. At D2 the outer profile gives just
20 mm radial clearance, hence the smaller pad.

For a contact sensitivity the large and small seats use 10,000 and
3,000 N·m/rad, with assumed nominal clamps of 4 and 2.3 kN. Contact is
checked at the face, moving the moment from the center of the sheet
through half its thickness. The low clamp includes 15% scatter, 5% loss
and axial separation load. The high value includes scatter and axial
compression. At 15 mm the side model gives 3.37 mm sway and 2.78 forward
jam buckling factor. Peak sustained pressure is 3.54 MPa. Yet with
μ = 0.2, one lower pivot seat sees **1.11 kN of shear** against only
about **0.64 kN** of friction. The model needs a positive shear path.
It assumes the sleeve engages without significant travel. The same
calculation on measured 12.7 mm stock gives 3.67 mm sway, 1.91 jam
buckling factor and 4.69 / 19.31 MPa peak gross stress. This makes a
half-inch offcut worth testing alongside the 15 mm one. The margin is
small enough that actual thickness matters. The actual
joint can slide before engagement or lose contact after load shifts.

The nominal results exclude local stresses at holes, short deep-beam
effects, opening after slip, detailed clamp stacks and impact. The earlier
6.02 MPa gearbox estimate deducts one shaft hole from each intersecting
strip at a point-loaded node. It cannot resolve the shared boss and four
stud positions. It is a reason to test that node. It cannot predict a crack.

**Bench order.** Compare a bare spacer and backed print on the same
unloaded beam fixture. Measure actual deflection, sliding and rotation.
Then test one captured foot pair on the actual board with a dummy load.
Measure uplift and retained preload at assembly, after 24 hours, after a
week under sustained load and after disassembly. Reject growing play, dents
or crazing. Check the gearbox boss and full sweep with a protected fixture
before any loaded pour. Keep the front saddle inaccessible during motion.
