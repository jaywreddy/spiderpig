# Acrylic for the 6 L fixed-mouth pourer

**Design study, 13 December 2026.** Start with the [interactive load and
joint illustrations](cradle-weak-spots.html) and [the joint and base
recheck](CRADLE-FEET.md). A pair of acrylic walls can make a stiff beam.
The first experiment now uses the existing two profiles on each side,
with a captured foot under the smaller plate, more material below the
lower pivot and wide, backed contact pads where they fit. Test the feet
and the actual post joints before adding a third wall. Keep the aluminum
links and check the drive mount separately. No acrylic variant has been
cleared for a loaded pour. Aluminum retains the advantage for cost and packing.

* **Thicker stock is available.** Cast acrylic is sold to at least 1½ inches.
  At 1/16 inch the modeled stand buckles under the ordinary gravity case.
  At ¾ inch, widening around just the lower pivot gives more local benefit
  than increasing the entire inner plate to an inch.
* **Post locations matter.** Three spacers across the existing linkage gap
  cut sway only from 6.34 to 6.26 mm on 9.52 mm acrylic. Adding a post
  halfway along a long compressed member of a double wall can prevent a
  local buckling mode even when sway changes very little.
* **The [extra wall](#a-second-wall-inside-the-frame) is a separate option.**
  At a 15 mm clear gap and three enlarged rim seats the side model predicts
  2.96 mm sway. The shared drive boss remains unresolved by a beam model.
  That extra-wall trial adds about 5.5 kg and 50.5 mm of loose sheet stack.

The [supplier study](CRADLE-STUDY.md) covers the current aluminum order and
the obstruction problem. **A stop at the front saddle is still dangerous.**
On the original crank a front obstruction reaches 3,527 N and a minimum
safety factor of 0.20. An ideal 1,000 N rod limit still leaves 2,518 N and
0.36. Exclude access to the swept region and verify obstructions on a protected
fixture before loaded use. None of the regular jam results below clears this case.

## What the numbers mean

* The load case is the original 6 L bottle, 11.1 kg full, on the drawn mechanism
  with the original metal links. The study holds geometry and moving masses
  fixed. It samples 360 crank positions under gravity. A regular jam applies the
  63.7 N·m clutch limit against a resisting couple at 240 of those positions,
  outside the two ±30° toggle regions. Near alignment the rod force can grow
  far beyond the roughly 1,875 N at the edge of this range. The default
  runs use the original crank sense. The inboard trial also checks the
  other sense. These are static cases.
* A safety factor of 1.00 sustained and 1.30 in a regular jam are the study
  thresholds. The project's acrylic stress limits are 5 and 27 MPa. Contact
  pressure in a bore has working ceilings of 7.41 MPa (40 × 5/27) and
  30.77 MPa (40/1.30) from the [material assumptions](../../spiderpig/hardware/sheet_catalog.py).
  The 5 MPa sustained face-pressure criterion screens creep under a clamp.
  Creep, a loose bore, contact peaks, thermal movement,
  impact and environmental cracking require separate evidence.
* Sway is limited to 5 mm under a 20 N side push shared between the two sides.
  At the upper pivot O1, 2.63 mm comes from the feet rocking in the cleats.
  At the lower pivot O2 the figure is 1.39 mm. Stiffer sheets cannot remove
  that play. On the 19.05 mm trial, only 0.46 mm of the 3.09 mm at O1 is
  elastic flex. A factor below one against buckling invalidates any apparent
  linear stress margin in that case.
* Each existing side has **one large outer plate and one smaller inner
  plate**, separated by 71.45 mm between faces. Two pivots and three columns
  join them. The links travel inside this gap. Diagonals across that gap,
  adding a second skin to each profile, and thickening each profile are
  three different changes.

## How thick would one sheet have to be?

Run `mise run cradle-study -- --acrylic` for the full thickness sweep.
These are **actual** thicknesses. The frame solver couples plate bending,
post loading and geometric stiffness. Its plate column uses the strip roots
at junctions. The last column rechecks one vulnerable section through a
16 mm bore. Each pair is sustained / regular jam. Use the [actual outline
calculation](#what-the-actual-outline-changes) for in-plane tension near
the pivots. The last column illustrates how a beam approximation changes
when a hole is deducted. It cannot establish that the plate breaks.

| Thickness | Regular jam buckling factor | Total sway, mm | Plate factors in the frame model | O2 net strip sensitivity |
|---|---:|---:|---:|---:|
| 1/16 in · 1.5875 mm | <0.01 | unstable | — | — |
| 1/8 in · 3.175 mm | 0.03 | unstable | — | — |
| 1/4 in · 6.35 mm | 0.23 | 13.50 | 0.20 / — | — |
| 3/8 in · 9.525 mm | 0.77 | 5.91 | 0.41 / — | — |
| 1/2 in · 12.7 mm | 1.77 | 4.05 | 0.69 / 0.92 | 0.39 / 0.50 |
| 18 mm | 4.69 | 3.17 | 0.96 / 1.30 | 0.54 / 0.70 |
| 3/4 in · 19.05 mm | 5.46 | 3.09 | 1.02 / 1.37 | 0.57 / 0.74 |
| 24 mm | 9.93 | 2.88 | 1.27 / 1.71 | 0.71 / 0.93 |
| 1 in · 25.4 mm | 11.43 | 2.85 | 1.34 / 1.80 | 0.75 / 0.98 |
| 1½ in · 38.1 mm | 30.03 | 2.71 | 1.96 / 2.65 | 1.13 / 1.35 |

Even under ordinary gravity, 1/16 and 1/8 inch reach only 0.08 and 0.63
against side buckling. On the 24 mm members the thin-strip approximation
overstates torsional stiffness by about 1.5× at 12.7 mm and 2× at 19.05 mm.
The independent beam model with rectangular torsion and different joint
assumptions gives 4.43–4.72 and 3.25–3.31 mm sway respectively. Treat the
thick rows as trends. A high number here leaves the joint, retention,
hole quality and clearances unresolved.

### Why the ¾-inch result changes

The 50.9 mm inner strip from O2 to D1 and its neighbors overlap. The frame
idealization treats them as separate beams. At a junction it checks where a
strip leaves the other members, with its full width there. For the trial
sheets the governing section measured 50.9 mm from D1 lands at O2 itself.
A 16 mm hole in an isolated 24 mm strip leaves **4 mm of material per side**.
The adjacent 26 mm strip from O1 to D1 runs about 11.2 mm from the bore
center. Together they make a section about 36 mm wide, with an off-center
bore and load from both members. The isolated strip provides neither
an upper nor a lower bound on the stress in that joint.

At 19.05 mm the sustained load there is 402 N axial, 6.91 N·m in-plane
bending, 0.36 N·m out of plane and 0.45 N·m twist. The gross stress is
4.91 MPa. With the same actions and the hole deducted it becomes 8.75 MPa.
At the regular jam these are 19.71 and 36.40 MPa. The calculation uses the
project's combined section check. The area is (w − d)t and the in-plane
section modulus is t(w³ − d³)/(6w). Holding these actions constant and
widening just this section to 36 mm drops the stresses to 3.19 and 13.39 MPa.
These nominal estimates omit the local stress concentration. They reuse
the poses that govern the gross section, so the net factors may be optimistic
if another angle governs. Centered widening also changes the load distribution.

An independent trial of wider beams changed just the inner O2–D1 to 48 mm,
both O1–O2 to 40 mm and the outer front leg to 60 mm with 20 mm bores.
At 15 mm stock the frame model gave 1.33 / 1.78 and 3.40 mm sway. **That
shape collides.** Sampling the four tie rods and the rear brace at 7,200
angles puts the surface of Tf2 only 14.45 mm from O1 at crank 343.2°.
A 20 mm radius centered on O1 intrudes by 5.55 mm before any running
clearance. The tie surface nearest O2 is 68.58 mm away. Keep the narrow
nose at O1 and try flaring below it or put the load into a metal seat.
No symmetric widening at O1 has been assumed to fit.

### What the actual outline changes

The more useful local calculation meshes the inner plate drawing as one
solid outline with five 16 mm bores. Six-node triangles in plane stress
model in-plane loading by the five posts. A smooth radial pressure over a
chosen contact arc at each bore reproduces the post force. Three constraints
remove rigid motion and carry at most 5.2 N of residual force per component.
The test of a circular hole in a wide plate gave a concentration factor
of 2.98–3.02 against the analytic 3. The original peak jam stress changed
by less than 0.6% between 1 and 0.25 mm elements near the bore.

**O2 is the best place to add material.** Its 16 mm bore leaves 4.8 mm
of acrylic to the nearest edge. The opposite side has 16.2 mm. The table
gives maximum principal tension within 30 mm of O2, across sustained and
regular jam poses. The half-angle describes the assumed contact on each
side of the load direction. Smaller arcs represent less conforming contact.

| Actual thickness | Outline near O2 | Contact half-angle | Sustained / jam peak, MPa |
|---|---|---:|---:|
| 19.05 mm | Original | 90° | 5.7 / 32.6 |
| 19.05 mm | Original | 45° | 6.0 / 39.7 |
| 25.4 mm | Original | 90° | 4.4 / 25.4 |
| 25.4 mm | Original | 45° | 4.6 / 30.6 |
| 19.05 mm | 20 mm edge radius at O2 | 90° | 3.0 / 11.1 |
| 19.05 mm | 24 mm edge radius at O2 | 90° | 2.5 / 9.2 |

![Original and widened lower pivot under the same jam loads](cradle-pivot-stress.png)

The 24 mm trial tapers back into the existing outline over about 60 mm
with 3 mm transition fillets. O1 stays unchanged. Over all 360 sustained
and 240 jam positions with 90° contact, the **whole plate** peaks fall
from 5.88 / 32.64 to 4.27 / 15.90 MPa. Peak stress moves into the bar,
about 60 mm from O2. The change adds about 1,201 mm², or **27 g per
19.05 mm plate**. A variant widening O1 too used every last millimeter
of clearance at Tf2.

The plane-stress peaks already include the concentration at the hole.
The 27 MPa nominal jam allowance already divides a 70 MPa material strength
by about 2.6 for that effect. Comparing those two numbers directly counts
the notch twice. At 19.05 mm the unmodified peak under sustained load is
above 5 MPa if that limit applies at a wet, machined edge. The exact limit
for crazing there is unknown. Neither the peak field nor the strip check
accounts for friction, tilted contact through the thickness or crack growth.
The local calculation holds the post forces fixed when the outline changes.

## Where the standoffs earn their keep

A double sheet's ideal bending stiffness relative to one sheet is
2 + 6(s/t)², where s is center spacing and t is each thickness. That
requires the skins to carry opposing axial forces. If the ends of straight
posts can rotate freely, one skin can slide along the other. Doubling the
material then gives about twice the original stiffness. A diagonal can carry
the shear that stops this sliding. A single thicker member still helps
when the load bends the plate in its own plane.

Run `mise run cradle-skins` to compare five joint types on a simply supported
369 × 88 mm strip with a midspan load normal to the sheet. The example uses
two ¼-inch skins, 32 mm center spacing and four equal bays with 8 mm aluminum
connectors. There is one diagonal per bay in the truss models. An X across
every bay is a separate experiment below.

| Connection | Deflection, µm per N | Stiffness relative to one skin |
|---|---:|---:|
| One skin | 174.2 | 1.0× |
| Pin-ended posts | 87.09 | 2.0× |
| Posts with compliant end rotation | 11.24 | 15.5× |
| Posts with rigid end rotation | 7.48 | 23.3× |
| Diagonals with compliant seats | 2.52 | 69.0× |
| Diagonals with ideal seats | 1.53 | 113.7× |
| Fully composite section, analytic reference | 1.13 | 154.4× |

The compliant diagonal model needs up to 1.53 N of axial force in a
diagonal for every 1 N applied across the strip. The straight compliant
post needs up to 1.21 N of shear and 19.4 N·mm of end moment per newton.
The straight post model assumes that the contact face stays seated under
preload. Each 8 mm connector engages all 88 mm of strip width in the model.
Local plate flex could reduce the gains for thin sheet. The strip has no
simultaneous axial compression, gearbox moment or twist. These large
stiffness ratios apply only to the strip.

### More posts or diagonals across the existing moving gap

In a separate 3D frame calculation, both existing profiles use acrylic.
The inner plate hangs from the five posts. It has no foot to transfer
axial force to the base. The table compares changes within that same model
at 9.52 mm thickness, with rigid post ends unless indicated. The diagonal
seats have 20 kN/mm stiffness and no initial play.

| Change | Sway, mm | Jam buckling factor | Gross sustained plate factor |
|---|---:|---:|---:|
| Existing five posts | 6.34 | 0.68 | 0.64 |
| Three extra straight spacers | 6.26 | 0.69 | 0.62 |
| Three diagonals low in the stand | 5.11 | 1.00 | 0.47 |
| Same diagonals, post ends at 400 N·m/rad | 5.41 | 0.87 | — |
| Same diagonals, half acrylic modulus and rigid post ends | 7.37 | 0.52 | — |
| Restrain the inner plate in its plane at E1 and E2, no diagonals | 3.92 | 1.57 | 0.55 |

Bracing near the base loads the outer sheet at the attachments. At 12.7 mm,
three lower diagonals reduce sway from 4.32 to 3.82 mm and raise the jam
buckling factor from 1.48 to 2.08. The sustained gross plate factor **falls
from 1.11 to 0.85**. The estimated movement that engages a brace during
the sway test is only 0.03–0.19 mm. Normal clearance in a bolt hole can
consume it. The moving links restrict straight ties in the upper mast,
where the sway deformation is greatest. A finer motion study locates one
small opening at (−368, 186) mm with only 9.9 mm of free radius, insufficient
for the larger attachments studied here.

Even the aluminum calculation depends on end restraint. Releasing end
rotation in this model raises sway from 3.97 to 5.39 mm and drops the
jam buckling factor from 1.89 to 0.81. Measure the post joints as part
of a prototype test.

### A full-side experiment with paired sheets

A separate model puts two copies of **each** outline on each side, keeping
the existing moving gap. Five through-post lines connect all four sheets.
Shorter posts join the pairs at the other nodes. In the model both outer
skins seat in cleats and one end of each rail can slide along the base.
The gearbox bridge is ideal. It resolves the rod load F at height h from
the near skin into F(1 + h/s) at that skin and −Fh/s at the other, and splits
the crank torque evenly. At 35 mm centers with 12 mm sheets, h is 47.65 mm.
A 1,875 N reaction then means about **4.43 kN at one face and 2.55 kN
opposing it** at the other. A real metal carrier must distribute both
reactions. The model bypasses its attachment holes.

* With 6.35 mm skins at 50 mm centers, straight connectors give 4.70 mm
  sway. Adding an ideal X in all 17 member bays gives 2.75 mm. The largest
  diagonal force in a regular jam is about 714 N. A pinned-end check of
  individual compressed strips still gives only 0.30 against jam buckling
  for the braced version. Those first-order results serve to compare the
  side-push stiffness. They do not establish stability under a jam. An X
  in every bay would mean 34 rods per side before adding end hardware.
* With 9.525 mm skins at 50 mm centers and straight connectors, adding
  **one midpoint post between the outer skins** on the 369 mm strip from
  the lower pivot to the gearbox raises the assembled regular jam
  buckling factor from 1.66 to 2.60. Sway barely moves, 3.33 to 3.32 mm.
  The post interrupts a buckling mode that the side push barely excites.
  A more conservative pinned-end check of the individual strips changes
  from 0.62 to 1.35. The latter has little room for undersize stock.
* At 11 mm actual thickness, 40 mm centers and the same midpoint support,
  sway is 3.13 mm. Reducing maximum element length from 160 to 90 mm
  gives 3.66 and 3.65 against assembled jam buckling. Simulated peak
  bearing pressures are 4.72 / 19.44 MPa. Setting both acrylic moduli to
  37.5% raises sway to 3.88 mm and lowers the coarse mesh buckling factor
  to 1.45. This soft-material scenario is a sensitivity test. A jam itself
  is transient.

Duplicating **both** profiles is costly in space. Two 11 mm sheets on 40 mm
centers occupy 51 mm, adding 46.25 mm per profile, 92.5 mm per side. The
inner copy would enter the decanter space if the linkage stayed in place.
The outer copy would reach into the gearbox. Moving the sides apart also
lengthens the cross-bay ties and changes loads. The model gives the mount
its ideal load sharing without solving those packaging problems.

### Why fixing only the screws is insufficient

The existing M6 head produces about 113 MPa of preload pressure against a
5 MPa sustained face limit. Route tightening force through metal compression
stops. A sleeve that carries preload can still rock in the acrylic. For
a circular seat carrying lateral shear V and bending moment M, the projected
pressure at either thickness extreme is the vector combination of V/(dt)
and ±6M/(dt²), with d the bearing diameter. The moment must be about the
middle of the contact. Using a moment at the post face without transferring
the shear can miss much of the loading.

The independent side model uses one beam per post with axial and bending
stiffness, transverse seat springs of stiffness αEt and rotational springs
of stiffness αEt³/12 at each interface. α is a parameter, not a measured
material property. It samples simultaneous forces at each end of the seat.
For **one 16 mm sleeve in a single sheet**, returning to the original four
profiles, the worst pressures in MPa are as follows.

| Measured thickness | α = 1, sustained / jam | α = 100, sustained / jam | Working ceilings |
|---|---:|---:|---:|
| 12.7 mm | 15.04 / 56.66 | 20.88 / 78.03 | 7.41 / 30.77 |
| 19.05 mm | 8.65 / 33.35 | 10.96 / 42.50 | 7.41 / 30.77 |
| 25.4 mm | 5.81 / 22.75 | 6.77 / 26.69 | 7.41 / 30.77 |

A more flexible seat can lower peak pressure while increasing movement and
bending in the shaft. At 25.4 mm and α = 0.1, the model gives 2.65° relative
rotation in a jam. Do not claim pressure relief by assuming a loose seat.
The study command gives a separate envelope with the original post fixity.
It adds Vt/2 to the magnitude of the moment reported at the face, using
separate maxima per post end. The diameter estimate at 12.7 mm becomes
29.78 / 33.49 mm. It assumes a fitted bore, without tear-out or local
contact peaks. Even the sustained diameter exceeds the 24 mm strip width.

**A different joint for accessible locations** uses flanges on both faces
of one sheet to carry bending and a 12.9 mm bore for shear. With a 40 mm
flange and a disc spring set to 3 kN ±15%, the contact model gives peak
face pressures of 3.9–4.1 MPa sustained and 6.7–7.9 MPa jammed for 12–25 mm
stock. It assumes the original load envelope, friction of 0.2 and thick
flanges, roughly 9.5 mm in 5052. A thin washer flexes too much. The roughly
50 mm boss conflicts with Tf2 at the inner O1. This separate coupon would
rely on retained clamp force through acrylic. The paired-outer experiment
below instead routes preload through metal.

### Scope of the additional calculations

The independent runs use 3D beam elements with six degrees of freedom per
sheet node, a rectangular torsion correction, the existing pivot loads,
an approximate frame self-weight and two directions of post bending.
The aluminum check gives 4.01 mm sway against the project's 3.89 mm.
Local stress predictions disagree more. At the inner O2–D1 junction in
19.05 mm acrylic, one independent gross-section calculation gives 3.03 MPa
sustained against the original 4.91 MPa. Different end restraints, treatment
of the in-plane members and overlapping strips make these figures sensitive
to model choice. A 1.6× increase in the paired design's 2.11 MPa would leave
about 1.5 sustained margin. That is a sensitivity check only.
The assembled buckling runs use initial axial forces in the plate strips
and posts, solve the geometric stiffness eigenproblem per pose and include
second-order displacement where stable. The X and sleeve comparisons are
first order. All use idealized beam junctions. Neither the post-end spring
law nor the applied gear bridge loads have bench validation. Clearance,
slack, screw preload, local contact, the carrier and the strength of
individual fasteners are outside this global model.

## A smaller experiment that keeps the bottle bay clear

![Paired outer plates, midpoint supports and mechanical interferences](cradle-acrylic.svg)

Keep the existing 4.75 mm aluminum inner plate. Duplicate only the large
outer profile, using **two measured 12 mm cast acrylic sheets, 35 mm between
center planes and 23 mm clear**. This puts acrylic in roughly 81% of the
original four profiles by projected material area. Use straight standoffs
at the outer nodes and halfway along both long members from O1 and O2
to the gearbox. Carry the gearbox on a removable metal bridge across
the pair and fit metal sleeves so fasteners clamp metal to metal. This
is a test configuration. It still needs a new drive mount, feet and
clearance around the pivot holes.

The independent 3D model uses the same geometry as the paired study except
for this one-sided change. It uses 16 mm seats in the acrylic and a stiff
connection on the aluminum side. The numbers below use α = 1. The contact
column covers the straight posts. The bridge bolt group is checked separately.

| Outer pair, 35 mm centers | Sway, mm | Assembled jam buckling factor | Acrylic net stress, MPa | Post bearing, MPa | Inner metal jam stress, MPa |
|---|---:|---:|---:|---:|---:|
| 2 × 9.525 mm | 3.19 | 3.59 | 2.45 / 11.72 | 4.29 / 17.26 | 116.8 |
| 2 × 12 mm | 3.01 | 5.11 | 2.11 / 9.09 | 3.76 / 14.99 | 120.5 |
| 2 × 12 mm at 37.5% E and G | 3.39 | 2.75 | 1.80 / 8.74 | 3.23 / 13.02 | 126.0 |

The net checks use the strip actions at nodes with connections, excluding
the drive and the feet, with a 6.8 mm assumed screw hole in the metal.
Refining the 12 mm baseline from 145 to 95 mm maximum element length
changes the jam buckling factor from 5.11 to 5.08. Peak inner jam stress
stays at 120.5 MPa. Refining the model leaves the joint assumptions intact.
At the 159 MPa aluminum floor the last two inner results imply **1.32 and
1.26** against the 1.30 requirement. The second case intentionally combines
a low effective modulus with an instantaneous jam to expose sensitivity to
load redistribution. It is not a prediction of aged dynamic performance.
Changing stiffness alone cannot resolve the remaining uncertainty.

A first-order check across α = 0.1, 1, 10 and 100 put 9 mm sheet at a
pinned-strip jam factor of 0.68 for soft seats and 33.55 MPa post bearing
for very stiff seats. With 12 mm those extremes were 1.59 and 25.94 MPa.
At 10.8 mm, 10% below 12 mm, the soft-seat factor is about 1.18. The 12 mm
dimension is a measured trial condition. It cannot be guaranteed by a
nominal half-inch order.

The second-order model also shows how much the connection matters. At
12 mm, α = 0.1, 1 and 100 give jam buckling factors of 3.18, 5.11 and 6.83.
Corresponding peak jam pressures at the posts are 10.02, 14.99 and 25.55 MPa.
The metal inner plate reaches 125.0, 120.5 and 115.0 MPa respectively. **Soft
seats push the metal above the 122.3 MPa target** even though the acrylic
appears comfortable. The model retains the original post stiffness and
assumes a separate 16 mm bearing surface.

With free thermal expansion coefficients assumed at 70 and 23.6 µm/m·K,
acrylic and aluminum would differ by 0.21 mm across 454 mm per 10 K. At
α = 1, imposing ±10 K differential expansion in plane gives peak sustained
post pressures of 3.60–3.92 MPa and inner metal jam stresses of 119.8–121.2
MPa. The feet can slide along one base direction. This excludes thermal
gradients, through-thickness clamp changes, sticking and local contact.

Widening only the 50.9 mm O2–D1 member on the **metal inner plate** from
24 to 36 mm leaves the top of the mast alone. In the three joint cases
above it lowers the highest jam stress in that plate to 85.9–90.0 MPa.
The governing member changes to O1–O2. This is a beam sensitivity with
fixed weight, separate from the local acrylic modification above. With
the wider metal member and α = 1 the model of a **front obstruction** still
predicts about 87 MPa in acrylic and 487 MPa in aluminum. Both are beyond
the valid elastic range. At α = 0.1 it predicts buckling before the full
obstruction load. A guarded sweep remains essential.

### How to test the bridge assumption

The current gearbox has four M8 studs on an 85 mm pitch circle. Resolve the
two-skin reaction at the nearer plate into the loaded stud group's centroid,
including the eccentricity when a stud is out of contact. Assume equal stiffness
of the engaged shoulders and a rigid bridge. Split the shear equally and apply
the remaining torque tangentially in proportion to radius from that centroid.
Checking all subsets at each pose gives the following peak projected pressures
for 12.7 mm diameter shoulders. This idealization omits pry, clamp friction,
bore clearance and edge failure.

| Shoulders engaged | 9 mm acrylic, MPa | 12 mm acrylic, MPa |
|---|---:|---:|
| Four | 2.94 / 11.06 | 2.24 / 8.43 |
| Three | 4.42 / 18.04 | 3.36 / 13.75 |
| Worst pair | 8.90 / 34.57 | 6.77 / 26.35 |

One freely bearing pin cannot react a general torque by itself. Check
engagement and slip physically. A larger hole also cuts away more material
and can interfere with the central opening. None of these rows checks the
carrier's bending, the drive shaft or the pressure under a clamping nut.

## A second wall inside the frame

![Relieved wall and the three posts around the crank](cradle-inboard.svg)

The packaging alternative puts a second copy of the large profile partly
inside the original 71.45 mm linkage gap. The original inner plate stays
metal, with the local 36 mm O2–D1 change above. The bottle bay remains
260 mm wide. The first outer wall keeps its linkage-side face where it
is today and grows outward. The second sits **30 mm inward, center to
center**. With two 15 mm walls that leaves 15 mm between them and a
45 mm overall section. These dimensions are a test case.

### Where it fits

* A sweep of 2,880 poses at the original dimensions found about 35.5 mm
  of depth available for the second wall on the drive side outside the
  crank. The proposed wall ends at 30 mm. Allowing 3 mm for the motion
  study leaves about 2.5 mm before accounting for flex, proud fasteners
  and manufacturing error. The opposite side has about 44.8 mm of depth.
* The crank needs a relief in the second wall. Removing a circle of radius
  111.3 mm at O (108.3 mm swept plus 3 mm) leaves a connected profile of
  about 1,065 cm². The three proposed post centers lie 135 mm from O,
  along the original members toward O1, O2 and the rear foot. In the DXF
  each center has 23.7 mm to the new edge. A 22 mm sleeve leaves **12.7 mm
  of acrylic** to that edge. This checks material in the plane only.
* The forward tie Tf2 has just **1.45 mm** to the top of the inner plate.
  The axial gap to link b6 at that corner is about 2.7 mm on the opposite
  side, assumed symmetric. Total sway under a side push is a different
  displacement. Clearance under load needs relative motion at that corner.
* At 15 mm the outside grows 10.25 mm. Holding the gearbox in place would
  shorten its 22.02 mm risers to 11.77 mm. On the right, moving the foot
  bracket outward leaves just 0.80 mm to the board edge. Moving it with
  18 mm stock would exceed the edge by 2.2 mm. The post screws, new cleat
  for the second wall, original cleat slots, risers and foot brackets
  all need a fresh fit check. No existing screw stack carries over.

### What it carries

The model loads the **first wall alone** at the crank and transfers
force between walls at the three posts around the window and the common
frame nodes. It assumes both walls have feet and uses the original posts'
stiffness. The through-post loads still lie between the second wall and
the metal inner plate. This layout changes the support positions, spacing
and drive interface together. It cannot isolate the effect of spacing alone.

| Actual thickness of each wall | Sway, mm | Jam buckling factor | Gross at drive, MPa | Post bearing, MPa |
|---|---:|---:|---:|---:|
| 9.525 mm | 3.29 | 1.74 | 7.64 / 30.25 | 9.61 / 48.92 |
| 12 mm | 3.10 | 3.75 | 5.25 / 19.91 | 6.84 / 34.35 |
| 15 mm | 2.96 | 5.83 | 3.70 / 13.46 | 4.74 / 23.59 |
| 18 mm | 2.86 | 8.07 | 2.81 / 9.88 | 3.90 / 16.79 |

All four rows use α = 1, 16 mm bearing diameters, original crank direction
and 30 mm centers. The gross calculation at O omits its central shaft
opening and stud holes. At 12 mm, the seat bearing estimate of 34.35 MPa
exceeds the 30.77 MPa jam criterion. The gross figure at the drive alone
cannot establish whether the shared boss would crack.
At 15 mm the joints matter. Very stiff seats (α = 100) raise contact
pressure to 9.35 / 37.73 MPa, above both limits.

Increasing just the three rim seats to **22 mm** gives 6.80 / 27.44 MPa
in that stiff-seat case. This assumes larger projected contact area with
the same post stiffness. It deducts the larger bores from the strip checks.
With α = 1 the 22 mm case gives 3.45 / 17.16 MPa bearing. Refining the
maximum element length from 145 to 95 mm changes assembled jam buckling
from 5.83 to 5.81. At 37.5% sheet modulus it gives 3.30 mm sway and 3.06
against jam buckling. **The front obstruction still fails** in the refined
model. The predicted net stresses exceed material strengths even though
the structure has yet to buckle.

At 15 mm, the reverse crank check gives 7.72 against jam buckling at
α = 1 and a worst projected bearing pressure of 29.18 MPa at α = 100.
It fails the front obstruction too. **Measure both walls.** At 13.5 mm,
10% below target, the α = 100 forward case rises to 7.80 / 31.91 MPa
and exceeds both pressure limits. No trial accounts for a loose fit,
misalignment, the compliance of the added foot or changes in the contact
arc with temperature. The thermal calculation above covers only the
outboard version.

### Why the crank hub needs a separate test

Holding the strip actions fixed and deducting a centered **38 mm** opening
at O, as measured in the outer DXF, changes the 15 mm nominal stress from
3.70 / 13.46 to **6.02 / 22.12 MPa** at α = 1. The project targets with
the jam margin are 5 / 20.77 MPa. At 18 mm the same calculation gives
4.52 / 16.13 MPa. It treats the three strips separately even though they
overlap on the circular boss, and omits the four stud holes. As at O2,
this sensitivity cannot predict the local peak. A local annular metal
reinforcement at the gearbox is worth testing before buying thicker sheet.

Another calculation resolves the 15 mm trial's full load into four seats
on the existing 85 mm stud circle. In either crank sense the offset
moment reaches about 92 N·m. With a rigid hub, equally stiff 16 mm fitted
shoulders and all four engaged, the largest jam shear per seat is 835 N
and axial force 1,036 N. With three engaged those grow to 1,304 and
2,071 N respectively. Two point supports cannot carry a general tipping
moment. The nearest stud center has only 14.3 mm to an edge in the DXF.
A 16 mm shoulder there leaves just **6.3 mm of material**, and even a
26 mm pad has only 1.3 mm to the edge. The force split excludes washer
bending, lift-off and clamp preload. Check splitting and the full boss
with the shaft and stud holes together. Bare screw heads remain unsuitable.

A separate attempt to hang the gearbox entirely from the three rim posts
used three 55 mm wide, 9.525 mm thick aluminum arms with rotation free at
each attachment. At 12 mm sheet and α = 1 the calculation predicts more
than 5° of gearbox tilt even in ordinary use. The supports are too flexible
for that arrangement. The large rotations invalidate precise linear jam
predictions. Retain the central drive support in any further experiment.

## Stock, creep and cost

Clear cast acrylic is sold through 1½ inches and thicker. The
[manufacturer's thickness list](https://www.alro.com/dataPDF/Plastics/TechnicalDataSheets/TDS-PlexG-2021.pdf)
and [Acme](https://www.acmeplastics.com/cut-to-size-clear-acrylic-sheet-cast)
show why the fractional label is insufficient. For instance,
[Canal](https://www.canalplastic.com/products/clear-colorless-acrylic-sheet)
lists ⅜, ½, ¾ and 1 inch as 9, 12, 18.7 and 24 mm. The lower edges of
[ePlastics' cast-sheet ranges](https://www.eplastics.com/blog/thickness-tolerance-plexiglass-acrylic-sheet)
for ¾, 1, 1¼ and 1½ inch are 16.76, 22.56, 29.36 and 34.06 mm. They illustrate
variation across grades and suppliers. Confirm the purchased sheet's own
specification and map thickness at each seat.

The [Perspex design guide, table 1](https://daemenkunststoffen.nl/wp-content/uploads/2021/03/EN_01-2020_PERSPEX_DESIGN_GUIDE_LR.pdf)
gives cast sheet at 20 °C a design modulus of 2.5 GPa at six hours and
1.2 GPa at ten years of continuous loading. The project's short-term value
is 3.2 GPa. Rerunning the solid 12.7 mm frame with E and G scaled together
gives 4.05 mm sway at baseline, 4.43 mm at 2.5 GPa, 5.40 mm at half stiffness
and 6.31 mm at 1.2 GPa. Base play remains fixed. The low-modulus runs show
sensitivity to sustained loads and joint compliance. Scaling all the sway,
including base play, would exaggerate drift. Check wine and cleaning fluid
exposure on loaded, machined material for crazing.

**No cost saving has been demonstrated.** These December 13 comparators use
the original dimensions. No new drawing has an orderable quote.

* The [existing prices](../../spiderpig/data/cradle_quotes.csv) put the two
  aluminum outer pieces at $172.80 and the two inner at $84.04 from
  SendCutSend. FSH's four single acrylic pieces are $473.24 at ⅜ inch or
  $585.42 at ½ inch. Four half-inch outer pieces alone would be $816.20 at
  that original unit rate. The large outline cannot fit Ponoko's listed
  395 mm sheet width even rotated.
* [Plastic Depot](https://plastic-depot.com/product/1-thick-acrylic-clear/)
  public rates imply about $449, $663, $878 and $1,185 for four rectangular
  blanks in ¾, 1, 1¼ and 1½ inch. These numbers assume whole-inch rounding
  of two 516 × 464 mm and two 497 × 239 mm blanks, before machining.
* A 48 × 96 inch sheet at Canal lists for $345 in 9 mm or $475 in 12 mm.
  An ideal 2 × 5 layout of the original outer blanks fits that rectangle.
  Even using all ten, four 12 mm blanks consume **$190 of material**
  before cutting or hardware, already above $172.80. Four 9 mm blanks
  consume $138 and leave only $34.80, with much less tolerance for fit.
  A one-off purchase requires paying for the whole sheet unless the shop
  sells suitable pieces. Grade, edge allowance, annealing, tax, tooling,
  waste, freight and labor need confirmation.
* On the current net outlines at 1.19 g/cm³, the four acrylic plates weigh
  7.08 kg in 19.05 mm or 9.43 kg in 25.4 mm, versus about 3.97 kg in
  aluminum. The 12 mm paired outer concept with metal inner plates is
  about 7.99 kg in sheets alone. Per side it adds 42.25 mm assembled depth
  at the outer plate. Unbolting the pairs removes the gaps for shipping
  but creates more loose hardware. No new packing layout was validated.
* The inboard option with 15 mm walls, one crank relief and the two metal
  inner profiles weighs about **9.43 kg in sheets** before adjusting for new
  holes, the local flare or hardware. The loose stack grows **50.5 mm**
  across both sides. Keeping it assembled adds two air gaps. The current
  516 × 464 mm outer blank still sets the footprint. The extra walls and
  rim posts add assembly work. Their actual price and pack layout are unknown.

## Moving links and torque routing

The link study used the drawn mechanism's angle-dependent chord forces.
It checked in-plane bending, pin bearing, the net section, individual and
built-up column buckling with an initial bow of L/500, and the cradle box's
out-of-plane response. It used 2.0 GPa sustained and 3.2 GPa for a jam.
Paired links assume a 55/45 load split unless noted. Different rows
are individual trials. They do not describe one assembled mechanism.

| Part | Change tested | Sustained / jam factor or limiting result |
|---|---|---|
| Connecting rod b1 | One 12.7 mm sheet | Stability 1.03 / 0.61 |
| b1 | Two 9.52 mm cheeks, 5.8 mm gap, joined at eyes only | Stability 0.75 / 0.36 |
| b1 | Same cheeks, 35 mm eyes, two intermediate blocks that resist rotation | 1.85 / 1.64 |
| Driven arm b2 | 12.7 mm, 35 mm eyes | 1.28 / 1.43 |
| Copy arm b3 | Two 12.7 mm cheeks, original chord widths | In-plane jam 0.73 |
| Translating bar b4 | 12.7 mm, 35 mm eyes | 1.98 / 2.11 |
| Short link b5 | 9 mm, original eyes | 2.73 / 1.63 |
| Bottle cradle b6 | Two 12.7 mm cheeks | In-plane jam 1.27, tie ends can open |

* The 336 mm b1 carries up to 1,680 N **compression** in the regular jam.
  A single round spacer can rotate. The modeled tie uses a block with two
  screws spaced along the member to resist rotation. One such block gives
  1.06 in a jam. With two, shifting the load split to 60/40 lowers 1.64 to
  1.43. At 65/35 it falls to 1.27. The tied rod is 24.84 mm thick instead
  of 6.35 mm and increases cantilevered crankpin leverage. The 5.8 mm gap
  assumes the aluminum b2. Putting a 12.7 mm b2 inside it with 1 mm total
  for washers would require about 13.7 mm clear, or 32.74 mm overall.
* Fitting 12.7 mm b2 and b4 together doubles the unsupported span at pin K.
  A bending-only check lowers the original pin's jam factor from 1.72 to
  0.86. The estimate for a ⅜-inch pin is 1.49. Recheck every eye and the
  sweep before changing pin diameter.
* The small b5 is the least expensive acrylic link to test in isolation.
  Even there the original 4.75 mm layer is flanked by a 3.175 mm ring
  and 3.6 mm spacer. Centering 9 mm acrylic leaves only 1.05 and 1.475 mm
  for the two spaces. Replace and verify the pin stacks at J2 and Y.
* The b3 moment peaks at 94.1 N·m. Two 9.52 mm cheeks with chord width
  increased from 25 to 45 mm bring in-plane jam capacity to 1.53. That
  consumes about 20 mm of additional stack and has no clearance evidence.
  Thickening b6 can pull more bending into the rear tie, from about 3 N·m
  to 8.5–14 N·m. Keep both parts metal.

### An alternative to doubling the sheets

A separate load-path study stiffened the members joining the two pivots
to each other and to the crank bearing. This represents an aluminum yoke
alongside a 12.7 mm acrylic stand. It bracketed stiffness by multiplying
the widths of those members by three and ten, then checked the acrylic
left over. It did not model the local metal-to-acrylic connections. With
the original crank, the lowest sustained factor left in acrylic was
1.05–1.12. The front obstruction still gave 0.41–0.64. Stiffening just
the two-pivot region gave 1.17 sustained at one stiffness but 0.83 at
the other. Stiffening a different member can move the failure.

A resisting couple at a regular jam leaves a net force of about 157 N at
the feet, even though the three ground joints each see peaks of 1.7–1.9 kN.
Their peaks need not coincide. A stop at the front saddle transmits about
3.52 kN to the feet. A small yoke cannot close that force locally. The
separate 67.3 N·m pivot torque scenario represents an ideal drive acting at
O2. It cannot establish that fitting a clutch to the existing crank would
give the same frame reactions. The yoke, limiter and sleeves would all add
assembly steps.

## What to try on the bench

1. **Check the envelope before buying stock.** For the inboard design,
   check the crank relief, the 2.5 mm remaining allowance near the rod,
   hardware access on both faces and the new cleats. For the outboard
   alternative, keeping the current outer
   plate's inside face at 206.2 mm from the centerline puts the new 12 mm
   skins at 206.2–218.2 and 241.2–253.2 mm. Sampled gearbox material at
   (−74, 37.9, −250.38) mm falls about 40 mm inside the copied outer
   outline in projection. Both outer cleats and front brackets also occupy
   the near skin. These are interference witnesses from the fabricated
   parts and the original DXF. A bridge has to replace material near the
   drive, with revised shaft support and cleats. Simply stacking copies
   on longer screws cannot work.
2. **Test the gearbox mount and lower pivot together.** Start with the
   inboard trial's full central boss, a removable annular metal support,
   the actual rim pattern and both walls at measured thickness. Check the
   6.3 mm ligament around the outer stud and the 12.7 mm ligament at the
   window. If testing the outboard bridge, its larger reaction is about
   4.42 kN at the near wall with 2.55 kN opposing it at the far wall in a
   regular jam. Include both supports of a real post. Separately
   compare straight posts and a diagonal on a 369 × 88 mm test strip.
   Use measured stock, rigid metal compression stops, a removable carrier and
   representative edge distances. Measure slip, relative turn, contact
   marks and the load taken by each shoulder. Compare at assembly, after
   24 hours, after a week under sustained load, and after removal cycles
   and wine or cleaning-fluid exposure. Reject cracks, crazing, permanent
   set, growing play or preload loss. Test overloads on a shielded fixture.
3. **Recompute before a full prototype.** Substitute the measured stiffness
   and play, include the carrier, actual holes and local contact, shifted
   shafts, pin spans, panel mass and center of gravity. Check full motion,
   obstructions, tipping, shipping thickness and service access. A snap-on
   clear cover on the current metal structure is the low-risk route to
   transparency while those checks remain open.
