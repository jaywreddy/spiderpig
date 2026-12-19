# Four open-frame pourers

The [open-tip follow-up](OPEN-TIP.md) adds three adjustable designs,
[side-by-side views](shortlist.html), drip paths, ratings and packing estimates.

**Try Relay for the linkage and Crescent for a lower-cost prototype.**
The [render switcher](index.html) compares the same 6 L bottle, at the same
angle. The 3D comparison is linked from the existing decanting simulator and
is also available in the offline bundle as `pourer.html`. Drag to orbit, scroll
to zoom and use 1–5 to switch designs. The angle, perspective and hidden
parts survive a switch. **Joints** labels the near pivots. The slider and
arrow keys change tilt. Play runs a demonstration at constant angular speed.

These are motion and material studies. No open form has a verified load
rating, approved guard, ready-to-order cut file or confirmed delivered price.

## What the mechanism contributes

| Design | What to look at | Modeled wood | Less wood | Without covers¹ | DIY estimate |
|---|---|---:|---:|---:|---:|
| Relay | A low screw swings a 174 mm arm. A 307 mm link transmits that motion to the cradle. | 13.98 L | 50% | 38% | $297.13 |
| Crescent | One arch carries the mouth bearing and rear screw support. The screw pulls directly on the cradle. | 14.60 L | 48% | 35% | $279.75 |
| Orbit | The original four-bar rocker. Five spokes surround the eccentric pin that drives the long connecting rod. | 12.83 L | 54% | 43% | Rotary drive open |
| Pantograph | The original double parallelogram. Watch the two moving parallel arms and the empty space at the mouth. | 15.41 L | 45% | 31% | Rotary drive open |
| Panel | The [earlier budget study](../budget.md), rebuilt as a common reference. | 27.90 L | — | — | $284.13 |

¹ The percentages in this column exclude guard wood on both sides of the
comparison. Panel's box accounts for 5.44 L. The other column counts all
wood as modeled, including the box. Neither includes nonwood volume.
Litres here measure the solid material retained in the device, separately
from bottle capacity, the size of the stock and its price. Decorative dark
parts use the same plywood with a stained finish. Brass and steel colors
identify pivots and stationary fittings and imply no particular plating.

The virtual hinge uses the two solved parallelograms O1–O2–K–J and X–J–J2–Y.
The additional X–K link in Relay closes a different four-bar with O2, K, X
and a real lip pin. Its geometry follows directly from the older mechanism.
Both parallel pairs keep about 48° of angular clearance from flattening.
The two screw variants use a single-start ½-10 Acme screw and the previous
206.8 mm stroke, about 81 turns from rest to full tilt. Orbit and Pantograph
show the actual crank input with a plywood wheel. The input still requires
a suitable drive, a controlled hold and a brake. Do not drive a loaded wheel
by hand. The user-facing 3D switcher poses only the advancing branch and
reverses it for comparison.

## What changed after review

1. The first council chose a low rail along the bottle, open runners beneath
   the deck and a circular landing for the receiver. The old hinge and
   virtual hinge came back as separate mechanisms in the builder.
2. After comparing the first renders, the council favored Orbit's simple
   wheel and Pantograph's instrument-like motion. We slimmed the wheel
   to five spokes, replaced several irregular holes with one longer opening
   and reduced the visual weight of the assembly hardware. Stepped eyes and
   flush peg heads make the active pivots easier to distinguish.
3. The engineering reviews found the support at Relay's foot crossed the
   lower arm. The gusset moved inboard. The J cap now clears the frame
   and peg ends sit flush. We moved Relay's screw from z = 325 to 293 mm
   and Crescent's to 239 mm, fit the bearing blocks to whole 18 mm plies,
   added the inner trunnion stubs and attached the clear shield to the thrust
   cap. The closer drive required a relief at the upper return beside K.

The end windows leave the four long walls of the cross box intact. The
front link of the virtual hinge is real. Deleting it to improve one camera
angle would remove the constraint that keeps the mouth still.

## Pricing against a $300 ceiling

The [itemized comparison](cost.csv) adapts the [previous cart](../target.csv) for both screw options. These
US estimates assume existing tools, owner labor, pickup, the prior $18
freight allowance, $10 travel and 7% tax on goods and freight. Glassware
and wine are excluded. The prior total includes a wood guard and unfinished
birch. The adjustments below are per machine, before tax.

| Change | Crescent | Relay |
|---|---:|---:|
| Replace $95 sheet with two $31.46 project panels | −$32.08 | −$32.08 |
| Clear guard sheet | $19.98 | $19.98 |
| Finish and guard attachments | $8 | $8 |
| Three more pivot sets and washer allowance | — | $16.25 |
| **Left below $300 after tax** | **$20.25** | **$2.87** |

The [project panels](https://www.homedepot.com/p/311925836) and
[clear sheet](https://www.homedepot.com/b/Building-Materials-Glass-Plastic-Sheets/Clear/N-5yc1vZbrdgZ1z0uwq2)
are prior retail references. Verify prices, actual thickness, core quality
and local stock. The different plywood has no assumed equivalence to Baltic
birch. Keeping the $95 Baltic sheet instead raises Crescent to about $314
and Relay to about $331. Long grip lengths, especially at Relay's through
pivots, and the earlier $5.63 thrust bearing allowance need actual prices.
A substitute bearing pack, extra guards or a mistake cutting the wood can
erase the available margin. No complete $300 cart has been confirmed.

On the stock check, Crescent uses 45 cut pieces, Relay 42 and Orbit 26.
Each fits two 609.6 × 1219.2 mm panels. Pantograph uses 33 pieces. The
tested layout needed one 1524 mm square sheet. The layout search allows
quarter turns, flipping and nesting smaller parts in cutouts. It verifies
4 mm separation and 6 mm trim against the actual placed polygons.
The SVGs show the allocation, sometimes using convex blanks. They do not
set tool paths or assert that a particular saw can reach every interior cut.

## Checks and limitations

The registered linkage solver supplies 81 poses, −50° to +30°. The hinge
stops within 0.004° of the nominal lower endpoint. Calculated lip wander
is below 0.000001 mm with rigid links. This says nothing about fit, racking,
flexure or wear. A sampled interference check at each degree tested the
modeled moving bodies against one another and found no interference on
the final pass. It cannot resolve all small
contacts, between-sample motion, hardware tolerances or fingers.

The lighter frame gives up stability. With 700 kg/m³ birch and the modeled
base fully supported, a simplified static calculation gives about 41 N
for Relay and 38 N for Crescent to tip under a horizontal push at 530 mm,
compared with 78 N for Panel on the same basis. This takes the worse of
the empty tray and the full bottle. It omits hardware, the receiver and
table sliding. Test a secured fixture with inert weights before glass.

The CAD models contain shaped wood only. The viewer and renders simplify
fasteners and omit or abbreviate items such as liners, LED, axial stops,
pawl, overload trip, shoulder restraint and drive internals. The transparent
screw shields are partial. The wheel studies have no scissor guards.
The renders remove the new shields to expose the mechanisms. Motion
clearance cannot establish guarding. Measure tip resistance, hold and
jam release, joint bearing, cross-frame twist, sweep and water capture
before considering loaded use. Earlier plate or screw limits do not
qualify any of the new shapes.

## Reproduce

Run `mise run view` and follow the link from `/decant.html` to `/forms.html`.
The following commands regenerate the design files.

```sh
mise run cradle-forms -- --step --tilt 16
mise run cradle-forms-stock -- crescent relay orbit pantograph
mise run cradle-forms-page
mise run test-cradle
mise run test-viewer
mise run test -- -m e2e tests/e2e/test_forms.py
```

The STEP studies, offline page, stock plans and comparison figures are
under `build/forms/`. The STEP profiles use polygonal curves, and the
export checks each individual solid against the profile volume. Use
the original simulator for production mechanisms and their full-cycle
gearbox kinematics. This study leaves existing orders unchanged.
