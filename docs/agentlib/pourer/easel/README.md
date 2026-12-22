# Sickle Easel

**Prototype. Nobody has built or load tested it.** This folding wine pourer
turns a bottle about its mouth. The dark curved arm and straight link on
each side do the lifting in full view. The figures here are predictions.
The first machine needs a bench test of its brake and a guarded water trial.

[Build and test it](BUILD.md) • [Wood](parts.csv) • [Hardware and sources](hardware.csv) • [Sheet layout](nest.csv)

![Tall six-litre bottle over a decanter](hero.webp)

## Follow a turn

Face the knob and turn clockwise. A spring clamps the crank between two
steel discs. They grip a hexagonal coupling locked to the shaft. The shaft
turns two small cages together. Each cage has seven steel pins between
wooden flanges. The pins walk along the toothed rim of a sickle, swinging
it anticlockwise. The sickle tip carries the bottom of the straight link.
The other end pushes up on the tray, well behind the bottle mouth.

![Tray resting on the two rubber pads](rest.webp)

![At level the link holds the tray clear of the side plate](level.webp)

Cutting the teeth and arm together leaves the path from the crank to the
bottle easy to follow. The gears stay in mesh when the front prop folds.
The heel moves through a long arc while the mouth stays above the receiver.

![Matching pinion, wheel and link on the left](left.webp)

## What holds it

Disc A turns with the right pinion. Disc B turns with the coupling.
Between them sit two narrow Carbontex rings bonded to the inner race of
a one-way bearing. The outer race is glued into a short arm whose far end
bears on a fixed post.

Going up, the inner race turns freely with the discs. Let go anywhere and
gravity tries to turn the shaft back. The bearing locks in that direction.
Friction on the narrow rings holds the shaft against the fixed arm.

Turn anticlockwise to lower. Your pull and the bottle's weight together
overcome that friction. The discs slide past the locked race. Let go and
the pull disappears. The drag cannot wind itself tighter. The spring
stack sets its squeeze, and both nuts stay fixed relative to the shaft.

![Crank and bearing arm sharing the right end of the drive](drive.webp)

A wider pair of rings on the crank runs between B and C, farther from
the shaft. The same spring force gives more turning resistance there.
That lets the crank drive through the brake on the way down. Against
a stop the crank slips while the brake stays set. A push on the tray
bypasses this protection. Keep a hand on the bridge and never lean on
the bottle.

## Numbers from the model

| Measure | Result |
|---|---:|
| Lip pivot above the table, mm | 550 |
| Tilt at rest and full pour, degrees | -50 to +30 |
| Arm and link between pins, mm | 178 and 192 |
| Arm swing, degrees | 119.4 |
| Shaft turns per full turn of the arm | 8 |
| Crank turns over the stroke | 2.65 |
| Smallest transmission angle, degrees | 42.3 |
| Peak moment at tray and shaft, N m | 45.1 and 3.70 |
| Peak raising force, N | 23.3–25.7 |
| Brake and crank breakaway, N m | 5.60 and 7.00 |
| Weak kinetic brake and clutch, N m | 4.37 and 5.48 |
| Crank to brake ratio with disc flex | 1.213–1.254 |
| Minimum lowering ratio | 1.128 |
| Nearest bottle and stream clearances, mm | 3.65 and 4.59 |
| Peak load on both rest pads together, N | 676 |
| Peak shaft torque at the upper stop, N m | 8.03 |
| Folded box, mm | 782.6 × 399.1 × 209.0 |
| Folded volume, L | 65.3 |
| Mass without bottle, kg | 4.174 |
| Birch thickness, mm | 6.2 |
| Sheets and installed wood pieces | 4 and 34 |
| Wood cut, USD | 301.27 |
| Bought parts used, USD | 222.83 |
| Whole packs without and with supplies, USD | 251.04 and 294.67 |
| Shipping allowance, USD | 92.99 |
| One machine before and after shipping, USD | 595.94 and 688.93 |

The peak raising range uses 88% to 80% drive efficiency. The highest
shaft load occurs at -10°. The weak values allow for low spring setting
and the drop from starting friction to sliding friction. After allowing
for disc flex and another 7% difference between the two pairs, the
lowering ratio just clears the required 1.10. Check both pulls with a
scale. Changing spring compression alone cannot fix the ratio.

The short Imperial comes closest to the shaft at rest. Stream clearance
assumes a vertical drop. Try the intended receiver with water first.

## Limits

- **Cost.** The wood cut alone exceeds the $300 target. The estimate
  uses whole packs, shop supplies and shipping from 10 shops. The coupon
  and tax are extra. Recheck actual quotes before ordering.
- **Parts and storage.** The doubled wood and pinion flanges take the
  count above 30 even with the gauge left on the bench. The folded box
  misses the 45 L aim and fits the 70 L limit.
- **Receiver.** Take zero directly under the lip, positive toward the heel.
  The rounded decanter clears to +20 mm. A full 240 × 300 mm box needs
  its centre at -89 mm or farther forward. It misses the requested bay.
  Check the pour can still reach it.
- **Stability.** The model keeps all feet down at 1.25 times ordinary
  raising effort. Cranking into a stop without a hand on the bridge can
  lift a foot before the crank slips.
- **Build.** Allow room for two wrenches. Use 6.0 mm ply at minimum.
  The flat-headed pivot bolts have no published yield rating. The model
  assumes 248 MPa. Check the actual stock, necks and thread reach.
- **Bottles.** Refuse long necks if the rear edge of the retaining loop
  would be more than 148 mm from the lip. The **6 L speed limit is one
  crank turn a second throughout**, including both landings. The rubber
  pads and doubled rear V carry the load when the tray comes down.

![Prop folded along the plates, with the crank wound into line](folded.webp)

## What the first build must answer

1. **Will the brake hold without chatter?** The race land is unpublished.
   The race rings see 10.06 MPa mean pressure and as much as 27 MPa
   at an edge before bedding. No published Carbontex rating in the
   design establishes that it can take those loads.
   The 15 MPa coupon proof is a requirement for the trial. Check the
   actual bearing for correct direction, drag, grease migration and
   loss of hold. [Test the pack first](BUILD.md#11-test-the-brake-on-the-bench).
2. **Do both pulls stay in range?** Measure before and after run-in,
   humidity changes and a spill. Inspect the disc hexes and witness
   lines. Check that the bushes cannot bind. [Unload under support if
   anything changes](BUILD.md#if-it-creeps-slips-early-chatters-or-loses-hold).
3. **Does the glass stay seated?** The front loop catches the shoulder.
   Larger bottles also get a rear loop against rolling. Check the actual
   empty bottle, strap stretch, cam clearance and both seats before
   [the water trial](BUILD.md#15-prove-it-with-water).
4. **What survives repeated landings?** The impact study estimates rubber
   stiffness, play and damping. Check for a hard catch after release,
   damaged teeth, loose pins, crushed pads or opening glue lines. The
   exposed linkage needs a hand-clearance check. Fatigue and travel
   damage remain untested.

![Both sets of moving parts separated along their axes](exploded.webp)

## Reproduce it

From the repository root with the viewer dependencies available, run the
tasks below. The model lives in `spiderpig/easel/`. The checks ledger
keeps the four misses visible with reasons.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mise run easel          # build/easel/checks.csv
mise run easel-cut      # order SVGs and CSVs here, DXFs and previews in build/easel/cut
mise run easel-cad      # standing and folded STEP and contact reports in build/easel
mise run easel-data     # viewer/public/easel.json
mise run easel-page     # build/easel/easel.html, self-contained
mise run easel-plates   # rebuild the page and photograph the 22 views
mise run test-easel
```

Open the saved page offline. Drag to turn, pinch or scroll to zoom and tap
a part for its name. Pour changes bottle and angle. Fold swings the prop.
Assemble follows the guide. The viewer shows positions. It cannot predict
flow, flex, slip or whether a real brake will hold.
