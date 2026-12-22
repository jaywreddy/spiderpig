# Sickle Easel

The bottle turns about its mouth. Watch the two dark pieces on the near side.
The curved arm swings up and the straight link pushes the tray up under the
bottle. A second pair does the same work on the far side.

**Prototype proposal. Nothing has been built or load tested.** The figures below
come from a model. The first build needs a brake trial and a water test before
anyone trusts it with wine.

[Build and test it](BUILD.md) · [Wood](parts.csv) · [Hardware and sources](hardware.csv) · [Sheet layout](nest.csv)

![Sickle Easel raising a tall six-litre bottle over a decanter](hero.webp)

## Follow a turn

Face the crank. Turn clockwise. The shaft turns two little cages, one at each
end. Each cage has seven steel pins between two wooden discs. The pins walk
along the teeth of a sickle, turning it anticlockwise. Its tip carries the
lower end of the link. The upper end pushes high on the tray rib. There is
room under the mouth for a falling drop.

![At rest, with the tray on its rubber pads](rest.webp)

![At level, with the link pushing the tray clear of the side plate](level.webp)

A cord straight to the tray would do the lifting itself. We wanted to see
the linkage do it. The earlier screw took 106 turns and could put 2 kN into a
jam. A cord around a rocker would keep the linkage but add winding, anchoring
and tension to set. Here the rim and arm share a cut. The two pinions share a
shaft. Set them together once and the tray can fold with the drive still in mesh.

![Left side showing the second pinion, toothed sector and link](left.webp)

## What holds it

The crank hub is a nut. Gravity always tries to turn the shaft back. That
screws the hub tighter against a wooden ratchet, squeezing it between two
steel faces. A weighted catch (the pawl) clicks past each tooth going up and
blocks it going back. More weight gives more clamp. Expect one small settling
movement to the next tooth, up to about 2.3°.

Turn back to lower. The nut backs off just enough to ease the brake. A short
finger fixed to the shaft then meets the sleeve on the crank elbow. From
there the handle drives the shaft back with it. This keeps the hub from
unscrewing all the way to the end nut and jamming there.

![Right drive, crank elbow, stop finger and pawl under the ratchet](drive.webp)

At a stop the two wooden halves of the handle can slip against each other
at the elbow. The brake remains clamped. **A push on the tray bypasses the
slip joint.** The model checks a centred 120 N downward push at the heel of
a full six-litre bottle, separately from freeing a jam. It says nothing about
someone leaning on a corner or pushing while another person frees the handle.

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
| Peak moment at tray and shaft, N m | 44.3 and 3.63 |
| Peak hand force up and down, N | 22.9 and 24.1 |
| Slip at knob, nominal and strongest, N | 38.9 and 48.6 |
| Hold factor, new and glazed with dry thread | 5.40 and 1.72 |
| Weak slip divided by effort up, down and down dry | 1.273, 1.211, 1.106 |
| Nearest bottle and stream clearances, mm | 3.65 and 4.59 |
| Folded box, mm | 782.6 × 401.1 × 199.8 |
| Folded volume, L | 62.7 |
| Mass without bottle, kg | 3.78 |
| Birch thickness, mm | 6.2 |
| Sheets and installed wood pieces | 4 and 32 |
| Cut and bought parts, USD | 263.48 and 89.05 |
| One machine before and after estimated shipping, USD | 352.53 and 385.53 |
| Each of a pair before shipping, USD | 330.64 |

The tightest strength check is twist in the right plate, a factor of 1.42
against a floor of 1.40. Bending that plate while freeing a jam gives 1.47.
The offset link pin on the tray rib gives 1.50. A sideways 50 N at the lip
moves it 2.6 mm with glued tabs and 3.6 mm with hinged tabs and a loose prop.
That calculation assumes the feet stay put.

The thinnest operating margin is lowering with a dry thread. The ratio above
barely clears the 1.10 requirement. The assumed face and thread friction
coefficients are 0.25 and 0.15 when new. With glazed faces and a dry thread
(0.10 and 0.20), the brake can still hold while lowering needs about 40 N,
enough to fold the crank. [How to unload](BUILD.md#if-the-crank-slips).

The short six-litre bottle comes closest to the shaft at rest. The stream
clearance is for a vertical drop. A fast stream can miss the receiver. The
clevis clip has only 0.18 mm to spare at minimum grip with the specified shim.
The elbow bolt head has 0.55 mm beside the hub washers.

## Limits

- The cut and hardware exceed $300 even in pairs. These are Ponoko model
  prices and per-piece allowances. The coupon, whole packs and tax are extra.
  Allow about $26 more for packs. Two wrenches are needed to lock the nuts.
- The wooden parts exceed the goal of 30. Doubling the loaded plies and
  trapping the pins between flanges costs pieces. The separate gauge stays
  on the bench.
- Folded, it clears the 70 L limit and misses the 45 L aim. The side plate
  runs unbroken from mouth to rear foot. Both drives stay outside the plates.
- Take zero directly below the mouth and positive distances toward the heel.
  The usual rounded decanter (238 mm wide, 240 high) clears to +20 mm.
  A full 240 × 300 mm rectangular envelope only clears to -45 mm. Of the
  requested -75 to 0 mm range, use the forward end for a box.
- **Hold the bridge.** Ordinary raising has 3.35 N m left before a foot
  lifts even at a quarter more effort. Cranking into a stop unassisted can
  lift a foot before the elbow slips. The study estimates a sideways push
  at lip height of just 9 N empty or 21 N loaded can lift a foot. No ballast
  or tip resistance requirement was assumed.

![Folded with the prop along the plates and the tray down](folded.webp)

## What the first build must answer

1. **Will the brake lower smoothly and then catch?** Try the right drive on
   scrap first. Mark the shaft, cycle it under controlled load and check for
   chatter, creep, sticking and reliable pawl return. Then do the timed
   holds and stop release in [step 15](BUILD.md#15-prove-it-with-water).
   A jam may take more torque to undo than the elbow transmits.
2. **Will the setting last?** Record the scale readings before and after
   repeated slips, a damp spell and drying. Check that the pinions still
   line up. The assumed slip spread is ±25%. The shaft clamp estimate
   assumes 10.5 kN preload and a nut factor of 0.2. Check witness marks for movement.
3. **Will the bought parts fit?** Check actual bolt shoulders, washer grade
   and flatness, clip sweep, lock pin and light. Rehearse both wrenches inside
   the bay. Cut the coupon. Cycle the complete mesh and fold dry, then again
   after humidity exposure. Inspect for bruised teeth and swollen bores.
4. **Will it stay planted and retain the bottle?** First try the shoulder
   strap on a supported mock-up. The illustrated band crosses the cylindrical
   body on both six-litre bottles. It may slip. Resolve the route and check
   retention on each shape before loading. With a helper and a restrained
   water load, watch all four feet through the stroke. Test the actual pour into
   the intended receiver. A 15 mm drop can break the heel board in the model.
   Lower the heel gently onto it.
5. **Will it survive use and travel?** Mark glue lines and inspect after a
   supervised sustained load, repeated cycles and a packed trip. Check the
   heel, teeth, clips and pins again. Creep, fatigue and shocks remain
   unverified. The mesh and scissoring ribs are exposed. Check hand clearance
   before any loaded trial and evaluate guards before wider use.

![Both sets of moving parts spread along their axles](exploded.webp)

## Reproduce it

From the repo root, run the following with the viewer dependencies available.
The model is in `spiderpig/easel/`. The checks CSV records the four accepted
misses as failures with reasons.

```sh
mise run easel          # build/easel/checks.csv
mise run easel-cut      # order SVGs and CSVs here, DXFs and labelled previews in build/easel/cut
mise run easel-cad      # standing and folded STEP and contact reports in build/easel
mise run easel-data     # viewer/public/easel.json
mise run easel-page     # build/easel/easel.html, self-contained
mise run easel-plates   # rebuild the page and photograph all 22 views here
mise run test-easel
```

Open the saved page offline. Drag to turn, pinch or scroll to zoom, tap a
part for its name. Use Pour to change bottle or angle, Fold to swing the prop
and Assemble to follow the pictures. The frames show positions. They do not
simulate friction, slipping, compliance or the flow of wine.
