# Decantosaurus Rex in flat aluminum

The alternative to [the wooden machine](../order/README.md). **Only the test piece may be cut
now**, not the whole sheet. Everything is computed, nothing was cut or built.

![Resting with a full 6 L](flat.jpg)

![Last drops, folded beside the wooden one, folded from the front, all plates](flat-views.jpg)

One sheet of 6061-T6, 24 x 48 in and 0.090 in (2.3 mm) thick, makes all plates. Nothing is
bent, tapped, sawn or glued. Every limb is two single plates, held apart by bought
hexagon shafts and by flat boards with tabs that go straight across the machine. The
shafts are the joints too. Pins, lengths and poses are those of the wooden machine, so
the mouth stands still.

| | wood | flat aluminum |
|---|---|---|
| Plates | 114 | 53, 7 of them small rings and discs |
| Everything to handle, screws and nuts too | about 290 | 168 |
| Weight | 3.4 kg | 3.0 kg |
| Folded | 567 x 340 x 155 mm | 567 x 343 x 134 mm, fits the same box with new foam |
| Moves to fold | 4 | 6 |
| Mouth, 50 N sideways, 6 L Champagne / Bordeaux | 34 mm / not run | 8 / 15 mm |
| Strength alone / 40 N on the heel / 50 N sideways | 3.2 / 2.1 / 1.4 | 4.5 / 3.0 / 2.0 |
| Hand on the crank, full 6 L Champagne, greased | about 30 N | 37 to 59 N, the friction is a guess |
| Parts for one, cutting free, before tax | about $107 with post | $265 without post |

Wood is counted to breaking, metal to staying bent. If every fit comes out bad at once,
the Bordeaux swings up to 23 mm, over the limit of 20: the test piece has to show tight
tabs. One lost screw or one broken plate does not drop a full 6 L that nobody touches.
With a hard push from the side, a broken side foot or side plate turns the machine over.

## What to do, in this order

1. Buy the sheet (one, for the test and the machine), and for the test two 80 mm, one
   88 mm and two 48 mm shafts, ten M4 x 10 screws, two bushes, one shim and one wave
   spring. All of them go into the machine later. Links are in `parts.csv`.
2. Cut `cut/1-test-0.090in-6061.dxf` from the free end of the sheet. It is one corner with three
   slot widths, and one complete foot in a small box.
3. Choose the slot width that needs light taps with a hammer. Turn the foot, lock it,
   knock on its tip.
4. Measure the sheet and the flange nuts with a caliper, and try the rubber edge on a
   cut-off. Then draw the machine again with those numbers.
5. Only then cut `cut/2-machine-0.090in-6061.dxf` and buy the rest.

Both files are in millimetres at net size and use the same corner of the same sheet as
zero. The picture of the plates was made before the last ring was added. At Robotics Factory only staff run the metal laser (Kern FC50): files go in as a
job request. The shop allows prototypes, no production.

## Still open

- The front strap crosses the cradle edge aslant and will crease or rub there. Its slot
  and the rubber edge want the same place.
- Folded and stood on a table, the machine rests on a bare metal edge of the tail.
- The grip is bare metal. Fingers have 21 mm to the next screw.
- A small bottle tips at a push of about 1 kg at its high end.
- The lower end of the crank has no soft stop.
- Long strap ends hang loose near the crank.

## How thin

0.090 in is as thin as it goes for a full 6 L. In the round before this one 0.080 in put
the Bordeaux over the limit and 0.063 in was too weak as well. Two thin plates close
together on short standoffs gained little: the limbs are twisted more than bent.

`source.tar.xz` unpacks at the root of the repository into `build/m1/`, `build/m2/` and
`build/m3/`. Start with `build/m3/final/README.md`; the reports are in
`build/m3/reports/REPORTS.md`. It needs `build/v10/` from [the order package](../order/README.md)
and the older scripts that one names.

## The first study

Before this the linkage was drawn as flat plates of three thicknesses, as bent sheet, and
as a metal frame with wooden limbs. Flat plates came to 4.9 kg and $460 or more. The bent
machine was slim but not strong enough and needs a press brake. Metal and wood together
was strongest and saved hardly any pieces.

![Wood and bent aluminum](compare.jpg)
