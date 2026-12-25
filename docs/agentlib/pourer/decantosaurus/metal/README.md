# Decantosaurus Rex in metal: a study

**Build the wooden machine first.** Metal takes away most of the pieces and screws and
folds thinner, but one machine costs about three times as much, and the best looking
metal version is not strong enough yet. Everything here is computed. Nothing was cut,
bent or built, and there are no cut files.

![Wood and bent aluminum, resting with a full 6 L and folded](compare.jpg)

The same linkage was drawn three ways in 5052 aluminum and held against
[version 10 in wood](../order/README.md) with one set of rules.

| | wood | flat metal | bent metal (the picture) | metal frame, wooden limbs with one metal ply |
|---|---|---|---|---|
| Pieces to make | 114 | 46 | about 30, 25 of them sheet | 104 |
| Small screws | 108 | 28 | about 27 | 98 |
| Bends | 0 | 0 | 36 | 0 |
| Weight | 3.4 kg | 4.9 kg | about 3.3 kg | 4.2 kg |
| Folded | 567 x 340 x 155 mm | 579 x 343 x 142 mm | about 675 x 340 x 120 mm | as wood |
| Mouth, pushed sideways with about 50 N, worst place | 34 mm | 23 mm | about 23 mm by the older sum | 20 mm |
| Strength alone (2.5 wanted) | 3.2 | 3.5 | **1.3** | 4.6 |
| with 40 N on the heel (1.8) | 2.1 | 1.9 | **1.3** | 3.1 |
| with 50 N sideways (1.3) | 1.95 | 2.1 | **0.5** | 2.0 |
| One machine, cutting free, before tax | about $107 | $460 to 560 | about $350 | $230 to 250 |

Wood is counted to breaking, metal to staying bent. The metal prices are partly
guessed. Sheet prices were read on 25 December 2026.

## What it says

- **Free cutting does not make metal cheap.** In wood the cutting is only $12 of $119.
  The sheet is what costs: $42 for the wood with post, $245 for the bent machine.
- **Bent metal** has the fewest pieces and folds 35 mm thinner, but about 100 mm
  longer. A hand on the heel or a push from the side would leave it bent. The front
  feet beside their bolts, the lid of the upper arm and the ends of the flanges
  need more metal.
- **Flat metal** works after small repairs. It is the heaviest and the dearest, and the
  countersunk heads go right through its arms.
- **Metal and wood** is the strongest. It saves hardly any pieces, but it is the way out
  if the wooden machine wobbles too much: the frame and one ply in each limb become
  metal, and every other wooden piece keeps its cut file.
- One steel ply in the front panel, the smallest step, helps only a little: 31 mm
  instead of 34.

## How sure the wobble is

Not very. The 25 mm quoted for the wooden machine came from a push of about 31 N,
scaled up to 50. A front foot begins to lift after that, and with nearly the whole push
the same model gives 34 mm. A second program, written from scratch, gives 68 mm for
the wood, 30 for the mixed, 17 for the flat and 13 for the bent machine at 47 N. Both say
metal is stiffer. How far the wood moves has to be measured, see step 8 of
[the sand test](../order/SAND-TEST.txt).

## The shop

At Robotics Factory only staff run the metal laser (Kern FC50): files go in as a job
request. The press brake (Baileigh BP-3142NC) needs a class. The shop allows
prototypes, no production.

## Source

`source.tar.xz` unpacks at the root of the repository into `build/m1/`. It needs
`build/v10/` from [the order package](../order/README.md) and the older scripts that one
names. Start with `reports/REPORTS.md`. `picture/metal.json` is the bent machine as drawn.
