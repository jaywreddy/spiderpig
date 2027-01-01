# Decantosaurus Rex, the small one

A hand-cranked stand of bare aluminum that pours one bottle, from 750 ml to a full 6 L, slowly into
a decanter. The mouth stays where it is while the bottle tilts. It folds in six moves and goes into
its own printed box. **Nothing has been bought, cut or built yet: every number is computed, only
prices were read in shops. No glass before the load test in the guide is passed.**

![At rest with a full 6 L](hero.jpg)

| | |
|---|---|
| Folded | 517 x 203 x 137 mm, 14.4 L, 3.2 kg |
| Plates | 104, from seven sheets of 10 x 14 in, 0.080 in thick; 37 h in a Makera Carvera at 0.2 mm a pass, about 20 if deeper passes work |
| Bolts, screws, nuts, washers, spacers | 15 kinds, 188 pieces, one shop; you buy 204, 16 are spare |
| Machine, with shipping, before tax | **$178.71**, three parcels |
| Box with foam, for one | **$69.25**, two shops ($41.81 each for ten) |
| Both | **$247.96** |
| Not in it | shearing the sheet, six bits $53.94, load test $28.84, tools |
| Goes over with a full 6 L, pulled at its middle | 5.6 kg sideways, 3.3 kg straight back. **Count on 3 kg, with a 750 ml on 1 kg** |
| Widest decanter while the crank turns | **20 cm** at 9 to 15 cm over the table, 23 cm below 5 cm |
| Strength until a plate stays bent, thin sheet | 3.6 times with the bottle alone, 2.5 with 4 kg on its heel, 1.4 at a hard sideways push |

| in this folder | what it is |
|---|---|
| [guide.pdf](guide.pdf), [guide.html](guide.html) | buying, cutting, building, load test, use, folding, box; 49 pages, or one page for phone and desk |
| [shopping.md](shopping.md), [parts.csv](parts.csv) | the list for the hand; the same with links |
| [cut/](cut/) | nine files for the seven sheets, `spare/` two for the gauges, in mm; `order.txt` what to try after each, `burr.txt` which faces to rub flat, `beds.png`, `gauges.png` |
| [box/](box/) | `order.txt` what to click, `print.pdf` the print, `foam.dxf` the foam, `plan.png`, pictures |
| pictures, films | [pour](pour.jpg), [small](small.jpg), [folded](folded.jpg), [row](row.jpg), [linkage](linkage.jpg), [foot](foot.jpg), [views](views.jpg), [steps](steps.jpg); [moves.mp4](moves.mp4), [folding.mp4](folding.mp4) |

## In this order

1. **Measure how far the Carvera reaches** (325 mm needed, guide page 6) and **try your hand on a cardboard crank** (page 8). Both before anything is bought.
2. Buy. Ask the sign shop for 5052-H38. Measure the sheet before it is sheared: 1.98 to 2.08 mm.
3. Gauges first, with the real bolts (page 7). **Slot 6 must say yes.** Then bed after bed, never all seven at once.
4. Build, wait a day for the thread locker, load test with a pipe of sand (page 41), then water, then wine.
5. Fold it, measure it, **only then order the box** (`box/order.txt`).

## What is open

- **A real cut:** the bite of the tabs, the click of the lock, the folded legs on their screw heads.
- **Four pivots turn on thread.** With thin bolts the mouth sways up to 16 mm at a 4 kg pull, 13 as drawn. It does not fall.
- **750 ml and magnum:** no strength program finds an answer. The water test decides. Never lean on a neck.
- One tie taken off, 4 kg sideways: no computed answer. The load test asks it.
- **Nobody has tried:** the blade that holds the inner nut of the upper axle, the tube the bottle leans on, 15 N m at the pin of the strut, the hand-sewn rear strap, the strap round the pack, everything about the box.
- **Prices:** six of the 15 kinds only from a search; the 1 in spacer may cost $5.58 more in all. Stock is shown nowhere. The post of the box ($14.31) is a guess, and the foam shop has not seen `foam.dxf`.

## What to know before using it

- **Red in the hole behind the tower: it is not locked.** No bottle until the red is gone.
- **Any crack in a plate, or one nut gone from a leg pin: take the bottle off at once.**
- Rest is a stop. Never force the crank below it, never fold it with a bottle in.
- From 3 L on a second person holds the bottle until both straps are tight.
- Flat table, a damp cloth on a smooth one. Never lean on the bottle or pull at it.

## If the drawing has to change

The hand meets the leg, the water test fails, the sheet has another thickness: do not file it to fit.
The machine is a program, `fold.py` with `keys.json`; `FROZEN.md` and `report.md` beside it say what
was asked of it, and after a change all of it is asked again. It lies in
[source-small.tar.xz](source-small.tar.xz), folder `build/m7/final/`, and builds on older ones.
Unpack at the root of the repository, in this order: the archive of the
[older machine](../README.md), of the [wooden one](../order/README.md), the four of the
[bigger one](../metal/README.md) from old to new (`source`, `source-m5`, `source-carvera`,
`source-carvera-6`), then here [source-fold.tar.xz](source-fold.tar.xz) and `source-small.tar.xz`.
Tried on 31 December 2026 in an empty folder: machine, cut files, foam and print came out the same,
the plates on the beds within 0.03 mm. Then, in `build/m7/`: `cut/cut.sh`, `guide/go.sh`,
`pictures/all.sh`, `pack/rexpack.py`, `print/make.py`, and `gather.py` makes this folder new.
