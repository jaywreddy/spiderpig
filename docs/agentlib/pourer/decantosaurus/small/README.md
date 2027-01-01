# Decantosaurus Rex, the small one

A hand-cranked stand of bare aluminum that pours one bottle, from 750 ml to a full 6 L, slowly into
a decanter. The mouth stays where it is while the bottle tilts. It folds in six moves and goes into
its own printed box. **Nothing has been bought, cut or built yet: every number is computed, only
prices were read in shops. No glass before the load test in the guide is passed.**

![At rest with a full 6 L](hero.jpg)

| | |
|---|---|
| Folded | 517 x 203 x 137 mm, 14.4 L, 3.0 kg with its rubber |
| Plates | 109, from seven sheets of 10 x 14 in, 0.080 in thick; 40 h in a Makera Carvera at 0.2 mm a pass, about 20 if deeper passes work |
| Bolts, screws, nuts, washers | **7 kinds, 183 pieces, one shop;** you buy 200, 17 are spare: $22.51 |
| Machine, with shipping, before tax | **$152.25**, three parcels |
| Box with foam, for one | **$69.25**, two shops ($41.81 each for ten) |
| Both | **$221.50** |
| Not in it | shearing the sheet, six bits $53.94, load test $28.84, tools |
| 6 L bottles that fit | **every ordinary one:** Bordeaux 493 to 496, the slim 530 and 552, Champagne and Burgundy 571 and 578 mm tall without the cork. Not those over 590 mm, as a Burgundy of 621 or a Bordeaux of 647; wider than 18 cm only so-so |
| Goes over with a full 6 L of any shape | pulled at its middle 5.3 kg sideways, 2.7 kg straight back. **Count on 2.5 kg, on 1.8 when it is empty, on 0.8 with a 750 ml** |
| Widest decanter while the crank turns | **20 cm** at 9 to 20 cm over the table, 19 cm above that, 23 cm below 5 cm |
| Strength until a plate stays bent, sheet thinner than you may buy | 3.0 times with the heaviest bottle alone, 2.2 with 4 kg on its heel, 1.4 at a hard sideways push |

| in this folder | what it is |
|---|---|
| [guide.pdf](guide.pdf), [guide.html](guide.html) | buying, cutting, building, load test, use, folding, box; 41 pages, or one page for phone and desk |
| [shopping.md](shopping.md), [parts.csv](parts.csv) | the list for the hand; the same with links |
| [cut/](cut/) | nine files for the seven sheets, `spare/` two for the gauges, in mm; `order.txt` what to try after each, `burr.txt` which faces to rub flat, `beds.png`, `gauges.png` |
| [box/](box/) | `order.txt` what to click, `print.pdf` the print, `foam.dxf` the foam, `plan.png`, pictures |
| pictures, films | [pour](pour.jpg), [small](small.jpg), [folded](folded.jpg), [row](row.jpg), [linkage](linkage.jpg), [foot](foot.jpg), [post](post.jpg) (one leg pin close by), [views](views.jpg), [steps](steps.jpg); [moves.mp4](moves.mp4), [folding.mp4](folding.mp4) |

## In this order

1. **See how far the Carvera reaches** (325 mm needed) and **try your hand on a cardboard crank**: guide page 3. The hand has 17 to 29 mm of room beside a leg. Both before anything is bought.
2. Buy. Before you pay, ask the sign shop for 5052-H38. Measure the sheet before it is sheared: 1.98 to 2.08 mm, 2.0 or more where you can choose. Sort the long bolts by length.
3. Gauges first, with the real bolts. **Slot 6 must say yes.** Then bed after bed, never all seven at once.
4. After the last bed put tower, box, legs and crank together loose and **turn the crank once round:** it passes a leg with 0.7 mm, and later nobody can set it anew. Then build, wait a day for the thread locker, load test with a pipe of sand, then water, then wine.
5. Fold it, measure it, **only then order the box** (`box/order.txt`).

## What is open

- **A real cut:** the bite of the tabs, the click of the lock, the folded legs on their screw heads.
- **Four nuts inside the tower are held by tape** while a bolt is screwed through them. Nobody has tried it.
- **The crank and a leg:** 0.7 mm of air once a turn. Measure 21.4 mm from plate to crank arm twice, never under 21.
- **The heel moves 41 to 44 mm at a 4 kg pull** with a full 6 L, by its length (45 allowed). Up to 1.5 mm over that with the longest bottles in the thinnest sheet and a fault besides. Feel for play after some use.
- **Both nuts of one leg pin lost at once:** the three programs do not agree. Two nuts with thread locker; with one gone no bottle.
- **750 ml and magnum:** no strength program finds an answer. The water test decides. Never lean on a neck.
- **Bordeaux 6 L:** the rim of its bottom comes within half a millimeter of two screw heads of the heel cup. Cloth tape over both.
- **Nobody has tried:** torques and friction, the tube the bottle leans on, the hand-sewn rear strap, everything about the box.
- **Prices:** the 2-3/4 in bolt, the small screw and its nut only from a search. Stock is shown nowhere. The shipping of the box ($14.31) is a guess, and the foam shop has not seen `foam.dxf`.

## What to know before using it

- **Red in the hole behind the tower: it is not locked.** No bottle until the red is gone. The box shows it too, in the fifth small picture.
- **Any crack in a plate, or one nut gone from a leg pin, a mast pin or the foot of the strut: take the bottle off at once.**
- Rest is a stop, and a line on the side plate shows it. Never force the crank below it, never fold it with a bottle in.
- From 3 L on a second person holds the bottle until both straps are tight. Champagne and Burgundy: front strap first.
- Flat table, a damp cloth on a smooth one. Never lean on the bottle or pull at it.

## If the drawing has to change

Three cases in the guide send you here. Do not file the machine to fit, and never mix files of two drawings.
The machine is a program, `build/m9/final/fold.py` with `keys.json`; `FROZEN.md`, `list.md` and
`report.md` beside it say what was asked of it. It lies in [source-small.tar.xz](source-small.tar.xz)
and builds on older ones. Unpack at the root of the repository, in this order: the archive of the
[older machine](../README.md), of the [wooden one](../order/README.md), the four of the
[bigger one](../metal/README.md) from old to new (`source`, `source-m5`, `source-carvera`,
`source-carvera-6`), then here [source-fold.tar.xz](source-fold.tar.xz) and `source-small.tar.xz`.
Tried on 1 January 2027 in an empty folder: machine, cut files, foam and print came out the same,
the plates on the beds within 0.03 mm.
The machines before this one are in the history of this folder: six kinds of hardware, with two tall
posts on the leg pins (commit 6f38e26), and 15 kinds (commit 346a969).

| case | what changes |
|---|---|
| The gauge says another hole than 8.00 for the smooth part (all 3-1/2 and 2-3/4) | in `keys.json`: `last.h35` |
| The gauge says another hole than 7.90 for the thread (all 4-1/2, and the 2-3/4 from the tip) | in `keys.json` the same number three times: `std.pvh`, `one.hole` and `last.ptop`. Leave one out, and the eight holes of the leg pins stay as they were. From 7.80 to 8.05 nothing else changes |
| The hand meets the leg, or the water test fails | a new drawing: everything in `final/report.md` is asked again first |

Then, from the root: `bash build/m9/final/room.sh`, `SETS=0 bash build/m9/cut/cut.sh build/m9/final keep`,
new checksums into `final/FROZEN.md`, `pack/rexpack.py`, `print/make.py`, `build/m9/guide/go.sh`,
pictures if something shows, `gather.py`. What all this needs: `build/m9/SOURCES.txt`.
