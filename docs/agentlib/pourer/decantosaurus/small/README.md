# Decantosaurus Rex, the small one: folds to half the space

Every plate fits the bed of a Makera Carvera: 96 flat plates from seven sheets of 10 x 14 in,
0.080 in (2 mm) thick. Every number here is computed but the prices. **Nothing has been bought, cut
or built yet.** No glass before the load test in the guide is passed.

![At rest with a full 6 L](hero.jpg)

![At rest, level, last drop; the mouth; a 6 L Bordeaux from the heel side; folded](views.jpg)

It holds one bottle, from 750 ml to a full 6 L. A crank tilts it and the mouth stays where it is.
It stands on four legs and folds in one piece in six moves, seven after a small bottle. Plain 5/16
bolts are the pivots, small 8-32 screws hold the boards. Nothing is bent, sawn, tapped or welded.

| file | what it is |
|---|---|
| [guide.pdf](guide.pdf), [guide.html](guide.html) | shopping list with links, cutting, building steps, load test, use; 48 pages |
| [cut/](cut/) | nine files for the seven sheets and two for the gauges, in millimeters; `beds.png` and `gauges.png` show them, `burr.txt` says which faces to rub flat, `order.txt` what can be tried after which file |
| [parts.csv](parts.csv) | what one machine holds, with prices and links |
| [pour.jpg](pour.jpg), [small.jpg](small.jpg), [folded.jpg](folded.jpg), [row.jpg](row.jpg), [linkage.jpg](linkage.jpg), [steps.jpg](steps.jpg) | last drop, a 750 ml, the pack, the pack beside bottles, the arms, the six moves |
| [moves.mp4](moves.mp4), [folding.mp4](folding.mp4) | the motion (in truth 22 turns of the crank), the folding |

The pictures leave out the rear strap where it hangs open and the tube on the corners at the neck.

## In numbers, beside [the bigger machine](../metal/README.md)

| | small one | bigger one |
|---|---|---|
| Folded | 517 x 203 x 137 mm, **14.4 L** | 602 x 320 x 137 mm, 26.4 L |
| Moves to fold | 6, after 3 L Bordeaux, magnum and 750 ml 7 | 5 |
| Plates, sheets | 96 on 7 | 70 on 6 |
| Weight | 3.3 kg | 2.6 kg |
| Time in the Carvera at 0.2 and 0.1 mm a pass; at 0.4 and 0.2 | 37 h; 21 h | 28 h; 16 h |
| Sheet, bolts, straps and shipping, before tax | **$187.63** | $163.41 |
| Not in it | shearing, two small parcels, six bits $53.94, load test $28.84 | shearing, bits, load test |
| Goes over with a full 6 L, pushed sideways at its middle, worst pose | 5.7 kg | 5.4 kg |
| Pulled slanting toward the heel: middle; heel end of the bottle | 3.6 kg; 3.0 kg | 2.8 kg; 2.3 kg |
| Weakest pull with a full 750 ml | 1.1 kg | table in its guide |
| Strength before a plate stays bent, thin sheet: bottle alone, 4 kg on the heel, hard sideways push | 3.6, 2.5, **1.4** times | 3.8, 2.7, 1.9 times |
| Widest decanter while the crank turns | **200 mm** at 90 to 150 mm over the table, 230 below 50 | 238 mm |
| Small screw heads | 44 | 31 |

**Count on 3 kg with a full 6 L, whatever the direction, and on 1 kg with a 750 ml.** Three programs
say when it goes over; the lowest number counts. Friction, stiffness and play in all three are partly
guesses.

## What to do, in this order

1. **Measure how far the Carvera's bit reaches along X.** The sheets need 325 mm (guide, page 6).
2. **Put your hand on a cardboard crank** (page 8). It passes the leg with 23 mm of room.
3. Buy the sheet, 5052-H38 or 6061-T6, **not 5052-H32**. Measure it before it is sheared: 1.98 to
   2.08 mm. Then the parcels on pages 3 and 4. The small spacers must be metal, not nylon.
4. Cut `cut/gauges_1.dxf` on a spare sheet. **Slot 6 of the gauge has to say yes.** Then sheet after
   sheet, never all seven at once; after each one the guide says what can be tried.
5. Build it after the guide, then the load test with a pipe full of sand, then with water, then wine.

## What to know before using it

- **Red in the hole behind the tower: it is not locked.** No bottle until the red is gone.
- **Any crack in a plate, or one nut gone from a leg pin: take the bottle off at once.**
- Rest is a stop. Never force the crank below it, never fold it with a bottle in.
- Hold the grip at its outer half. A closed fist does not go round.
- From 3 L on a second person holds the bottle until both straps are tight.
- Flat table, a damp cloth on a smooth one. Never lean on the bottle or pull at it.

## Still open

- A real cut: the bite of the tabs, 125 of them with the longer bite, how the lock clicks, how the
  folded legs hold on their screw heads, how a hand gets on with the crank.
- **No strength program finds an answer for a 750 ml and a magnum.** The water test decides.
- Both nuts of one leg pin gone: 23 to 54 N sideways on different nets, or no answer; 39 are asked.
- The low lug of the rear legs is the weakest plate: 1.4 times to a bend at a hard sideways push,
  1.2 in the worst single net, thin sheet.
- Never tried, only thought out: the hand-sewn rear strap (hang 15 kg on it), threading the front
  strap before the bottle, the strap round the pack as its handle. Where the front strap lies on a
  3 L Bordeaux is taken over from the bigger machine.
- The ties turn on aluminum spacers, greased; drawn in steel. Look at them for wear.
- The spacer AS25-8-16 was out of stock on 31 December 2026 (Home Depot has the same singly). Two
  parcels, for one bolt and two hexagon screws, have no shipping price yet.

## If the drawing has to change

The hand meets the leg, the sheet has another thickness, the water test fails: do not file it to fit.
The machine is a program, `build/m6/r2/legs5/final/fold.py` with `keys.json`; `FROZEN.md` and
`report.md` beside it say what it is and what has been asked of it; after a change all of it is asked
again. `build/` is not in git: unpack the
source archives of the bigger machine first, [source-fold.tar.xz](source-fold.tar.xz) last. Then
`final/final.sh` asks the sums, `cut/cut.sh` writes the cut files and `parts.csv`, `guide/go.sh` the
guide, `pictures/all.sh` the pictures, all in `build/m6/r2/legs5/`.
