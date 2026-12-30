# Decantosaurus Rex in flat aluminum: the one to build

Every plate fits the bed of a Makera Carvera: 70 flat plates from six sheets of 10 x 14 in,
0.080 in (2 mm) thick. Every number here is computed but the prices. Nothing has been bought, cut
or built yet. No glass before the load test in the guide is passed.

![At rest with a full 6 L](hero.jpg)

![At rest, level, last drop; the mouth; a 6 L Bordeaux from the heel side; folded from the front](views.jpg)

It holds one bottle, from 750 ml to a full 6 L. A crank tilts it and the mouth stays where it is.
Plain 5/16 bolts are the pivots, small 8-32 screws hold the boards. Nothing is bent, sawn, tapped,
welded or glued. It folds in one piece in five moves.

| file | what it is |
|---|---|
| [guide.pdf](guide.pdf), [guide.html](guide.html) | shopping list with links, cutting, building steps, load test, use; 33 pages |
| [cut/](cut/) | nine files for the six sheets and two for the gauges, in millimeters; `beds.png` shows them, `burr.txt` says which faces to rub flat |
| [parts.csv](parts.csv) | what one machine holds, with prices and links |
| [pour.jpg](pour.jpg), [small.jpg](small.jpg), [folded.jpg](folded.jpg), [linkage.jpg](linkage.jpg), [foot.jpg](foot.jpg), [moves.mp4](moves.mp4) | last drop, a 750 ml, folded, the arms, an open foot, the motion (in truth 20 turns of the crank) |

## In numbers

| | |
|---|---|
| Sheet, bolts, straps and shipping, before tax | $163.41 |
| on top of that: six bits | $53.94 |
| things for the load test | $28.84 |
| shearing the sheet, or about $20 a piece for six pieces cut to size | open |
| Time in the Carvera at 0.2 and 0.1 mm a pass; at 0.4 and 0.2 | 28 h; 16 h |
| Weight | 2.64 kg |
| Folded | 588 x 350 x 137 mm |
| Tilt | 30 degrees mouth up at rest, 20 down at the last drop (22.4 at the stop) |
| Full and open at rest: wine under the lip; tilt until it pours | 750 ml 23 mm, 16 degrees; 1.5 L 26, 13; 3 L 18, 9; 6 L Bordeaux 26, 9; 6 L Champagne 38, 11 |
| The same, filled as high as is believable | 15 mm or more, 7.5 degrees or more |
| Goes over with a full 6 L, pushed sideways at its middle, worst pose | 5.4 kg; **count on 4.5 kg** |
| Pulled slanting toward the heel, the weakest direction: middle; heel end of the bottle | 2.8 kg; 2.3 kg |
| Small and emptied bottles go over sooner | table on the last page of the guide |
| Strength before a plate stays bent: bottle alone, 4 kg on the heel, hard sideways push | 3.8, 2.7 and 1.9 times |

Three programs say when it goes over; the lowest number counts. Friction, stiffness and play in all
three are partly guesses. The list `full` (291 questions) passes with an answer to each. In the
longest list (629) nothing fails and 30 have no answer; `six/README.md` names them.

## What to do, in this order

1. **Measure how far the Carvera's bit reaches along X.** The sheets need 325 mm (page 5). If it is
   less, `build/m5/six/README.md` has two ways out.
2. Buy the sheet, 5052-H38 or 6061-T6, **not 5052-H32**, and the two parcels on pages 3 and 4.
3. Cut `cut/gauges_1.dxf`, try the gauges, set the diameters of the bits after them. Then sheet after
   sheet; after each one the guide says what can be tried.
4. Build it after the guide, then the load test with a pipe full of sand, then a bottle.

## What to know before using it

- **Any crack in a plate: take the bottle off at once.** A cracked side plate can drop it.
- Never lean on a bottle in it. About 9 kg straight down on the heel end at rest folds the machine.
- Stand the bottle upright to open it. One opened lying in the machine can dribble: its air sits under
  the shoulder, not in the neck. Set a full one down gently.
- Both feet must have clicked in, and the front drawer must be out.
- On a smooth or wet table a damp cloth under it.

## Still open

- A real cut, the tape under the small rings, how the lock of the feet and the drawer feel, how well
  the boards stay tight over the years. Only real parts can show it.
- The mouth of a 3 L pushed hard sideways (5 kg) moves 20 mm; 16 was wished.
- One bolt is grade 8 and comes in yellow; all others are gray.
- Prices are of 26 and 27 December 2026. Fill the carts again before ordering.
- The foam of the box is still drawn for the wooden machine.

## Source

`source-fold.tar.xz` holds the study of machines that fold to half the space (`build/m6`, picture
[fold-smaller.png](fold-smaller.png)); start with `build/m6/r2/compare/verdict.md`. None of them has passed the
strength programs.
`source-carvera-6.tar.xz` holds this machine, its tests, guide and picture programs: start with
`build/m5/six/README.md`, how it was tested is in `build/m5/fast/README.md`, what the checkers found
in `build/m5/reports/`. `source-carvera.tar.xz` is the first machine for the Carvera, on nine
sheets, the yardstick of the tests; `source-m5.tar.xz` the one before, for a laser shop;
`source.tar.xz` the rounds before that. Unpack all of them, the oldest first, and the one of
[the wooden machine](../order/README.md), at the root of the repository. The version on seven sheets
is in the history of this folder (commit 85619aa). Folders named there that are not in the archives
were steps on the way.
