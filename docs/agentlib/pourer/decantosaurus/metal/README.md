# Decantosaurus Rex in flat aluminum: the one to build

**Do not cut these files (29 December 2026).** A newer drawing takes their place: every plate of it
fits the bed of a Makera Carvera, six sheets of 10 x 14 in. It is computed and checked, not built.
Cut files, tests and building notes are in `source-carvera-6.tar.xz`, start with
`build/m5/six/README.md`; its guide and pictures are being made. `source-carvera-7.tar.xz` is the
version before, on seven sheets.
Checking it showed three things wrong with the machine on this page:

- Folded in at rest, the back rib of each side foot runs 1 to 2 mm into the end of the mast. The
  checks here had stepped over that spot.
- The nut of the crank's grip is held by a strip of metal only 0.77 mm wide.
- A crack right through an arm, a mast or a side plate can drop the bottle, also when nobody
  touches it. The sums here left out the weight of the leaning bottle and said it holds. After any
  crack: bottle off.

Every number here is computed but the prices. Nothing has been bought, cut or built yet. No glass
before the load test in the guide is passed.

![At rest with a full 6 L](hero.jpg)

![The last drops, seen from the crank side](pour.jpg)

![Last drops, folded, folded from the front, both blanks as cut](views.jpg)

It holds one bottle, from 750 ml to a full 6 L. A crank tilts it and the mouth stays where it is.
63 flat plates come out of two bare road sign blanks, 0.080 in (2 mm) thick, 5052-H38. Plain
5/16 bolts are the pivots, small 8-32 screws hold the boards. Nothing is bent, sawn, tapped,
welded or glued. It folds in one piece in six moves.

| file | what it is |
|---|---|
| [guide.pdf](guide.pdf), [guide.html](guide.html) | shopping list with links, cutting, 25 building steps, use, load test, 33 pages |
| [cut/](cut/) | the four cut files in millimetres, and `job.txt`, the words for the shop |
| [parts.csv](parts.csv) | what one machine holds, with prices and links |
| [foot.jpg](foot.jpg) | an open side foot with its lock |

## In numbers

| | |
|---|---|
| One machine with post and spares, before tax, cutting not included | $148.20 |
| of that: two sign blanks | $50.25 |
| bolts, small parts and spares | $33.04 |
| straps, tube, bumpers | $16.73 |
| post for three parcels | $48.18 |
| Pieces to handle | 63 plates, 8 of them small rings, and 152 bolts, nuts, washers, screws and small parts |
| Weight | 3.2 kg |
| Folded | 585 x 350 x 138 mm |
| Goes over with a full 6 L, pushed sideways at its middle, worst pose | about 5 kg; **count on 4.5 kg** |
| The same, built carelessly but with every small screw in | 4.9 to 5.0 kg |
| with soft and loose joints | 4.5 to 4.9 kg, in the thinnest sheet as well 4.0 to 4.5 |
| Heel end of the bottle at a sideways push of 4 kg | 40 to 42 mm |
| Mouth at a sideways push of 4.9 kg | 9 mm Champagne, 12 to 16 mm Bordeaux |
| Strength before a plate stays bent: bottle alone, 4 kg on the heel, hard sideways push | 5.1, 3.0 and 1.7 times |
| Hand on the crank, full 6 L Champagne | 35 N greased, 63 N dry |

Three programs say when it goes over: at 52, 51 and 51 N. The third was written apart from the
other two and had shown that the wooden machine falls at 12 N. Friction, stiffness and play in all
three are partly guesses.

## What to do, in this order

1. Ask the shop whether staff cut aluminum for nothing, and whether they have offcuts of 0.080 in
   5052-H38 or 6061-T6, 24 x 36 and 18 x 18 in. Offcuts in place of both blanks save $81.
2. Buy the three parcels on pages 3 and 4 of the guide. Compare the Bolt Depot cart with $33.04
   and $10.07 post: two of its prices come from search results without a date.
3. Small blank: cut `cut/small_18x18_1_gauges.dxf`, try the gauges, have the kerf corrected, then
   cut `cut/small_18x18_2_plates.dxf`. Build both feet, the front drawer and the lifting screw
   from it. If one of them does not work, only the small blank is lost.
4. Big blank: `cut/big_24x36_1_gauges.dxf`, then `cut/big_24x36_2_plates.dxf`.
5. Build it after the guide, then the load test with a pipe full of sand ($28.84 if none of it is
   at hand), then a bottle.

## What to know before using it

- **Never lean on a bottle in it.** With a full 6 L at rest, 8 to 12 kg straight down on the heel
  end folds the machine.
- Every small screw matters. Without the 20 at the boards, 1 kg on the heel folds it at rest.
  Without the one across each foot it goes over at 4.3 kg.
- Both feet must have clicked in. With one half open it goes over at 1.7 to 2 kg.
- On a smooth table it slides from about 4 kg on, on a wet one from 2 kg. A damp cloth under it is
  a must there.
- Grease the crank. With a dry one, one spot in the feet has no strength to spare.

## Still open

- How the lock of the feet, the slit tube and the crank feel, and how well the boards stay tight
  over the years. Only real parts can show it.
- A full 6 L Champagne at rest folds at 2.25 to 2.5 times its weight; 2.5 was wished.
- The laser or water jet has to hold its kerf within about 0.05 mm. The gauges show it.
- The foam of the box is still drawn for the wooden machine.

## Source

`source.tar.xz` holds the rounds before (`build/m1/` to `build/m4/`), `source-m5.tar.xz` this
machine, `source-carvera.tar.xz` the first one for the Carvera (nine sheets, the yardstick of the
tests), `source-carvera-7.tar.xz` the one on seven sheets, `source-carvera-6.tar.xz` the one on six
with the newest tests. Unpack them in this order, and the one of
[the wooden machine](../order/README.md) at the root of the repository. Start with `build/m5/final/README.md`: every sum, every fault that was tried, how to
run it all again. `build/m5/reports/` has what the checkers found. Folders named there that are
not in the archive were steps on the way.
