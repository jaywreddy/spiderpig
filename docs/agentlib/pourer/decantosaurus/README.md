# Decantosaurus Rex: the slim folding pourer

**This page is the older machine. The one to build is the small aluminum one in
[`small/`](small/README.md), cut on a Makera Carvera, with its box;
[`metal/`](metal/README.md) is its bigger forerunner.** In the older machine the mouth stays still,
a moving pivot carries the bottle, and a plain bolt holds it. The wooden one of the same kind is in
[`order/`](order/README.md), on hold since 27 December 2026 because it goes over too easily. `box/`
here and `order/box/` are for older machines.

**Do not build this yet.** Nothing has been cut, built or load tested, and one
part is not safe: the wooden catch that stops the crank would probably break if the
crank slips with a full 6 L bottle, and the bottle would fall up to half a metre.
Three brakes were drawn and rejected (24 December 2026). The reason is in the
last section.

One piece, bare wood in one tone, bolted from 1/8 in birch, 1x2 sticks and 5/16
bolts. One crank turns a small gear on each side, joined by a folding bar, and
each drives a big toothed fan that carries the bottle. It folds with one pin.

- `pictures/`: product pictures.
- [`mechanisms/`](mechanisms/README.md): five other ways to lift and hold the bottle, with a
  still or a moving mouth, next to each other.
- [`small/`](small/README.md): the still-mouth machine that folds to 517 x 203 x 137 mm, seven
  sheets, seven kinds of bolts, screws and nuts from one shop, about $152, with cut files, building
  guide and its own printed box with foam (about $69).
- [`metal/`](metal/README.md): the still-mouth machine in flat aluminum, six sheets, about $163,
  with cut files and building guide.
- `box/`: the printed box (`print.pdf`, `print.png`), the start card, the foam cut
  file, and `order.txt` with every field to fill in at the two shops. Order only
  after the machine is built and measured. The machine may still get thicker.
- `source.tar.xz`: drawings, cut files, build guide, checks and the rejected brakes,
  unpacked at the root of the repository into `build/`. Start with
  `build/v9/plain/STATUS.md`. It needs the scripts in the archives of
  [folding](../folding/README.md) and [seven](../seven/README.md) too.

## Computed, not measured

| | |
|---|---|
| Folded | 604 x 324 x 141 mm |
| Weight | 4.1 kg |
| Pieces | 74 plies on seven 12 x 24 in sheets, 16 sticks, 19 bolts |
| Parts | about $147 before tax, shipping of the webbing not included |
| Strength with a full 6 L | 1.78 (1.5 asked for), 1.31 with 4 kg on the heel (1.2) |

The model behind the strength lets the table only push, unlike the numbers of the
earlier pourers.

## What the slip does

- The crank carries up to 5.1 N m from a full 6 L and runs back up to 27 degrees
  before the catch stops it. The blow is 480 to 1240 N on a catch tooth that breaks
  at 330 to 670 N.
- A stronger catch moves the break to the small gears: a tooth of the far gear has
  1.1 to 2.2 times its load in a slip even with a perfect brake at the crank.
- A friction brake lets go when its faces get oily, a strap brake when its straps
  stretch by a millimetre. A winch load brake holds, but does not cure the gears.

## The cure that passed on paper

A bought one-way oil damper (Bansbach FDN-70A-R114, about $34) on the far side,
under a wooden cup gear, so that a fall becomes a slow sinking. `damper/` has the
drawing, the sums and the independent check. It is not in the machine yet.

- **Up to 3 L:** one damper and the stronger catch outline. A slip sinks in 17 to 69
  seconds instead of a third of a second.
- **Full 6 L:** one damper is not enough. A weak, worn one lets the bottle down in
  1.3 seconds, and 2 kg of hand on the crank makes it run away. Two dampers give
  20 seconds, 11 when both are weak and worn, but fold to about 157 mm and are not
  drawn.
- Either way it is proven with sand bags before a bottle goes in.
