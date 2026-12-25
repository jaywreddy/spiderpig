# Other mechanisms: still mouth and moving mouth

**On paper only.** Nothing here has been cut, built or load tested. The question
was how to lift, hold and lower a full 6 L bottle so that it cannot fall when the
hand slips off the crank. All numbers are computed unless marked.

![Both kinds next to each other, the red dot is the lip](side-by-side.gif)

If the lip stays at one point, the weight of the bottle has to rise on a circle
around it. No linkage gets round that, so those machines need a hold that is
always on. If the bottle turns near its middle, there is little left to fall, but
the lip sinks.

| | mouth while pouring a 6 L | what holds it | energy that can fall | turns, hand force up | folded, mm | parts |
|---|---|---|---|---|---|---|
| Lamp arm, still mouth | 5 mm | two hidden Tr8x2 screws | 36 J | 29.5, 20 N | 563 x 317 x 149 | $173, $103 of it guessed |
| Curved track, still mouth | 8 mm, wood bending | TOK SR12 clutch, oil damper behind it | 41 J | 1.8, 31 N | 604 x 320 x 148 | $233 |
| Fans and arms made safe, still mouth | 0 mm | two TOK SR12 clutches | 48 J | 3.4, 30 N | 597 x 322 x 142 | $424 |
| Beam engine, moving mouth | sinks 175 mm | friction washers at each side | 8 J | 2, 28 N | 463 x 331 x 126 | $135, $59 of it guessed |
| Fans with the bottle slid forward, moving mouth | sinks 171 mm | leather rings at each side | 8 J | 1.5, 22 N | 612 x 300 x 139 | $140 |

An independent judge ranked the lamp arm first of the still ones and the beam
engine first of the moving ones. A still mouth is what the owner prefers.

The lamp arm was picked and drawn to the end: [the one to order](../order/README.md). The
list below is what was still wrong on this first drawing.

## Before the lamp arm carries a 6 L

- The upper arm is too thin behind the strut bolt: 2.3 times in hand, 1.5 with 40 N
  on the heel. One arm alone must carry the bottle.
- Both struts share one bolt and one shaft. Each needs its own.
- A second hold of another kind on the arm, best the one-way oil damper of the
  curved track.
- The grip passes 27 mm from the front foot, too close for knuckles. 45 mm is wanted.
- An emptied 6 L tips at 14 to 17 N pushed back at the heel, a 750 ml at 12 N
  sideways.
- A bumper at rest and a stop at +20 degrees.
- The frame model that lets the table only push has not been run on it.
- No shop has been found yet for the small mitre gears.
- Then sand bags, never glass first.

## Holding parts that were looked up

- TOK SR12 two-way no-back clutch, 12.5 N m, sold for raising and lowering by hand
  ([data sheet](https://tok-usa.com/products/sr/sr12-series/)). About $55 to $70 by a
  search extract. Shops list only the right-hand one.
- Shutter gears, greenhouse winders and awning gears hold, but their crank turns
  across the frame. Boat and tarp winches are too heavy or not allowed for lifting.
- Other 6 L pourers: [SeNadine](https://senadine-artofwelding.mozello.de/shop/katalog/params/category/181471/item/1048059/)
  (300 EUR) turns near the middle of the bottle, [MagnuMaster](https://magnumaster.at/fr) and
  [Der Ferdl](https://www.derferdl.com/) keep the mouth close to one place with a long screw.

`source.tar.xz` has the drawings, sums, search results and both judgements. Unpack
it at the root of the repository into `build/`, start with `build/v9/mech/BRIEF3.md`.
