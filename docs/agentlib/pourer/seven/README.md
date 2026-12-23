# Seven bolted pourers

**On paper only. Nobody has cut, built or load tested any of these.** Seven ways
to lift a bottle of 750 ml to 6 L over a decanter, all in 1/8 in birch ply and
plain 1x2 pine, bolted without glue. Each one packs into a 24 x 16 in carton.

Open [the comparison page](index.html) in a browser. It is one file and needs
no network. It shows all seven pouring, folding and boxed, with costs, shopping
lists, cut sheets, stick drilling, build steps and the checks each one passed.

## Files

- `cut/<name>.zip`: one DXF per 12 x 24 in sheet (mm, layer CUT; the names on
  layer LABEL are not cut), `sticks.csv` with the holes in the pine, and
  `shopping.csv`. Drawn for ply that measures 3.0 mm. The page says what changes
  for other thicknesses.
- `source.tar.xz`: the scripts and notes behind the drawings, unpacked at the
  root of the repository into `build/`. Start with `build/v6/BRIEF6.md` and
  `build/v6/KIT-NOTES.md`. `build/v6/final.py` repeats the last checks.

## Not ready to cut

The strength checks below hold the feet down on the table, which a real table does
not. The numbers are too good for all seven and have to be run again.

- Walking leg: 1.18 where 1.2 is asked, with a 40 N lean on a full 6 L bottle at
  +10 degrees of tilt.
- Long lever: 1.1 where 1.5 is asked, in the notched edge, with a full 6 L held
  by the catch.

The other five pass every check at five tilts. Only the Pantograph still passes
with its small screws worked loose. A push of 6 to 11 lb from the side tips any
of them with a full 6 L bottle poured out.
