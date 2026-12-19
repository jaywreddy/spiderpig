"""Fork fold, oiled: the folded drive re-sized for a 1,350 N cap with "lubricated" as the
only condition (build/fork/fold/friction-review.md: the handwheel shear limiter's upper
bound with a light-oiled screw, K >= 1.04 mm/N, trip <= 1.34 N m).

`OILED` is `fork_fold_structure.FOLD` with the cap, the bolt grades and the governing
dimensions changed (`dataclasses.replace`); everything else (rolling shear 1.64 MPa, the
guard 12 mm over the swing, the pawl dropped) is FOLD's. The keyed tray hold is integrated
separately and is not part of this spec.

    from spiderpig import fork_fold_oiled as O
    from spiderpig import fork_fold_structure as drive
    drive.variant(O.OILED); drive.faults(spec=O.OILED); drive.size(O.OILED)
    O.report()          # drive.report at the spec, plus the FOLD comparison

Numbers and decisions: build/fork/fold/oiled.md (`python -m spiderpig.fork_fold_oiled`
writes build/fork/fold/oiled.json).
"""
from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

from spiderpig import fork_fold_structure as drive

CAP = 1350.0           # N: 1.34 N m trip x 1.045 / K 1.036 mm/N (friction-review.md)
OUT = Path("build/fork/fold")

OILED = replace(
    drive.FOLD, cap=CAP,
    grades=(("lip", "G2"), ("plain_lip", "G2"), ("X", "G2"), ("K", "G5"), ("O2", "G5")),
    bell_half=29.0, rib_top=59.0, column_x=(208.0, 283.0), tie_body=(205.0, 286.0),
    fork_tenon_plies=(0, 1, 4, 5), fork_broad=80.0, post_inner_from=55.0,
    note="1350 N oiled cap, re-sized")


def report(spec=OILED):
    rep = drive.report(spec=spec)
    rep["fold_area_m2"] = round(drive.area_m2(drive.FOLD), 4)
    rep["fold_cut_m"] = round(drive.cut_m(drive.FOLD), 2)
    rep["changed_vs_fold"] = drive.compare(spec, drive.FOLD)
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fork fold: the 1350 N oiled structure report")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    rep = report()
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "oiled.json").write_text(json.dumps(rep, indent=1, default=str))
    print(json.dumps({k: rep[k] for k in ("cap_N", "min_jam_sf", "weakest_jam",
                                          "min_sf_by_case", "faults", "area_m2",
                                          "fold_area_m2", "area_m2_merged", "cut_m",
                                          "fold_cut_m", "grades")}, indent=1, default=str))
    return 1 if rep["faults"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
