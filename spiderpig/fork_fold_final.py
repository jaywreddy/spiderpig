"""Fork fold, final: the folded drive re-sized for a 1,500 N cap (council P5,
build/fork/fold/council-structure.md: no margin at 1,350 N, the cap rounded down).

`FINAL` is `fork_fold_oiled.OILED` with the cap, the bolt grades and the governing
dimensions changed (`dataclasses.replace`); rolling shear 1.64 MPa, the guard 12 mm over the
swing and the dropped pawl stay FOLD's (`fork_fold_structure.FOLD`). 1,500 N covers the
oiled trip's own 1,351.6 N with about 11 % to spare. This reserve is available only once. Do not use a
lower-friction lubricant or rely on spare torque to cover a bypass.

    from spiderpig import fork_fold_final as F
    from spiderpig import fork_fold_structure as drive
    drive.faults(spec=F.FINAL); drive.size(F.FINAL)
    F.report()          # drive.report at the spec, plus the OILED and FOLD comparison

Numbers and decisions: build/fork/fold/final.md (`python -m spiderpig.fork_fold_final`
writes build/fork/fold/final.json).
"""
from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

from spiderpig import fork_fold_oiled as oiled
from spiderpig import fork_fold_structure as drive

CAP = 1500.0           # N: over the oiled trip's 1351.6 N and the lubricated 1.50 kN bound
OUT = Path("build/fork/fold")

FINAL = replace(
    oiled.OILED, cap=CAP,
    grades=(("lip", "G2"), ("plain_lip", "G2"), ("X", "G5"), ("K", "G5"), ("O2", "G8")),
    bell_half=32.0, rib_top=65.0, column_x=(208.0, 288.0), tie_body=(205.0, 292.0),
    fork_broad=88.0, post_inner_from=27.0,
    note="1500 N final cap, re-sized")


def report(spec=FINAL):
    rep = drive.report(spec=spec)
    rep["oiled_area_m2"] = round(drive.area_m2(oiled.OILED), 4)
    rep["fold_area_m2"] = round(drive.area_m2(drive.FOLD), 4)
    rep["changed_vs_oiled"] = drive.compare(spec, oiled.OILED)
    rep["changed_vs_fold"] = drive.compare(spec, drive.FOLD)
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fork fold: the 1500 N final structure report")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    rep = report()
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "final.json").write_text(json.dumps(rep, indent=1, default=str))
    print(json.dumps({k: rep[k] for k in ("cap_N", "min_jam_sf", "weakest_jam",
                                          "min_sf_by_case", "faults", "area_m2",
                                          "oiled_area_m2", "fold_area_m2", "area_m2_merged",
                                          "cut_m", "grades")}, indent=1, default=str))
    return 1 if rep["faults"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
