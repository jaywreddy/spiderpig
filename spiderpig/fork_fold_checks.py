"""Re-evaluate the assembled Fork rather than combining each arm's minima."""
from __future__ import annotations

import math

from spiderpig import fork_fold_balance as balance
from spiderpig import fork_fold_seats as seats
from spiderpig import fork_fold_strength as strength
from spiderpig import fork_fold_structure as drive
from spiderpig import fork_merged as merged
from spiderpig import fork_merged_checks as path
from spiderpig import fork_merged_collar as collar
from spiderpig import fork_merged_drive as wheel
from spiderpig import fork_merged_export as export
from spiderpig import fork_merged_fit as fit

# The bridge and seat geometry, the wheel rim, and the stability model change.
# Keep both runners' socket and joint checks, independent of bridge design.
REPLACED = {"Machine", "Landing bridge", "Stretcher bridge", "Base bridge", "Rear saddle"}


def wheel_rows(cap):
    """Key and thrust land. The free wheel has its own spinner and seat checks."""
    rows = [r for r in wheel.checks() if r.part == "Drive wheel"
            and r.check.startswith("keyed nut")]
    area = math.pi / 4 * (wheel.SAE_12[0]**2 - max(13.5, wheel.SAE_12[1])**2)
    for case, load in {**path.CASES, "jam": cap}.items():
        rows.append(path._row("Thrust land", "plain annulus under SAE washer (MPa)", case,
                              load / area, "face", source="fold"))
    return rows


def evaluate(v, machine, base, release, spec=drive.FOLD):
    with drive.evaluating(spec) as cap:
        calculation = path.evaluate(v)
        rows = [r for r in calculation["rows"] if r.part not in REPLACED]
        rows += strength.rows(v, cap)
        rows += seats.checks(v, cap) + collar.checks(v) + wheel_rows(cap)
        rows += balance.checks(machine) + base(machine) + release()
        fits = fit.fit(v)
        faults = export.screen(rows) + fit.faults(fits)
        faults += merged.seat_faults(v)
        faults += [f"{key}: {val}" for key, val in merged.fabrication_faults(v).items()]
        faults += [str(rule) for rule in calculation["rules"] if not rule[-1]]
        faults += [str(stale) for stale in calculation["stale"]]
        faults += collar.faults(next(p.poly for p in v.profiles if p.key == "collar"))
    rows = [r if isinstance(r, path.Row) else path.Row(
        r.part, r.check, r.case, r.demand, r.allow, "fold", "inherited") for r in rows]
    return rows, faults, fits
