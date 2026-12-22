"""Five-body release and landing model. SI units, lowering positive, angles at rod.

Tray, rod, hex discs, crank and sprag race have separate inertias. The hand
tracks a speed ramp, limited to 120 N at the knob. Only the rubber pads act
directly on the load. Stiffness, damping, play and gyration are estimates.
"""

from __future__ import annotations

from itertools import product
from typing import NamedTuple

import numpy as np

from .loads import BAND, DIFFERENTIAL, STICTION, TB, TC, Stroke, corked, mass_points


class Peak(NamedTuple):
    link: float
    post: float
    six_litre: float


def curves(s: Stroke, key: str):
    d = s.d
    points = mass_points(d)

    def inertia(frame):
        return 1.25e-6 * sum(m * (x * x + y * y) for m, x, y, _ in points[frame])

    w, u, v = corked(key, 0)
    m = w / d.G
    bottle = m * ((u * u + v * v) * 1e-6 + (0.076 * m**0.32) ** 2)
    tr = s.ratio / d.RED
    moment = np.maximum.reduce(
        [a[:, 0] * s.x(a[:, 1], a[:, 2]) for (k, _), a in s.cases.items() if k == key]
    )
    gravity = (s.high + (moment + s.empty - s.maximum) * tr) / 1000
    return gravity, (inertia("tray") + bottle) * tr**2 + inertia("arm") / d.RED**2


def sweep(
    s: Stroke,
    *,
    single: bool = False,
    modes: tuple[str, ...] = ("release", "stop", "pads", "top"),
) -> dict[tuple[str, float], Peak]:
    """Sweep correlated settings, two gear stiffnesses and lash, both large bottles."""
    lever = next(h["position"][0][0] for h in s.d.HARDWARE if h["key"] == "pads") / 1000
    # Vertices of the two individual ±10% bands intersected with the
    # ±7% relative band, together with the common nominal setting.
    lo, hi = 1 - BAND, 1 + BAND
    settings = [
        (lo, lo),
        (1.0, 1.0),
        (hi, hi),
        (lo, lo * (1 + DIFFERENTIAL)),
        (hi, hi * (1 - DIFFERENTIAL)),
        (lo / (1 - DIFFERENTIAL), lo),
        (hi / (1 + DIFFERENTIAL), hi),
    ]
    axes: list[tuple] = []
    for mode, sign in (
        ("release", 1),
        ("release", -1),
        ("stop", 1),
        ("stop", -1),
        ("pads", 1),
        ("top", -1),
    ):
        if mode not in modes:
            continue
        landing = mode in ("pads", "top")
        axes.extend(
            product(
                [mode],
                [sign],
                s.d.SIX,
                [0.3, 0.7, 1.0, 1.5],
                range(len(settings)),
                [1.0, STICTION],
                [4300.0, 12900.0],
                [2.0] if landing else [0.0, 2.0],
                [0.03, 0.1] if mode == "stop" else [0.0],
                [60.0, 120.0, 250.0, 300.0] if mode == "pads" else [0.0],
                [0.0, 0.12] if mode == "pads" else [0.12],
                [False, True] if mode == "top" else [False],
            )
        )
    if single:
        axes = [("release", 1, "methuselah", 1.0, 2, 1.15, 12900.0, 2.0, 0.0, 0.0, 0.12, False)]
    mode, sign, key, speed, f, sf, k, play, dur, rate, eps, reverse = map(
        np.array, zip(*axes, strict=True)
    )
    w = sign * speed * 2 * np.pi
    theta = s.angles * s.d.RED
    top = theta[-1]
    # Reference runs target the worst tilt at 8.09 rod radians, 0.31 s into motion.
    start = np.select([mode == "pads", mode == "top"], [0.2 * w, top + 0.2 * w], 8.09 + 0.31 * w)
    tr = np.interp(start, theta, s.ratio) / s.d.RED
    kd = k * tr**2
    tables = [(key == b, *curves(s, b)) for b in np.unique(key)]
    gravity = np.empty_like(w)
    jl = np.empty_like(w)
    for mask, g, j in tables:
        jl[mask] = np.interp(start[mask], theta, j)
        gravity[mask] = np.interp(start[mask], theta, g)
    js, jb, jc, jr = 1.5e-4, 3e-5, 1.5e-3, 1e-4
    cd = 0.06 * np.sqrt(kd * jl * (js + jc) / (jl + js + jc))
    sprag_play = np.radians(play)
    half_hex = np.radians(3.0) / 2
    beta = np.radians(0.5)
    kt = 4000.0
    fb_set, fc_set = np.array(settings)[f].T
    brake, clutch = TB / 2000 * fb_set / sf, TC / 1000 * fc_set / sf
    kp = rate * 2000 * lever**2
    release = np.where((mode == "pads") | (mode == "top"), 0.5, 0.4)
    held = (dur > 0) | reverse
    dt = 2e-5

    def face(z, v, kinetic):
        # Elastic bristle displacement capped by Stribeck friction.
        limit = kinetic * (1 + (sf - 1) * np.exp(-((v / 0.03) ** 2)))
        z = np.clip(z + v * dt, -limit / kt, limit / kt)
        return z, np.clip(kt * z + 0.002 * v, -limit, limit)

    ql = beta + gravity / kd
    za = zb = gravity / (2 * kt)
    qs, qb, qc, qr, wl, ws, wb, wc, wr, lock, zc, ref, link, post, pads = np.zeros((15, len(w)))
    for i in range(int((0.65 if single else 1.0) / dt)):
        t = i * dt
        target = w * min(1.0, max(0.0, (t - 0.05) / 0.08))
        target *= 1 - np.clip((t - 0.4) / np.where(dur > 0, dur, 1.0), 0, 1) * (dur > 0)
        target *= 1 - 2 * reverse * min(1.0, max(0.0, (t - 0.5) / 0.06))
        ref += target * dt
        hand = np.clip(40 * (ref - qc) + target - wc, -21.6, 21.6)
        hand *= np.where(held, 1, 1 - np.clip((t - release) / 0.01, 0, 1))
        x = ql - qs
        spring = kd * (x - np.clip(x, -beta, beta)) + cd * (wl - ws) * (abs(x) > beta)
        u = start - ql
        for mask, g, _ in tables:
            gravity[mask] = np.interp(u[mask], theta, g)
        mesh = eps * abs(spring) * np.tanh(wl / 0.02)
        # Late pad contact, 0.15 degrees beyond rest. Rim stops 0.019 rad later at arm.
        compression = -u * tr - np.radians(0.15)
        pad = np.where(compression > 0, kp * (compression + 0.004 * np.maximum(wl * tr, 0)), 0)
        us = start - qs
        rim = 3000 * (us - np.clip(us, -0.019 * s.d.RED, top)) - 0.5 * ws * (
            (us < -0.019 * s.d.RED) | (us > top)
        )
        za, fa = face(za, ws - wr, brake)
        zb, fb = face(zb, wb - wr, brake)
        zc, fc = face(zc, wc - wb, clutch)
        x = qb - qs
        spline = kt * (x - np.clip(x, -half_hex, half_hex)) + 0.05 * (wb - ws) * (abs(x) > half_hex)
        lock = np.minimum(lock, qr + sprag_play)
        arm = np.maximum(0, 3000 * (qr - lock) + 0.03 * wr) * (qr > lock)
        drag = 0.03 * (lock - qr >= sprag_play - 1e-9) * (wr < 0)
        wl += dt * (gravity - spring - mesh - pad * tr) / jl
        ws += dt * (spring + rim - fa + spline) / js
        wb += dt * (fc - fb - spline) / jb
        wc += dt * (hand - fc) / jc
        wr += dt * (fa + fb - arm + drag) / jr
        ql += dt * wl
        qs += dt * ws
        qb += dt * wb
        qc += dt * wc
        qr += dt * wr
        if t > 0.12:
            link = np.maximum(link, abs(spring))
            post = np.maximum(post, arm)
            pads = np.maximum(pads, pad / lever)
    out = {}
    for name, rps in sorted(set(zip(mode, speed, strict=True))):
        m = (mode == name) & (speed == rps)
        out[str(name), float(rps)] = Peak(
            float(link[m].max()),
            float(post[m].max()),
            float(pads[m].max()),
        )
    return out
