"""Revised 30-Nov-2026 Phase 5: K6--K29, state (D, s, y2, y3).

Range and odometry enter once as priors. All corrections are scalar; no
matrix inversion or process noise is used. Tape pair distances are not inputs.
"""
import math

import numpy as np


def initialise(D_r, s_o, sigma_r, sigma_s, first_halfway):
    if len(first_halfway) != 2:
        raise ValueError("Need both side tags in the first halfway frame")
    values = (D_r, s_o, sigma_r, sigma_s, *first_halfway)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Initial data must be finite")
    if not (0 <= s_o < D_r and sigma_r > 0 and sigma_s > 0):
        raise ValueError("Require 0 <= s < D and positive calibrated uncertainties")
    x = np.array([D_r, s_o, *((D_r - s_o) * np.tan(first_halfway))])
    return x, np.diag([sigma_r**2, sigma_s**2, .300**2, .300**2])


def bearing_update(x, P, z, tag, stop, R, gate=3.84):
    """One K11--K24 update; return new state, covariance, diagnostics.

    tag is 2 or 3; stop is 1 (start) or 2 (halfway). Inputs are not mutated.
    R is the variance of a relative bearing in radians squared.
    """
    x, P = np.array(x, dtype=float, copy=True), np.array(P, dtype=float, copy=True)
    if tag not in (2, 3) or stop not in (1, 2):
        raise ValueError("tag must be 2/3 and stop must be 1/2")
    if x.shape != (4,) or P.shape != (4, 4):
        raise ValueError("Expected state (4,) and covariance (4,4)")
    if not (np.isfinite(x).all() and np.isfinite(P).all() and
            math.isfinite(z) and math.isfinite(R) and R > 0 and gate > 0):
        raise ValueError("Require finite data and positive R and gate")
    if not np.allclose(P, P.T, atol=1e-12, rtol=0):
        raise ValueError("Covariance must be symmetric")
    # K11: static prediction x_bar=x, P_bar=P. No Q.
    a = x[0] - (x[1] if stop == 2 else 0.)
    if a <= 0:
        raise ValueError("Tag line must remain in front of the observation point")
    y = x[tag]
    q = a*a + y*y
    h = math.atan2(y, a)
    e = math.atan2(math.sin(z-h), math.cos(z-h))
    H = np.zeros(4)
    H[0], H[tag] = -y/q, a/q
    H[1] = y/q if stop == 2 else 0.
    g = P @ H
    S = float(H @ g + R)
    if S <= 0:
        raise ValueError("Nonpositive innovation variance")
    d2 = e*e/S
    K = g/S
    accepted = d2 <= gate
    old_diag = np.diag(P).copy()
    if accepted:
        x += K*e
        P -= np.outer(g, g)/S
    symmetric = bool(np.allclose(P, P.T, atol=1e-12, rtol=0))
    nonincreasing = bool(np.all(np.diag(P) <= old_diag + 1e-12))
    if not (symmetric and nonincreasing) or np.any(np.diag(P) < -1e-12):
        raise ArithmeticError("K24 covariance check failed")
    return x, P, dict(a=float(a), q=float(q), h=h, e=e, H=H.tolist(),
                     g=g.tolist(), S=S, K=K.tolist(), d2=d2,
                     accepted=accepted, symmetric=symmetric,
                     diagonal_nonincreasing=nonincreasing,
                     state=x.tolist(), sigma=np.sqrt(np.maximum(0, np.diag(P))).tolist())


def distances(x, P):
    """K25--K26, including the shared-scale cross covariance for d23."""
    return {"d12_m": abs(float(x[2])), "d13_m": abs(float(x[3])),
            "d23_m": abs(float(x[2]-x[3])),
            "sigma12_m": math.sqrt(max(0, P[2, 2])),
            "sigma13_m": math.sqrt(max(0, P[3, 3])),
            "sigma23_m": math.sqrt(max(0, P[2, 2]+P[3, 3]-2*P[2, 3]))}


def run_joint_filter(start, halfway, D_r, s_o, sigma_r, sigma_s, sigma_rel):
    """Bursts contain pairs (z2,z3), radians, complete frames only.

    Each real frame is consumed once, start then halfway, tag 2 then tag 3.
    Repeated worked-example passes belong in tests, not real-data estimation.
    """
    if not start or not halfway or not math.isfinite(sigma_rel) or sigma_rel <= 0:
        raise ValueError("Need both bursts and positive relative-bearing noise")
    if any(len(pair) != 2 for burst in (start, halfway) for pair in burst):
        raise ValueError("Each complete frame must contain both relative bearings")
    x, P = initialise(D_r, s_o, sigma_r, sigma_s, halfway[0])
    history = []
    for stop, burst in ((1, start), (2, halfway)):
        for frame, pair in enumerate(burst):
            for tag, z in zip((2, 3), pair):
                x, P, rec = bearing_update(x, P, z, tag, stop, sigma_rel**2)
                history.append(dict(stop=stop, frame=frame, tag=tag, **rec))
    used = [r["d2"] for r in history if r["accepted"]]
    return dict(state=x.tolist(), covariance=P.tolist(), **distances(x, P),
                delta_D_m=float(x[0]-D_r), delta_s_m=float(x[1]-s_o),
                accepted=len(used), rejected=len(history)-len(used),
                mean_accepted_d2=float(np.mean(used)) if used else None,
                history=history)
