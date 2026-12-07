"""The supplied revised Phase 5 handout, p.5 (not the old lecture example)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from joint_ekf import initialise, bearing_update, distances


def example():
    x, P = initialise(2.520, 1.260, .126, .0252,
                      (math.atan2(.6, 1.14), math.atan2(-.45, 1.14)))
    return x, P


def test_full_first_update():
    x, P = example()
    x, P, r = bearing_update(x, P, math.atan2(.6, 2.4), 2, 1, .002**2)
    assert r['q'] == pytest.approx(6.790178, abs=5e-7)
    assert r['h'] == pytest.approx(.257324, abs=5e-7)
    assert r['e'] == pytest.approx(-.012345, abs=5e-7)
    assert r['H'] == pytest.approx([-.097664, 0, .371124, 0], abs=5e-7)
    assert r['g'] == pytest.approx([-.00155052, 0, .03340118, 0], abs=5e-9)
    assert r['S'] == pytest.approx(.01255142, abs=5e-9)
    assert r['K'] == pytest.approx([-.1235, 0, 2.6611, 0], abs=5e-5)
    assert r['d2'] == pytest.approx(.01, abs=.005)
    assert r['accepted'] and r['symmetric'] and r['diagonal_nonincreasing']
    assert x == pytest.approx([2.5215, 1.2600, .6303, -.4974], abs=5e-5)
    assert np.sqrt(P[2, 2]) == pytest.approx(.0334, abs=5e-5)
    assert math.atan2(.6, 2.4)-math.atan2(x[2], x[0]) == pytest.approx(.000028, abs=1e-6)


def test_all_passes_table():
    x, P = example()
    expected = {1: [2.410, 1.270, .051, .602, .015, .450, .012, 1.053, .026],
                10: [2.424, 1.273, .044, .606, .011, .454, .008, 1.060, .020],
                100: [2.424, 1.273, .044, .606, .011, .455, .008, 1.061, .019]}
    for n in range(1, 101):
        for stop, depth in ((1, 2.4), (2, 1.14)):
            for tag, y in ((2, .6), (3, -.45)):
                x, P, rec = bearing_update(x, P, math.atan2(y, depth), tag, stop, .002**2)
                assert rec['symmetric'] and rec['diagonal_nonincreasing']
                assert np.linalg.eigvalsh(P).min() >= -1e-12
        if n in expected:
            d = distances(x, P)
            row = [x[0], x[1], math.sqrt(P[0, 0]), d['d12_m'], d['sigma12_m'],
                   d['d13_m'], d['sigma13_m'], d['d23_m'], d['sigma23_m']]
            assert row == pytest.approx(expected[n], abs=.00051)


def test_rejected_outlier_and_wrapped_innovation():
    x, P = example()
    P *= 1e-6
    z = math.atan2(x[2], x[0])
    after, cov, r = bearing_update(x, P, z+1., 2, 1, 4e-6)
    assert not r['accepted']
    np.testing.assert_array_equal(after, x)
    np.testing.assert_array_equal(cov, P)
    _, _, r = bearing_update(x, P, z+2*math.pi, 2, 1, 4e-6)
    assert r['accepted'] and abs(r['e']) < 1e-12


def test_distance_covariance_cross_term():
    x, P = example()
    P[2, 3] = P[3, 2] = -.01
    assert distances(x, P)['sigma23_m'] == pytest.approx(math.sqrt(.20))
