"""Known-answer tests for analysis/stats.py. Claude-written, 2026-11-20."""
import math

import numpy as np
import pytest

import stats


def test_clopper_pearson_known_values():
    lo, hi = stats.clopper_pearson(5, 5)
    assert lo == pytest.approx(0.025 ** (1 / 5), abs=1e-6) and hi == 1.0
    lo, hi = stats.clopper_pearson(0, 5)
    assert lo == 0.0 and hi == pytest.approx(1 - 0.025 ** (1 / 5), abs=1e-6)
    lo, hi = stats.clopper_pearson(3, 10)          # published table value
    assert lo == pytest.approx(0.0667, abs=1e-4) and hi == pytest.approx(0.6525, abs=1e-4)
    lo, hi = stats.clopper_pearson(6, 7)
    assert lo == pytest.approx(0.4213, abs=1e-4) and hi == pytest.approx(0.9964, abs=1e-4)


def test_exact_permutation_fully_separated():
    r = stats.perm_test_one_sided([1, 2, 3, 4, 5], [6, 7, 8, 9, 10])
    assert r["method"] == "exact" and r["n_splits"] == 252
    assert r["p"] == pytest.approx(1 / 252)
    r = stats.perm_test_one_sided([6, 7, 8, 9, 10], [1, 2, 3, 4, 5])   # wrong direction
    assert r["p"] == pytest.approx(1.0)


def test_permutation_identical_groups():
    assert stats.perm_test_one_sided([1, 1, 1], [1, 1, 1])["p"] == pytest.approx(1.0)


def test_permutation_monte_carlo_path():
    a = np.arange(20.0)
    r = stats.perm_test_one_sided(a, a + 100, max_exact=10, n_mc=2000)
    assert r["method"] == "monte_carlo" and r["p"] == pytest.approx(1 / 2001)


def test_hedges_g_known_value():
    # means 3 and 5, both variances 2.5: d = -2 / sqrt(2.5), J = 1 - 3 / 31
    g = stats.hedges_g([1, 2, 3, 4, 5], [3, 4, 5, 6, 7])
    assert g == pytest.approx(-2 / math.sqrt(2.5) * (1 - 3 / 31))


def test_bootstrap_constant_and_coverage():
    assert stats.boot_ci([4.0] * 6) == (4.0, 4.0)
    x = np.random.default_rng(1).normal(10, 2, 40)
    lo, hi = stats.boot_ci(x)
    assert lo < x.mean() < hi
    assert stats.boot_ci(x) == stats.boot_ci(x)          # seeded: same interval every time
    lo, hi = stats.boot_ci_diff(x, x + 5)
    assert lo < -5 < hi


def test_summary_worst_is_largest_magnitude():
    s = stats.summary([0.2, -0.9, 0.5])
    assert s["worst"] == -0.9 and s["n"] == 3 and s["median"] == pytest.approx(0.2)
    assert stats.summary([])["n"] == 0
