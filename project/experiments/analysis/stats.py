"""Statistics for the report (EV-1, EV-2, AC-4), numpy only (no scipy in the image).

Claude-written, 2026-11-20. The methods follow localization/scripts/phase1_analysis.py:
percentile bootstrap with 20 000 resamples, exact permutation test, Hedges' g.
"""
from __future__ import annotations

import itertools
import math

import numpy as np

B = 20000
SEED = 1201     # analysis seed, fixed before the real runs


def rng(seed: int = SEED) -> np.random.Generator:
    return np.random.default_rng(seed)


def boot_ci(x, stat=np.mean, b: int = B, seed: int = SEED, level: float = 0.95) -> tuple[float, float]:
    """Percentile bootstrap interval of stat(x)."""
    x = np.asarray(x, float)
    if x.size == 0:
        return (math.nan, math.nan)
    g = rng(seed)
    idx = g.integers(0, x.size, size=(b, x.size))
    s = stat(x[idx], axis=1)
    a = (1 - level) / 2 * 100
    lo, hi = np.percentile(s, [a, 100 - a])
    return float(lo), float(hi)


def boot_ci_diff(a, b_, b: int = B, seed: int = SEED, level: float = 0.95) -> tuple[float, float]:
    """Percentile bootstrap interval of mean(a) - mean(b), resampling each group on its own."""
    a, b_ = np.asarray(a, float), np.asarray(b_, float)
    g = rng(seed)
    sa = a[g.integers(0, a.size, size=(b, a.size))].mean(axis=1)
    sb = b_[g.integers(0, b_.size, size=(b, b_.size))].mean(axis=1)
    lo, hi = np.percentile(sa - sb, [(1 - level) / 2 * 100, 100 - (1 - level) / 2 * 100])
    return float(lo), float(hi)


def summary(x) -> dict:
    """EV-1: n, mean, median, worst (largest absolute value) and the 95 % bootstrap CI of the mean."""
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return {"n": 0, "mean": math.nan, "median": math.nan, "worst": math.nan,
                "ci_low": math.nan, "ci_high": math.nan}
    lo, hi = boot_ci(x)
    return {"n": int(x.size), "mean": float(x.mean()), "median": float(np.median(x)),
            "worst": float(x[np.argmax(np.abs(x))]), "ci_low": lo, "ci_high": hi}


def perm_test_one_sided(a, b_, max_exact: int = 200000, n_mc: int = 100000, seed: int = SEED) -> dict:
    """P(mean(A*) - mean(B*) <= observed) under random relabelling; H1: A smaller than B.

    Exact over every split when the number of splits is small (5 + 5 = 252), Monte
    Carlo (with the +1 correction) otherwise."""
    a, b_ = np.asarray(a, float), np.asarray(b_, float)
    pool, na = np.concatenate([a, b_]), a.size
    obs = a.mean() - b_.mean()
    total = pool.sum()
    n_splits = math.comb(pool.size, na)
    if n_splits <= max_exact:
        count = 0
        for idx in itertools.combinations(range(pool.size), na):
            sa = pool[list(idx)].sum()
            count += (sa / na - (total - sa) / (pool.size - na)) <= obs + 1e-12
        return {"p": count / n_splits, "method": "exact", "n_splits": n_splits, "observed_diff": float(obs)}
    g = rng(seed)
    count = 0
    for _ in range(n_mc):
        p = g.permutation(pool)
        count += (p[:na].mean() - p[na:].mean()) <= obs + 1e-12
    return {"p": (count + 1) / (n_mc + 1), "method": "monte_carlo", "n_splits": n_mc, "observed_diff": float(obs)}


def hedges_g(a, b_) -> float:
    """Standardized mean difference (a - b) with the small-sample correction J."""
    a, b_ = np.asarray(a, float), np.asarray(b_, float)
    na, nb = a.size, b_.size
    sp = math.sqrt(((na - 1) * a.var(ddof=1) + (nb - 1) * b_.var(ddof=1)) / (na + nb - 2))
    j = 1 - 3 / (4 * (na + nb) - 9)
    return float((a.mean() - b_.mean()) / sp * j)


def binom_cdf(k: int, n: int, p: float) -> float:
    if p <= 0:
        return 1.0
    if p >= 1:
        return 1.0 if k >= n else 0.0
    return float(sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(0, k + 1)))


def _bisect(f, lo: float = 0.0, hi: float = 1.0, it: int = 200) -> float:
    for _ in range(it):
        mid = (lo + hi) / 2
        if f(mid):
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def clopper_pearson(k: int, n: int, level: float = 0.95) -> tuple[float, float]:
    """Exact binomial interval for k successes in n trials (inverting the binomial tails)."""
    a = 1 - level
    if n == 0:
        return (0.0, 1.0)
    lower = 0.0 if k == 0 else _bisect(lambda p: 1 - binom_cdf(k - 1, n, p) < a / 2)
    upper = 1.0 if k == n else _bisect(lambda p: binom_cdf(k, n, p) > a / 2)
    return float(lower), float(upper)
