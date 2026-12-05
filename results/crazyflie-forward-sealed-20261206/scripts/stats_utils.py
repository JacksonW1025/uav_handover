#!/usr/bin/env python3
"""
Statistical utilities (numpy + stdlib math only, zero scipy dependency):
- Mann-Whitney U two-sided p-value (tie-corrected normal approx) + Vargha-Delaney A12
- Wilcoxon signed-rank test for paired multi-seed runs
- Spearman rank correlation & AUROC
- Deterministic paired seeding via hashlib
"""
from __future__ import annotations

import hashlib
import math
from typing import Iterable, List, Tuple

import numpy as np


def det_seed(seed: int, tag: str) -> int:
    h = int(hashlib.md5(f"{tag}:{seed}".encode()).hexdigest()[:8], 16)
    return seed * 100003 + (h % 99991)


def rankdata_average(x: np.ndarray) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    n = len(x)
    order = np.argsort(x, kind="mergesort")
    ranks = np.empty(n, dtype=float)
    i = 0
    while i < n:
        j = i
        while j + 1 < n and x[order[j + 1]] == x[order[i]]:
            j += 1
        avg_r = 0.5 * (i + j) + 1.0
        ranks[order[i : j + 1]] = avg_r
        i = j + 1
    return ranks


def rank_norm(vals: List[float]) -> List[float]:
    """Map values to [0, 1] via average-tie rank normalization."""
    n = len(vals)
    if n <= 1:
        return [1.0] * n
    r = rankdata_average(np.asarray(vals, dtype=float))
    return ((r - 1.0) / (n - 1.0)).tolist()


def mann_whitney_a12(a: Iterable[float], b: Iterable[float]) -> Tuple[float, float]:
    """Return (A12_a_gt_b, two_sided_p_value)."""
    xa = np.asarray(list(a), dtype=float)
    xb = np.asarray(list(b), dtype=float)
    na, nb = len(xa), len(xb)
    if na == 0 or nb == 0:
        return 0.5, 1.0
    combined = np.concatenate([xa, xb])
    ranks = rankdata_average(combined)
    ra = float(np.sum(ranks[:na]))
    ua = ra - na * (na + 1) / 2.0
    a12 = ua / (na * nb)

    # Tie correction for variance of U
    n = na + nb
    _, counts = np.unique(combined, return_counts=True)
    tie_term = float(np.sum(counts * (counts * counts - 1)))
    var_u = (na * nb / 12.0) * ((n + 1.0) - tie_term / (n * (n - 1.0))) if n > 1 else 0.0
    if var_u <= 1e-12:
        return float(a12), 1.0
    mean_u = 0.5 * na * nb
    z = (abs(ua - mean_u) - 0.5) / math.sqrt(var_u)
    z = max(0.0, z)
    p = math.erfc(z / math.sqrt(2.0))
    return float(a12), float(p)


def wilcoxon_paired_p(a: Iterable[float], b: Iterable[float]) -> float:
    """Two-sided Wilcoxon signed-rank p-value (normal approx on non-zero diffs)."""
    xa = np.asarray(list(a), dtype=float)
    xb = np.asarray(list(b), dtype=float)
    d = xa - xb
    d = d[np.abs(d) > 1e-12]
    n = len(d)
    if n < 5:
        return 1.0
    r = rankdata_average(np.abs(d))
    w_plus = float(np.sum(r[d > 0]))
    mean_w = n * (n + 1.0) / 4.0
    var_w = n * (n + 1.0) * (2.0 * n + 1.0) / 24.0
    z = max(0.0, abs(w_plus - mean_w) - 0.5) / math.sqrt(var_w)
    return float(math.erfc(z / math.sqrt(2.0)))


def spearman_corr(x: np.ndarray, y: np.ndarray) -> float:
    if len(x) < 5 or np.std(x) < 1e-12 or np.std(y) < 1e-12:
        return 0.0
    rx = rankdata_average(x)
    ry = rankdata_average(y)
    return float(np.corrcoef(rx, ry)[0, 1])


def summarize_vec(vals: Iterable[float]) -> dict:
    arr = np.asarray(list(vals), dtype=float)
    return {
        "mean": float(np.mean(arr)),
        "median": float(np.median(arr)),
        "std": float(np.std(arr)),
        "q25": float(np.percentile(arr, 25)),
        "q75": float(np.percentile(arr, 75)),
    }
