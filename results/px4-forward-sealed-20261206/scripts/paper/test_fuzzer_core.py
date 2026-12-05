#!/usr/bin/env python3
"""
Unit tests verifying all 5 paper-scale arms:
  Ours (CorpP20 + non-regressive momentum), Abl-HardMin-STL, Abl-Hx-Only, Abl-Bu-Only, Random-Uniform.
"""

from __future__ import annotations

import math
import tempfile
from collections import deque
from pathlib import Path

import numpy as np

from fuzzer_core import (
    GENOME_DIM,
    MOMENTUM_QUEUE_CAP,
    PAPER_ARMS,
    PHYSICAL_BLOCKS,
    CampaignState,
    CorpusEntry,
    cold_start_genomes,
    compute_hx_stl,
    compute_priority_scores,
    genome_delta,
    genome_to_scenario,
    mutate_adaptive_momentum,
    percentile_ranks,
    select_parent,
    should_push_momentum,
    wrap_and_clip_genome,
)


def test_five_arms_priority_and_hardmin_ablation() -> None:
    assert PAPER_ARMS == ("Ours", "Abl-HardMin-STL", "Abl-Hx-Only", "Abl-Bu-Only", "Random-Uniform")
    assert math.isclose(compute_hx_stl(0.80, 0.80), 0.10, abs_tol=1e-9)
    assert math.isclose(compute_hx_stl(0.80, 0.50), 0.30 + 0.25, abs_tol=1e-9)
    assert math.isclose(compute_hx_stl(0.80, -1.0), 1.80 + 1.00, abs_tol=1e-9)

    # Hard-min masking scenario:
    #   c_clean : rho_C=0.80, rho_N=0.80 (theta=0.80 dominant), secondary modalities unchanged -> H_x=0.00, H_x_stl=0.10
    #   c_masked: rho_C=0.80, rho_N=0.80 (theta=0.80 dominant), BUT omega & z degraded heavily -> H_x=0.45, H_x_stl=0.10 (MASKED!)
    c_clean = CorpusEntry(1, "clean", np.zeros(GENOME_DIM), "PASS", 0.80, 0.80, 0.20, 0.00, compute_hx_stl(0.80, 0.80), None, 0)
    c_masked = CorpusEntry(2, "masked", np.zeros(GENOME_DIM), "PASS", 0.80, 0.80, 0.55, 0.45, compute_hx_stl(0.80, 0.80), None, 0)

    # Abl-HardMin-STL sees a tie [0.5, 0.5] (100% blind to secondary degradation!)
    f_stl, _, _, _ = compute_priority_scores([c_clean, c_masked], "Abl-HardMin-STL")
    assert np.allclose(f_stl, [0.5, 0.5])
    # Abl-Hx-Only and Ours immediately rank c_masked = 1.0 over c_clean = 0.0!
    f_hx, _, _, _ = compute_priority_scores([c_clean, c_masked], "Abl-Hx-Only")
    f_ours, _, _, w_ours = compute_priority_scores([c_clean, c_masked], "Ours")
    assert np.allclose(f_hx, [0.0, 1.0])
    assert np.allclose(w_ours, [0.35, 0.35])
    assert np.allclose(f_ours, [0.0, 1.0])

    # CorpP20 auto-shuts off at rho_min <= 0.20 so low-speed high-Bu trap gets ZERO boost
    c_trap = CorpusEntry(3, "trap", np.zeros(GENOME_DIM), "PASS", 0.85, 0.76, 0.70, 0.05, compute_hx_stl(0.85, 0.76), None, 0)
    c_front = CorpusEntry(4, "front", np.zeros(GENOME_DIM), "PASS", 0.70, 0.18, 0.48, 0.90, compute_hx_stl(0.70, 0.18), None, 2)
    f_o2, _, _, w2 = compute_priority_scores([c_clean, c_trap, c_front], "Ours")
    f_h2, _, _, _ = compute_priority_scores([c_clean, c_trap, c_front], "Abl-Hx-Only")
    assert np.allclose(w2, [0.0, 0.0, 0.0])
    assert np.allclose(f_o2, f_h2)

    # Fail policy keep + 1[rho_N > 0]
    c_fail = CorpusEntry(5, "fail", np.zeros(GENOME_DIM), "FAILURE", 0.70, -0.20, 0.90, 3.0, compute_hx_stl(0.70, -0.20), "z_K2", 1)
    f_o3, _, _, w3 = compute_priority_scores([c_clean, c_trap, c_fail], "Ours")
    assert np.allclose(w3, [0.0, 0.0, 0.0])
    assert math.isclose(f_o3[2], 1.0 / 1.25, abs_tol=1e-9)

    # Abl-Bu-Only ranks purely by B_u / (1 + 0.25*n_sel)
    f_bu, _, bt, _ = compute_priority_scores([c_clean, c_trap, c_fail], "Abl-Bu-Only")
    assert np.allclose(bt, [0.0, 0.5, 1.0])
    assert np.allclose(f_bu, [0.0, 0.5, 1.0 / 1.25])


def test_momentum_rules_all_arms() -> None:
    par = CorpusEntry(1, "p", np.zeros(GENOME_DIM), "PASS", 0.80, 0.50, 0.40, 0.30, compute_hx_stl(0.80, 0.50), None)
    # Ours: non-regressive purity
    assert should_push_momentum("Ours", par, 0.31, 0.40, 0.30, "PASS", 0.50, 0.10) == (True, "Hx")
    assert should_push_momentum("Ours", par, 0.29, 0.40, 0.30, "PASS", 0.48, 0.10) == (True, "Hx")
    assert should_push_momentum("Ours", par, 0.28, 0.40, 0.50, "PASS", 0.54, 0.45) == (True, "Bu_guarded")
    assert should_push_momentum("Ours", par, 0.02, 0.10, 0.90, "PASS", 0.83, 0.50)[0] is False  # reverse-to-safety rejected!
    assert should_push_momentum("Ours", par, 0.28, 0.40, 0.60, "PASS", 0.51, 0.24)[0] is False  # rho_min <= 0.25 rejected!
    assert should_push_momentum("Ours", par, 9.9, 9.9, 9.9, "INVALID", -1.0, 0.50)[0] is False

    # Abl-HardMin-STL: strictly H_x_stl improvement
    assert should_push_momentum("Abl-HardMin-STL", par, 0.99, par.H_x_stl, 0.99, "PASS", 0.50, 0.50)[0] is False
    assert should_push_momentum("Abl-HardMin-STL", par, 0.01, par.H_x_stl + 0.05, 0.10, "PASS", 0.45, 0.50) == (True, "Hx_stl")

    # Abl-Hx-Only & Abl-Bu-Only
    assert should_push_momentum("Abl-Hx-Only", par, 0.35, 0.01, 0.10, "PASS", 0.50, 0.50) == (True, "Hx")
    assert should_push_momentum("Abl-Hx-Only", par, 0.25, 0.99, 0.99, "PASS", 0.50, 0.50)[0] is False
    assert should_push_momentum("Abl-Bu-Only", par, 0.01, 0.01, 0.45, "PASS", 0.80, 0.50) == (True, "Bu")


def test_adaptive_momentum_and_checkpoint() -> None:
    rng = np.random.default_rng(20261205)
    u = np.full(GENOME_DIM, 0.5)
    q: deque[np.ndarray] = deque(maxlen=MOMENTUM_QUEUE_CAP)
    for rho_n, lo, hi in [(0.75, 0.25, 0.35), (0.30, 0.15, 0.22), (0.05, 0.08, 0.12)]:
        for _ in range(40):
            ch, m = mutate_adaptive_momentum(u, rho_n, q, rng)
            assert m["n_blocks"] in (2, 3) and lo - 1e-9 <= m["sigma"] <= hi + 1e-9
            assert np.all((ch >= 0.0) & (ch <= 1.0))

    for _ in range(20):
        q.append(np.full(GENOME_DIM, 0.03))
    assert len(q) == 16
    n_mom = sum(mutate_adaptive_momentum(u, 0.55, q, rng)[1]["op"] == "momentum" for _ in range(1000))
    assert 300 <= n_mom <= 400

    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "ckpt.json"
        st = CampaignState("mc_raptor", "Abl-HardMin-STL", 202612051, 30)
        st.corpus.append(CorpusEntry(1, "I01", u, "PASS", 0.85, 0.80, 0.3, 0.05, compute_hx_stl(0.85, 0.80), None, 2))
        st.momentum_queue.append(np.full(GENOME_DIM, 0.04))
        st.save(p, rng)
        nxt = rng.random()
        st2, rng2 = CampaignState.load(p)
        assert math.isclose(rng2.random(), nxt, abs_tol=1e-15)
        assert math.isclose(st2.corpus[0].H_x_stl, compute_hx_stl(0.85, 0.80), abs_tol=1e-12)


if __name__ == "__main__":
    test_five_arms_priority_and_hardmin_ablation()
    test_momentum_rules_all_arms()
    test_adaptive_momentum_and_checkpoint()
    print("ALL 5-ARM PAPER FUZZER UNIT TESTS PASSED!", flush=True)
