#!/usr/bin/env python3
"""
Unit tests verifying Phase 2 locked specification:
  - LHS4 quartile stratification & exact 2xK1 + 2xK2 balance
  - rank_K(e_late) same-topology ranking & < 3 fallback
  - ICov2 non-suppressive additive novelty formula (beta_cov in [0.15, 0.50], n_cell increment, fail_policy=keep)
  - Non-regressive momentum purity (0% reverse-to-safety)
  - Monotone order-preserving hard_fail e_late padding (never 0)
  - 16-cell interface descriptor incl. asym_bin RMS norm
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
    PHASE2_SEEDS,
    CampaignState,
    CorpusEntry,
    compute_priority_scores,
    generate_lhs4_genomes,
    genome_to_scenario,
    mutate_adaptive_momentum,
    percentile_ranks,
    rank_k_e_late,
    should_push_momentum,
)
from oracle_and_extract import compute_interface_cell, compute_non_contraction_features


def test_lhs4_stratification_and_k_balance() -> None:
    for seed in PHASE2_SEEDS:
        gs = generate_lhs4_genomes(seed)
        assert len(gs) == 4
        arr = np.stack(gs, axis=0)
        assert arr.shape == (4, GENOME_DIM)
        # Every single dimension must hit all 4 quartiles {0, 1, 2, 3}
        for d in range(GENOME_DIM):
            qs = sorted(int(min(3, math.floor(v * 4.0))) for v in arr[:, d])
            assert qs == [0, 1, 2, 3], f"Dim {d} quartiles {qs} not stratified!"
        # Dim 7 (u_k_sw): strictly 2 x K=1 (<0.5) and 2 x K=2 (>=0.5)
        ks = [genome_to_scenario("mc_raptor", u, f"p{i}", 100 + i)["k_switches"] for i, u in enumerate(gs)]
        assert ks.count(1) == 2 and ks.count(2) == 2


def test_rank_k_e_late_same_topology_and_fallback() -> None:
    # Case 1: Both K=1 (n=3) and K=2 (n=3) have >= 3 samples -> ranked strictly inside each K group!
    # K=2 values [0.80, 0.90, 1.00] are ALL larger than K=1 [0.10, 0.20, 0.30], yet inside K=1, 0.30 gets rank 1.0!
    el = np.array([0.10, 0.20, 0.30, 0.80, 0.90, 1.00])
    kv = np.array([1, 1, 1, 2, 2, 2])
    rk = rank_k_e_late(el, kv)
    assert np.allclose(rk, [0.0, 0.5, 1.0, 0.0, 0.5, 1.0])

    # Case 2: K=2 has only 2 samples (<3) -> K=2 falls back to global rank, K=1 (n=3) ranked within K=1!
    el2 = np.array([0.10, 0.20, 0.30, 0.80, 0.90])
    kv2 = np.array([1, 1, 1, 2, 2])
    rk2 = rank_k_e_late(el2, kv2)
    glob = percentile_ranks(el2)
    assert np.allclose(rk2[:3], [0.0, 0.5, 1.0])
    assert np.allclose(rk2[3:], glob[3:])


def test_icov2_additive_priority_and_fail_policy_keep() -> None:
    # 3 valid entries across 2 distinct cells (cell 0 and cell 15): |A|=2 -> beta_cov = 0.35*(1-2/16)+0.15 = 0.45625
    exp_beta = 0.35 * (1.0 - 2.0 / 16.0) + 0.15
    c0 = CorpusEntry(1, "p0", np.zeros(GENOME_DIM), "PASS", 0.9, 0.70, 0.10, 0.20, 1, 0, "V0D0A0K1", None, n_sel=0)
    c1 = CorpusEntry(2, "p1", np.zeros(GENOME_DIM), "PASS", 0.9, 0.40, 0.50, 0.40, 1, 0, "V0D0A0K1", None, n_sel=0)
    c2 = CorpusEntry(3, "p2", np.zeros(GENOME_DIM), "FAILURE", 0.9, -0.20, 2.00, 1.20, 2, 15, "V1D1A1K2", "z_K2", n_sel=2)
    corpus = [c0, c1, c2]
    ncell = {0: 4, 15: 0}  # cell 0 visited 4 times, cell 15 fresh (0 visits)

    # SingleObj_Hx: Q = [0.0, 0.5, 1.0], beta=0 -> F = [0.0, 0.5, 1.0/1.5]
    f_shx, q_shx, _, _, nov_s, b_s = compute_priority_scores(corpus, "SingleObj_Hx", ncell)
    assert b_s == 0.0 and np.allclose(nov_s, [0.0, 0.0, 0.0])
    assert np.allclose(f_shx, [0.0, 0.5, 1.0 / 1.5])

    # ICov2_Hx: additive novelty = beta/(1+n_cell) = [beta/5, beta/5, beta/1]
    # Note fail_policy=keep: c2 (FAILURE) is NOT suppressed; hot cell 0 is NOT multiplicatively crushed!
    f_ihx, q_ihx, _, _, nov_i, b_i = compute_priority_scores(corpus, "ICov2_Hx", ncell)
    assert math.isclose(b_i, exp_beta, abs_tol=1e-12)
    assert np.allclose(nov_i, [exp_beta / 5.0, exp_beta / 5.0, exp_beta])
    assert np.allclose(f_ihx, [(0.0 + exp_beta / 5.0) / 1.0, (0.5 + exp_beta / 5.0) / 1.0, (1.0 + exp_beta) / 1.5])

    # Verify fresh cell gets fair exploration lift even over a moderately higher-Q saturated cell
    c_hot = CorpusEntry(4, "hot", np.zeros(GENOME_DIM), "PASS", 0.9, 0.30, 0.80, 0.50, 1, 0, "V0D0A0K1", None, n_sel=2)
    c_new = CorpusEntry(5, "new", np.zeros(GENOME_DIM), "PASS", 0.9, 0.55, 0.40, 0.30, 1, 10, "V1D0A1K1", None, n_sel=0)
    f_lift, _, _, _, _, _ = compute_priority_scores([c0, c_hot, c_new], "ICov2_Hx", {0: 6, 10: 0})
    assert f_lift[2] > f_lift[1], "Fresh cell 10 should receive fair additive novelty lift over saturated cell 0!"

    # Verify ICov2_HxNC combines 0.5 * (rank(H_x) + rank_K(e_late))
    f_nc, q_nc, hr, er, _, _ = compute_priority_scores(corpus, "ICov2_HxNC", ncell)
    assert np.allclose(q_nc, 0.5 * (hr + er))
    assert np.allclose(f_nc, (q_nc + nov_i) / np.array([1.0, 1.0, 1.5]))


def test_non_regressive_momentum_purity() -> None:
    par = CorpusEntry(1, "p", np.zeros(GENOME_DIM), "PASS", 0.9, 0.40, 0.50, 0.40, 1, 0, "V0D0A0K1", None)
    # H_x strict improvement -> push for all arms
    for arm in ("SingleObj_Hx", "SingleObj_HxNC", "ICov2_Hx", "ICov2_HxNC"):
        assert should_push_momentum(arm, par, 0.55, 0.30, 0.40, "PASS")[0] is True
        assert should_push_momentum(arm, par, 9.9, 9.9, -1.0, "INVALID")[0] is False
    # Guarded e_late > 1.15x (0.46) with non-regressive H_x (>=0.45) and rho_N (<=0.45) -> push ONLY for HxNC arms!
    assert should_push_momentum("ICov2_HxNC", par, 0.46, 0.50, 0.44, "PASS") == (True, "eLate_guarded")
    assert should_push_momentum("SingleObj_HxNC", par, 0.46, 0.50, 0.44, "PASS") == (True, "eLate_guarded")
    assert should_push_momentum("ICov2_Hx", par, 0.46, 0.50, 0.44, "PASS")[0] is False
    # Reverse-to-safety (e_late jumps 3x, but H_x drops <0.90*par OR rho_N rises >par+0.05) -> REJECTED!
    assert should_push_momentum("ICov2_HxNC", par, 0.40, 1.50, 0.42, "PASS")[0] is False
    assert should_push_momentum("ICov2_HxNC", par, 0.48, 1.50, 0.50, "PASS")[0] is False


def test_hard_fail_monotone_padding_and_interface_cell() -> None:
    # Early hard crash at t=0.20s (before 0.50s!) MUST pad monotonically and NEVER return e_late == 0!
    t = np.arange(-0.5, 0.201, 0.004)
    n = len(t)
    pos_C = np.zeros((n, 3))
    pos_N = np.zeros((n, 3))
    pos_N[:, 2] = np.where(t >= 0, 1.5, 0.0)
    tilt_C = np.zeros(n)
    tilt_N = np.where(t >= 0, 60.0, 0.0)
    om_C = np.zeros((n, 3))
    om_N = np.zeros((n, 3))
    nc = compute_non_contraction_features(t, pos_N, pos_C, tilt_N, tilt_C, om_N, om_C, 0.20, 4.0, True, [0.0], 1)
    assert nc["hard_fail_padded"] is True
    assert nc["e_late"] >= 4.0 and nc["nc_tail"] == nc["e_late"]

    # Interface cell RMS asym_bin & 4-bit encoding
    sc = genome_to_scenario("mc_raptor", np.full(GENOME_DIM, 0.9), "t1", 1)
    ic = compute_interface_cell("mc_raptor", sc, np.array([2.5, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0]), 12.0, np.zeros(3))
    assert ic["v_bin"] == 1 and ic["dyn_bin"] == 1 and ic["asym_bin"] == 1 and ic["k_bin"] == 1
    assert ic["cell_id"] == 15 and ic["cell_label"] == "V1D1A1K2"

    sc_mild = genome_to_scenario("mc_raptor", np.array([0.1, 0.1, 0.1, 0.5, 0.5, 0.5, 0.5, 0.1, 0.5, 0.5, 0.5, 0.1, 0.0, 0.5, 0.1, 0.0, 0.5, 0.1, 0.5, 0.5, 0.1]), "t2", 2)
    ic2 = compute_interface_cell("mc_raptor", sc_mild, np.array([0.0, 0.5, 0.0]), np.array([math.cos(math.radians(48)), 0.0, 0.0, math.sin(math.radians(48))]), 2.0, np.zeros(3))
    assert ic2["v_bin"] == 0 and ic2["dyn_bin"] == 0 and ic2["asym_bin"] == 0 and ic2["k_bin"] == 0
    assert ic2["cell_id"] == 0 and ic2["cell_label"] == "V0D0A0K1"


def test_checkpoint_roundtrip() -> None:
    rng = np.random.default_rng(12345)
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "ckpt.json"
        st = CampaignState("mc_raptor", "ICov2_HxNC", 202612051, 30)
        st.corpus.append(CorpusEntry(1, "lhs1", np.full(GENOME_DIM, 0.3), "PASS", 0.85, 0.6, 0.2, 0.35, 1, 4, "V0D1A0K1", None, 1))
        st.cell_sel_counts[4] = 3
        st.momentum_queue.append(np.full(GENOME_DIM, 0.02))
        st.save(p, rng)
        r_exp = rng.random()
        st2, rng2 = CampaignState.load(p)
        assert math.isclose(rng2.random(), r_exp, abs_tol=1e-15)
        assert st2.cell_sel_counts == {4: 3} and st2.corpus[0].cell_id == 4


if __name__ == "__main__":
    test_lhs4_stratification_and_k_balance()
    test_rank_k_e_late_same_topology_and_fallback()
    test_icov2_additive_priority_and_fail_policy_keep()
    test_non_regressive_momentum_purity()
    test_hard_fail_monotone_padding_and_interface_cell()
    test_checkpoint_roundtrip()
    print("ALL PHASE 2 ICov2-HxNC UNIT TESTS PASSED!", flush=True)
