#!/usr/bin/env python3
"""
Unified platform-agnostic `HandoverProbe` (legacy artifact key `ours_v3_sv`)
fuzzer selector and fair baseline selectors (`random`, `tilt`, `margin`,
`ours_nodiv` -> `HP-Flat`, `ours_v3_sv` -> `HandoverProbe`) shared identically
between PX4 `mc_nn_control` and PX4 `RAPTOR`.

Zero platform magic numbers; pure 2-module separation (no online M2 budget tax).
Strictly isolated under `phase5_v3_paper/`. Legacy module/class names are
preserved verbatim for frozen JSON and checkpoint.pkl pickle compatibility.
"""

from __future__ import annotations

import math
import random
from typing import Any

CHANNELS = ("T1", "T2", "T3", "T4")  # 1:pol, 2:hist, 3:ref, 4:deliv


def rank_norm(values: list[float]) -> list[float]:
    """Average-rank normalization into [0.0, 1.0] (larger value -> larger rank)."""
    m = len(values)
    if m == 0:
        return []
    if m == 1:
        return [0.5]
    order = sorted(range(m), key=lambda i: values[i])
    ranks = [0.0] * m
    i = 0
    while i < m:
        j = i
        while j + 1 < m and abs(values[order[j + 1]] - values[order[i]]) <= 1e-12:
            j += 1
        avg = 0.5 * (i + j)
        for idx in range(i, j + 1):
            ranks[order[idx]] = avg / (m - 1)
        i = j + 1
    return ranks


def _extract_v3_fields(rec: dict[str, Any]) -> dict[str, Any]:
    """Read unified v3 metrics from a valid archive record."""
    v3 = rec["v3_metrics"]
    orc = rec["oracle"]
    return {
        "run_id": rec["run_id"],
        "J_full": (
            float(v3["J_full"]["T1"]),
            float(v3["J_full"]["T2"]),
            float(v3["J_full"]["T3"]),
            float(v3["J_full"]["T4"]),
        ),
        "J_1s": (
            float(v3["J_1s"]["T1"]),
            float(v3["J_1s"]["T2"]),
            float(v3["J_1s"]["T3"]),
            float(v3["J_1s"]["T4"]),
        ),
        "E": (
            float(v3["E_short"]["T1"]),
            float(v3["E_short"]["T2"]),
            float(v3["E_short"]["T3"]),
            float(v3["E_short"]["T4"]),
        ),
        "phi": (
            False,
            bool(orc["contracts"]["phi2"]),
            bool(orc["contracts"]["phi3"]),
            bool(orc["contracts"]["phi4"]),
        ),
        "rho_nn": float(orc["rho_safe_nn"]),
        "rho_cls": float(orc["rho_safe_cls"]),
        "d_rho": float(orc["delta_rho_twin"]),
        "S_V": float(v3["S_V"]),
        "is_fail": bool(orc["state"] == "SAFETY_FAILURE"),
    }


class OursV3SVSelector:
    """
    Three-axis Ours-v3-SV selector (~60 lines of core logic):
      Axis 1: Four-channel perturbation bucketing + dead-channel auto-dormancy
              (hierarchical isolation with Top-35% relative-rank dominance fallback).
      Axis 2: Within-bucket physics-margin climbing (rank(-rho_nn), rank(d_rho_twin),
              rank(S_V)) + plateau-gated rank(E_k).
      Axis 3: Cross-bucket Progress-Gated UCB.
    """

    def __init__(
        self,
        tau_noise: float = 0.02,
        tau_act: float = 0.035,
        tau_j4_hi: float = 0.12,
        plateau_spread_thr: float = 0.08,
        revisit_decay: float = 0.25,
    ) -> None:
        self.tau_noise = tau_noise
        self.tau_act = tau_act
        self.tau_j4_hi = tau_j4_hi
        self.plateau_spread_thr = plateau_spread_thr
        self.revisit_decay = revisit_decay

        self.n_bucket: dict[str, int] = {ch: 0 for ch in CHANNELS}
        self.sum_reward: dict[str, float] = {ch: 0.0 for ch in CHANNELS}
        self.covered: dict[str, int] = {ch: 0 for ch in CHANNELS}
        self.best_margin: dict[str, float] = {ch: -1e9 for ch in CHANNELS}
        self.prev_active: set[str] = set()
        self.n_parent_sel: dict[str, int] = {}

    def _active_channels(self, items: list[dict[str, Any]]) -> list[str]:
        active = ["T1"]
        for idx, ch in enumerate(CHANNELS[1:], start=1):
            max_j = max((it["J_1s"][idx] for it in items), default=0.0)
            any_phi = any(it["phi"][idx] for it in items)
            if max_j > self.tau_noise or any_phi:
                active.append(ch)
        return active

    def _chan_triggered(self, it: dict[str, Any], idx: int) -> bool:
        return bool(it["phi"][idx] or it["J_1s"][idx] > self.tau_act)

    def _build_buckets(
        self, corpus: list[dict[str, Any]]
    ) -> tuple[list[str], dict[str, list[dict[str, Any]]], dict[str, str]]:
        items = [_extract_v3_fields(r) for r in corpus]
        active = self._active_channels(items)
        by_id = {r["run_id"]: r for r in corpus}

        # Check whether this is a fixed-defect stack (hard-exclusive T1 is empty because every
        # trajectory triggers at least one channel k in {2,3,4}, e.g. RAPTOR with fixed RINI=0).
        t1_iso = [
            it for it in items
            if (not self._chan_triggered(it, 1))
            and (not self._chan_triggered(it, 2))
            and (not self._chan_triggered(it, 3))
        ]
        fixed_defect_fallback = (len(t1_iso) == 0 and len(active) > 1)

        # Hierarchical isolated bucketing (when not in fixed-defect fallback)
        buckets: dict[str, list[dict[str, Any]]] = {}
        modes: dict[str, str] = {}
        if not fixed_defect_fallback:
            for ch in active:
                if ch == "T1":
                    sel = t1_iso
                elif ch == "T2":
                    sel = [
                        it for it in items
                        if self._chan_triggered(it, 1) and it["J_1s"][3] <= self.tau_j4_hi
                    ]
                elif ch == "T3":
                    sel = [
                        it for it in items
                        if self._chan_triggered(it, 2) and it["J_1s"][3] <= self.tau_j4_hi
                    ]
                else:  # T4
                    sel = [it for it in items if self._chan_triggered(it, 3)]

                if sel and len(sel) < len(items):
                    buckets[ch] = [by_id[it["run_id"]] for it in sel]
                    modes[ch] = "isolated"
                elif sel and len(active) == 1:
                    buckets[ch] = [by_id[it["run_id"]] for it in sel]
                    modes[ch] = "isolated"
                else:
                    buckets[ch] = []
                    modes[ch] = "fallback_rank_dom"
        else:
            for ch in active:
                buckets[ch] = []
                modes[ch] = "fallback_rank_dom"

        # Fallback to Top-35% relative-rank dominance over active channels
        if any(len(buckets[ch]) == 0 for ch in active):
            e_ranks = {
                ch: rank_norm([it["E"][CHANNELS.index(ch)] for it in items])
                for ch in active
            }
            top_k = max(1, int(math.ceil(0.35 * len(items))))
            for ch in active:
                if buckets[ch]:
                    continue
                others = [o for o in active if o != ch]
                dom_scores = []
                for i in range(len(items)):
                    rk = e_ranks[ch][i]
                    mean_other = (
                        sum(e_ranks[o][i] for o in others) / len(others)
                        if others
                        else 0.0
                    )
                    dom_scores.append((rk - mean_other, i))
                dom_scores.sort(key=lambda x: x[0], reverse=True)
                chosen_idxs = [i for _, i in dom_scores[:top_k]]
                buckets[ch] = [corpus[i] for i in chosen_idxs]

        return active, buckets, modes

    def initialize_from_seeds(self, seed_records: list[dict[str, Any]]) -> dict[str, Any]:
        """Seed best-margin baselines and initial active channel set from valid initial seeds."""
        active, buckets, modes = self._build_buckets(seed_records)
        self.prev_active = set(active)
        for ch in active:
            margins = []
            for r in buckets[ch]:
                it = _extract_v3_fields(r)
                margins.append(max(-it["rho_nn"], it["d_rho"]))
                if it["is_fail"]:
                    self.covered[ch] = 1
            if margins:
                self.best_margin[ch] = max(margins)
        return {
            "active_channels": active,
            "bucket_sizes": {ch: len(buckets[ch]) for ch in active},
            "bucket_modes": modes,
            "init_best_margin": {ch: round(self.best_margin[ch], 4) for ch in active},
        }

    def select(self, corpus: list[dict[str, Any]], iteration: int) -> tuple[dict[str, Any], dict[str, Any]]:
        """Choose (bucket, parent) using Axis 1 + Axis 2 + Axis 3."""
        active, buckets, modes = self._build_buckets(corpus)
        non_empty = [ch for ch in active if buckets.get(ch)]
        if not non_empty:
            non_empty = ["T1"]
            buckets["T1"] = list(corpus)

        # Axis 3: Progress-Gated UCB over active non-empty buckets
        ucb_vals: dict[str, float] = {}
        if len(non_empty) == 1:
            chosen_ch = non_empty[0]
            ucb_vals[chosen_ch] = 1.0
        else:
            log_term = 2.0 * math.log(iteration + 2.0)
            for ch in non_empty:
                n_k = self.n_bucket[ch]
                r_bar = (self.sum_reward[ch] / n_k) if n_k > 0 else 0.0
                c_k = self.covered[ch]
                ucb_vals[ch] = (1.0 - 0.70 * c_k) * (r_bar + math.sqrt(log_term / (n_k + 1.0)))
            chosen_ch = max(non_empty, key=lambda ch: (ucb_vals[ch], -CHANNELS.index(ch)))

        # Axis 2: Within-bucket physics-margin + Lyapunov energy climbing
        bucket_recs = buckets[chosen_ch]
        bucket_items = [_extract_v3_fields(r) for r in bucket_recs]
        c_k = self.covered[chosen_ch]

        if c_k == 0:
            non_fail = [i for i, it in enumerate(bucket_items) if not it["is_fail"]]
            pool_idxs = non_fail if non_fail else list(range(len(bucket_recs)))
        else:
            # Already covered: prefer near-boundary trajectories (avoid re-mutating severe crashes)
            near_bnd = [
                i for i, it in enumerate(bucket_items)
                if (not it["is_fail"]) or (it["rho_nn"] >= -0.25)
            ]
            pool_idxs = near_bnd if near_bnd else list(range(len(bucket_recs)))

        pool_recs = [bucket_recs[i] for i in pool_idxs]
        pool_items = [bucket_items[i] for i in pool_idxs]
        ch_idx = CHANNELS.index(chosen_ch)

        neg_rho = [-it["rho_nn"] for it in pool_items]
        d_rho = [it["d_rho"] for it in pool_items]
        sv_vals = [it["S_V"] for it in pool_items]
        ek_vals = [it["E"][ch_idx] for it in pool_items]

        comb_m = [max(a, b) for a, b in zip(neg_rho, d_rho)]
        spread = (max(comb_m) - min(comb_m)) if len(comb_m) >= 2 else 0.0
        w_e = 0.25 if spread < self.plateau_spread_thr else 0.08

        r_neg_rho = rank_norm(neg_rho)
        r_d_rho = rank_norm(d_rho)
        r_sv = rank_norm(sv_vals)
        r_ek = rank_norm(ek_vals)

        scored: list[tuple[float, float, int]] = []
        for idx, it in enumerate(pool_items):
            phys_score = 0.38 * r_neg_rho[idx] + 0.34 * r_d_rho[idx] + 0.28 * r_sv[idx]
            raw_score = (1.0 - w_e) * phys_score + w_e * r_ek[idx]
            # For covered buckets, mildly prefer non-failures over mild boundary failures
            if c_k == 1 and it["is_fail"]:
                raw_score *= 0.65
            nsel = self.n_parent_sel.get(it["run_id"], 0)
            adj_score = raw_score / (1.0 + self.revisit_decay * nsel)
            scored.append((adj_score, raw_score, idx))

        scored.sort(key=lambda x: (x[0], x[1]), reverse=True)
        best_adj, best_raw, best_idx = scored[0]
        parent = pool_recs[best_idx]
        self.n_parent_sel[parent["run_id"]] = self.n_parent_sel.get(parent["run_id"], 0) + 1

        diag = {
            "selected_channel": chosen_ch,
            "active_channels": active,
            "bucket_mode": modes.get(chosen_ch, "fallback"),
            "bucket_size": len(bucket_recs),
            "pool_size": len(pool_recs),
            "ucb_scores": {k: round(v, 4) for k, v in ucb_vals.items()},
            "covered_flags": dict(self.covered),
            "bucket_counts": dict(self.n_bucket),
            "spread": round(spread, 4),
            "w_E": w_e,
            "parent_score_raw": round(best_raw, 4),
            "parent_score_adj": round(best_adj, 4),
        }
        return parent, diag

    def update(self, selected_ch: str, child_rec: dict[str, Any], corpus_after: list[dict[str, Any]]) -> dict[str, Any]:
        """Update UCB progress statistics after evaluating child generated from `selected_ch`."""
        self.n_bucket[selected_ch] += 1
        state = child_rec.get("oracle", {}).get("state", "INVALID")
        if state == "INVALID" or child_rec.get("exec_status") != "OK":
            reward = 0.0
            reason = "invalid_or_error"
        else:
            it = _extract_v3_fields(child_rec)
            m_val = max(-it["rho_nn"], it["d_rho"])
            new_active = set(self._active_channels([_extract_v3_fields(r) for r in corpus_after]))
            woke_channel = bool(new_active - self.prev_active)
            self.prev_active |= new_active

            was_uncovered = self.covered[selected_ch] == 0
            improved_margin = m_val > self.best_margin[selected_ch] + 0.02

            if it["is_fail"] and was_uncovered:
                reward = 1.0
                reason = "first_confirmed_failure"
                self.covered[selected_ch] = 1
            elif improved_margin:
                reward = 0.7
                reason = "margin_improvement"
            elif woke_channel:
                reward = 0.5
                reason = "woke_dormant_channel"
            else:
                reward = 0.0
                reason = "no_progress"

            if m_val > self.best_margin[selected_ch]:
                self.best_margin[selected_ch] = m_val
            if it["is_fail"]:
                self.covered[selected_ch] = 1

        self.sum_reward[selected_ch] += reward
        return {
            "bucket": selected_ch,
            "reward": reward,
            "reason": reason,
            "n_bucket": self.n_bucket[selected_ch],
            "mean_reward": round(self.sum_reward[selected_ch] / self.n_bucket[selected_ch], 4),
            "covered": dict(self.covered),
            "best_margin": {k: round(v, 4) for k, v in self.best_margin.items() if v > -1e8},
        }


# =============================================================================
# Fair Unified Baseline Selectors (shared identically by both PX4 stacks)
# =============================================================================


class BaselineSelector:
    """Unified baseline selector for `random`, `tilt`, `margin`, and `ours_nodiv`."""

    def __init__(self, method: str, fail_tilt_deg: float = 45.0, fail_alt_loss_m: float = 0.80) -> None:
        if method not in ("random", "tilt", "margin", "ours_nodiv"):
            raise ValueError(f"Unsupported baseline method: {method}")
        self.method = method
        self.fail_tilt_deg = fail_tilt_deg
        self.fail_alt_loss_m = fail_alt_loss_m
        self.n_sel: dict[str, int] = {}

    def select(self, corpus: list[dict[str, Any]], rng: random.Random) -> tuple[dict[str, Any], dict[str, Any]]:
        if self.method == "random":
            parent = rng.choice(corpus)
            return parent, {"selected_channel": None, "score": 0.0}

        def _base_score(r: dict[str, Any]) -> float:
            orc = r["oracle"]
            if self.method == "tilt":
                tilt = min(90.0, float(orc["nn_metrics"]["max_tilt_deg"]))
                alt = min(2.5, max(0.0, float(orc["nn_metrics"]["max_alt_loss_m"])))
                return tilt / self.fail_tilt_deg + alt / self.fail_alt_loss_m
            if self.method == "margin":
                # Strictly monotonic positive affine shift of (-rho_safe_nn)
                # so revisit division decays instead of inverting negative values!
                rho = float(orc["rho_safe_nn"])
                return max(0.01, min(3.0, 1.0 - rho))
            if self.method == "ours_nodiv":
                j1 = r["v3_metrics"]["J_1s"]
                return float(j1["T1"] + j1["T2"] + j1["T3"] + j1["T4"])
            raise ValueError(self.method)

        def _prio(r: dict[str, Any]) -> float:
            b = _base_score(r)
            if r["oracle"]["state"] == "SAFETY_FAILURE":
                b *= 0.40
            return b / (1.0 + 0.5 * self.n_sel.get(r["run_id"], 0))

        parent = max(corpus, key=_prio)
        sc = _prio(parent)
        self.n_sel[parent["run_id"]] = self.n_sel.get(parent["run_id"], 0) + 1
        return parent, {"selected_channel": None, "score": round(sc, 4)}


# Non-breaking official WF2027 paper aliases (legacy class name kept for pickle compatibility)
HandoverProbeSelector = OursV3SVSelector

PAPER_METHOD_LABELS: dict[str, str] = {
    "ours_v3_sv": "HandoverProbe",
    "ours_v3_lite": "HP-NoSV",
    "ours_nodiv": "HP-Flat",
    "ours_v1_rr": "HP-Static",
    "ours_v3_closed": "HP-OnlineM2",
    "ours_v3_plus": "HP-CliffLock",
    "margin": "Margin-Guided",
    "tilt": "Tilt-Guided",
    "random": "Random",
}
