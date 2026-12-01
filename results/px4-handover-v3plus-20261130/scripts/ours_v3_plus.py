#!/usr/bin/env python3
"""
Phase 6 RQ2 Ablation `HP-CliffLock` (legacy artifact key `ours_v3_plus`):
Platform-agnostic, zero-hardcoding, zero-Oracle-drift tight-budget search-proxy
variant of `HandoverProbe` (legacy key `ours_v3_sv`).

Legacy module/class names are preserved verbatim for frozen JSON and pickle
compatibility; see `HPCliffLockSelector` alias at EOF.

Shared identically by PX4 `mc_nn_control`, PX4 `RAPTOR`, and Crazyflie 2.1
(`Stack_T2`, `Stack_T4B`, `A_Sparse_4Ch`, `FixedMulti`).

Four general algorithmic upgrades (WF2027 §4.2):
  1. Three-state channel partitioning (Dormant / Selective / Omnipresent):
     - Dormant (m_k == 0, i.e. no phi_k and max J_1s <= tau_act): 0% budget.
     - Selective (0 < m_k < M): strict binary isolation bucket Q_k
       (for T2/T3, filters J_1s[T4] <= tau_j4_hi when T4 is also Selective).
     - Omnipresent (m_k == M):
       * If exactly 1 software channel is Omnipresent: global firmware background
         (zero partitioning entropy) -> merged with T1 into clean base bucket
         Q_base = base_iso (key "T1"), while keeping all Selective channels cleanly
         isolated (degenerates cleanly to 1 bucket if no Selective channels exist).
       * Only if >= 2 software channels are simultaneously Omnipresent: Top-35%
         E_short relative-rank dominance fallback over {"T1"} U Omnipresent,
         still preserving clean isolation for any Selective channels.
  2. Control-degradation guidance margin `rho_ctrl` decoupled from S1 absolute
     ground clearance (uses min(rho_s2, rho_s3) when rho_safe > 0; preserves
     rho_safe <= 0 for crashes). Formal Oracle `rho_safe` is NEVER modified.
  3. Magnitude-preserving Axis-2 within-bucket scoring:
     50% rank_norm + 50% clipped continuous margin for dimensionless safety margins
     (1 - rho_ctrl_nn and d_rho_ctrl), keeping rank_norm for unbounded heavy-tailed
     S_V and E_k.
  4. Finish-then-Switch cliff-locking + Attribution-Aligned UCB (Axis 3):
     UCB(k) = (1 - 0.70*c_k) * (r_bar_k + 0.50*(1 - c_k)*p_k^2 + 0.70*sqrt(ln(t+2)/(n_k+1)))
     and attribution-aligned coverage & best-margin updates on SAFETY_FAILURE.
"""

from __future__ import annotations

import math
from typing import Any

CHANNELS = ("T1", "T2", "T3", "T4")  # 0:pol/base, 1:hist, 2:ref, 3:deliv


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


def _ctrl_margin(phys: dict[str, Any] | None, rho_safe: float) -> float:
    """Guidance-only control-degradation margin decoupled from S1 absolute ground clearance."""
    if rho_safe <= 0.0:
        return float(rho_safe)
    if phys:
        r2 = phys.get("rho_s2")
        r3 = phys.get("rho_s3")
        if r2 is not None and r3 is not None:
            return float(min(float(r2), float(r3)))
    return float(rho_safe)


def extract_v3plus_fields(rec: dict[str, Any]) -> dict[str, Any]:
    """Read unified v3 metrics + control-degradation guidance margins from a valid record."""
    v3 = rec["v3_metrics"]
    orc = rec["oracle"]
    rho_safe_nn = float(orc["rho_safe_nn"])
    rho_safe_cls = float(orc["rho_safe_cls"])
    rho_ctrl_nn = _ctrl_margin(orc.get("nn_metrics"), rho_safe_nn)
    rho_ctrl_cls = _ctrl_margin(orc.get("cls_metrics"), rho_safe_cls)
    d_rho_ctrl = float(rho_ctrl_cls - rho_ctrl_nn)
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
        "rho_nn": rho_safe_nn,
        "rho_cls": rho_safe_cls,
        "d_rho": float(orc["delta_rho_twin"]),
        "rho_ctrl_nn": rho_ctrl_nn,
        "rho_ctrl_cls": rho_ctrl_cls,
        "d_rho_ctrl": d_rho_ctrl,
        "S_V": float(v3["S_V"]),
        "is_fail": bool(orc["state"] == "SAFETY_FAILURE"),
    }


class OursV3PlusSelector:
    """
    Platform-agnostic `Ours-v3+` three-axis selector:
      Axis 1: Three-state channel partitioning (Dormant / Selective / Omnipresent).
      Axis 2: Control-degradation-decoupled, magnitude-preserving within-bucket score.
      Axis 3: Finish-then-Switch cliff-locking UCB + attribution-aligned updates.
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

    def _chan_triggered(self, it: dict[str, Any], idx: int) -> bool:
        return bool(it["phi"][idx] or it["J_1s"][idx] > self.tau_act)

    def _classify_software_channels(
        self, items: list[dict[str, Any]]
    ) -> dict[str, str]:
        """Classify each software channel k in {T2, T3, T4} into dormant / selective / omnipresent."""
        m_total = len(items)
        states: dict[str, str] = {}
        for idx, ch in enumerate(CHANNELS[1:], start=1):
            max_j = max((it["J_1s"][idx] for it in items), default=0.0)
            any_phi = any(it["phi"][idx] for it in items)
            m_k = sum(1 for it in items if self._chan_triggered(it, idx))
            if (max_j <= self.tau_noise and (not any_phi)) or m_k == 0:
                states[ch] = "dormant"
            elif 0 < m_k < m_total:
                states[ch] = "selective"
            else:  # m_k == m_total (> 0)
                states[ch] = "omnipresent"
        return states

    def _build_buckets(
        self, corpus: list[dict[str, Any]]
    ) -> tuple[list[str], dict[str, list[dict[str, Any]]], dict[str, str], dict[str, str]]:
        """
        Upgrade 1: Three-state channel partitioning (Dormant / Selective / Omnipresent).
        Returns (active_bucket_keys, buckets, bucket_modes, channel_states).
        """
        items = [extract_v3plus_fields(r) for r in corpus]
        by_id = {r["run_id"]: r for r in corpus}
        ch_states = self._classify_software_channels(items)

        selective = [ch for ch in CHANNELS[1:] if ch_states[ch] == "selective"]
        omnipresent = [ch for ch in CHANNELS[1:] if ch_states[ch] == "omnipresent"]
        t4_selective = "T4" in selective

        sel_idxs = [CHANNELS.index(ch) for ch in selective]
        base_iso = [
            it for it in items
            if all(not self._chan_triggered(it, s_idx) for s_idx in sel_idxs)
        ]

        buckets: dict[str, list[dict[str, Any]]] = {}
        modes: dict[str, str] = {}

        # 1. All Selective software channels always receive clean binary isolation buckets
        for ch in selective:
            idx = CHANNELS.index(ch)
            if ch in ("T2", "T3") and t4_selective:
                sel = [
                    it for it in items
                    if self._chan_triggered(it, idx) and it["J_1s"][3] <= self.tau_j4_hi
                ]
                if not sel:
                    sel = [it for it in items if self._chan_triggered(it, idx)]
            else:
                sel = [it for it in items if self._chan_triggered(it, idx)]
            buckets[ch] = [by_id[it["run_id"]] for it in sel]
            modes[ch] = "isolated"

        # 2. Handle Base (T1) and Omnipresent channels
        if len(omnipresent) >= 2:
            # >= 2 simultaneous Omnipresent software channels (e.g. Crazyflie FixedMulti):
            # Apply Top-35% E_short relative-rank dominance over {"T1"} U omnipresent,
            # while preserving clean isolation for any Selective channels.
            dom_channels = ["T1"] + omnipresent
            dom_items = base_iso if base_iso else items
            dom_recs = [by_id[it["run_id"]] for it in dom_items]
            e_ranks = {
                ch: rank_norm([it["E"][CHANNELS.index(ch)] for it in dom_items])
                for ch in dom_channels
            }
            top_k = max(1, int(math.ceil(0.35 * len(dom_items))))
            for ch in dom_channels:
                others = [o for o in dom_channels if o != ch]
                dom_scores = []
                for i in range(len(dom_items)):
                    rk = e_ranks[ch][i]
                    mean_other = (
                        sum(e_ranks[o][i] for o in others) / len(others)
                        if others
                        else 0.0
                    )
                    dom_scores.append((rk - mean_other, i))
                dom_scores.sort(key=lambda x: x[0], reverse=True)
                chosen_idxs = [i for _, i in dom_scores[:top_k]]
                buckets[ch] = [dom_recs[i] for i in chosen_idxs]
                modes[ch] = "fallback_rank_dom"
        else:
            # 0 or 1 Omnipresent software channel:
            # Single omnipresent channel is merged with T1 into Q_base = base_iso (zero ghost buckets).
            if base_iso:
                buckets["T1"] = [by_id[it["run_id"]] for it in base_iso]
                modes["T1"] = (
                    "isolated_base_merged_omni" if len(omnipresent) == 1 else "isolated"
                )

        # Preserve canonical channel order (T1, T2, T3, T4)
        active = [ch for ch in CHANNELS if buckets.get(ch)]
        if not active and corpus:
            active = ["T1"]
            buckets["T1"] = list(corpus)
            modes["T1"] = "fallback_all"

        return active, buckets, modes, ch_states

    def _bucket_cliff_proximity(self, bucket_recs: list[dict[str, Any]]) -> float:
        """Compute p_k = clip(1 - min_{non-fail} rho_ctrl_nn, 0, 1); 0 if all failed."""
        non_fail_rhos = []
        for r in bucket_recs:
            it = extract_v3plus_fields(r)
            if not it["is_fail"]:
                non_fail_rhos.append(it["rho_ctrl_nn"])
        if not non_fail_rhos:
            return 0.0
        return float(max(0.0, min(1.0, 1.0 - min(non_fail_rhos))))

    def initialize_from_seeds(self, seed_records: list[dict[str, Any]]) -> dict[str, Any]:
        """Seed best-margin baselines and initial active bucket set from valid initial seeds."""
        active, buckets, modes, ch_states = self._build_buckets(seed_records)
        self.prev_active = set(active)
        for ch in active:
            margins = []
            for r in buckets[ch]:
                it = extract_v3plus_fields(r)
                margins.append(max(-it["rho_ctrl_nn"], it["d_rho_ctrl"]))
                if it["is_fail"]:
                    self.covered[ch] = 1
            if margins:
                self.best_margin[ch] = max(margins)
        return {
            "active_channels": active,
            "channel_states": ch_states,
            "bucket_sizes": {ch: len(buckets[ch]) for ch in active},
            "bucket_modes": modes,
            "init_best_margin": {ch: round(self.best_margin[ch], 4) for ch in active},
        }

    def score_bucket_items(
        self, chosen_ch: str, bucket_recs: list[dict[str, Any]]
    ) -> tuple[list[dict[str, Any]], dict[str, Any]]:
        """
        Upgrade 2 & 3: Score items inside `chosen_ch` using control-degradation margin
        and magnitude-preserving hybrid scoring. Returns sorted candidate diagnostics.
        """
        bucket_items = [extract_v3plus_fields(r) for r in bucket_recs]
        c_k = self.covered[chosen_ch]

        if c_k == 0:
            non_fail = [i for i, it in enumerate(bucket_items) if not it["is_fail"]]
            pool_idxs = non_fail if non_fail else list(range(len(bucket_recs)))
        else:
            near_bnd = [
                i for i, it in enumerate(bucket_items)
                if (not it["is_fail"]) or (it["rho_ctrl_nn"] >= -0.25)
            ]
            pool_idxs = near_bnd if near_bnd else list(range(len(bucket_recs)))

        pool_recs = [bucket_recs[i] for i in pool_idxs]
        pool_items = [bucket_items[i] for i in pool_idxs]
        ch_idx = CHANNELS.index(chosen_ch)

        neg_rho = [-it["rho_ctrl_nn"] for it in pool_items]
        d_rho = [it["d_rho_ctrl"] for it in pool_items]
        sv_vals = [it["S_V"] for it in pool_items]
        ek_vals = [it["E"][ch_idx] for it in pool_items]

        comb_m = [max(a, b) for a, b in zip(neg_rho, d_rho)]
        spread = (max(comb_m) - min(comb_m)) if len(comb_m) >= 2 else 0.0
        w_e = 0.25 if spread < self.plateau_spread_thr else 0.08

        r_neg_rho = rank_norm(neg_rho)
        r_d_rho = rank_norm(d_rho)
        r_sv = rank_norm(sv_vals)
        r_ek = rank_norm(ek_vals)

        m_ctrl = [
            0.5 * r + 0.5 * max(0.0, min(1.0, 1.0 - it["rho_ctrl_nn"]))
            for r, it in zip(r_neg_rho, pool_items)
        ]
        m_twin = [
            0.5 * r + 0.5 * max(0.0, min(1.0, it["d_rho_ctrl"]))
            for r, it in zip(r_d_rho, pool_items)
        ]

        candidates: list[dict[str, Any]] = []
        for idx, it in enumerate(pool_items):
            phys_score = 0.38 * m_ctrl[idx] + 0.34 * m_twin[idx] + 0.28 * r_sv[idx]
            raw_score = (1.0 - w_e) * phys_score + w_e * r_ek[idx]
            if c_k == 1 and it["is_fail"]:
                raw_score *= 0.65
            nsel = self.n_parent_sel.get(it["run_id"], 0)
            adj_score = raw_score / (1.0 + self.revisit_decay * nsel)
            candidates.append(
                {
                    "rec": pool_recs[idx],
                    "run_id": it["run_id"],
                    "adj_score": adj_score,
                    "raw_score": raw_score,
                    "m_ctrl": m_ctrl[idx],
                    "m_twin": m_twin[idx],
                    "rho_ctrl_nn": it["rho_ctrl_nn"],
                    "d_rho_ctrl": it["d_rho_ctrl"],
                    "nsel": nsel,
                }
            )

        candidates.sort(key=lambda c: (c["adj_score"], c["raw_score"]), reverse=True)
        meta = {
            "pool_size": len(pool_recs),
            "spread": round(spread, 4),
            "w_E": w_e,
        }
        return candidates, meta

    def select(self, corpus: list[dict[str, Any]], iteration: int) -> tuple[dict[str, Any], dict[str, Any]]:
        """Choose (bucket, parent) using Upgraded Axis 1 + Axis 2 + Axis 3."""
        active, buckets, modes, ch_states = self._build_buckets(corpus)
        non_empty = [ch for ch in active if buckets.get(ch)]
        if not non_empty:
            non_empty = ["T1"]
            buckets["T1"] = list(corpus)

        # Upgrade 4.1: Calibrated exploration + quadratic cliff-locking UCB (Finish-then-Switch)
        ucb_vals: dict[str, float] = {}
        cliff_prox: dict[str, float] = {}
        log_term = math.log(iteration + 2.0)
        for ch in non_empty:
            p_k = self._bucket_cliff_proximity(buckets[ch])
            cliff_prox[ch] = p_k
            if len(non_empty) == 1:
                ucb_vals[ch] = 1.0
            else:
                n_k = self.n_bucket[ch]
                r_bar = (self.sum_reward[ch] / n_k) if n_k > 0 else 0.0
                c_k = self.covered[ch]
                ucb_vals[ch] = (1.0 - 0.70 * c_k) * (
                    r_bar
                    + 0.50 * (1.0 - c_k) * (p_k * p_k)
                    + 0.70 * math.sqrt(log_term / (n_k + 1.0))
                )
        chosen_ch = max(non_empty, key=lambda ch: (ucb_vals[ch], -CHANNELS.index(ch)))

        # Upgrade 2 & 3: Within-bucket magnitude-preserving control-degradation scoring
        bucket_recs = buckets[chosen_ch]
        candidates, pool_meta = self.score_bucket_items(chosen_ch, bucket_recs)
        best = candidates[0]
        parent = best["rec"]
        self.n_parent_sel[parent["run_id"]] = self.n_parent_sel.get(parent["run_id"], 0) + 1

        diag = {
            "selected_channel": chosen_ch,
            "active_channels": active,
            "channel_states": ch_states,
            "bucket_mode": modes.get(chosen_ch, "fallback"),
            "bucket_sizes": {ch: len(buckets[ch]) for ch in non_empty},
            "bucket_size": len(bucket_recs),
            "pool_size": pool_meta["pool_size"],
            "cliff_proximity": {k: round(v, 4) for k, v in cliff_prox.items()},
            "ucb_scores": {k: round(v, 4) for k, v in ucb_vals.items()},
            "covered_flags": dict(self.covered),
            "bucket_counts": dict(self.n_bucket),
            "spread": pool_meta["spread"],
            "w_E": pool_meta["w_E"],
            "parent_rho_ctrl_nn": round(best["rho_ctrl_nn"], 4),
            "parent_d_rho_ctrl": round(best["d_rho_ctrl"], 4),
            "parent_score_raw": round(best["raw_score"], 4),
            "parent_score_adj": round(best["adj_score"], 4),
        }
        return parent, diag

    def update(self, selected_ch: str, child_rec: dict[str, Any], corpus_after: list[dict[str, Any]]) -> dict[str, Any]:
        """Upgrade 4.2: Attribution-aligned UCB & coverage update."""
        self.n_bucket[selected_ch] += 1
        state = child_rec.get("oracle", {}).get("state", "INVALID")
        actual_chs: list[str] = []

        if state == "INVALID" or child_rec.get("exec_status") != "OK":
            reward = 0.0
            reason = "invalid_or_error"
        else:
            it = extract_v3plus_fields(child_rec)
            m_val = max(-it["rho_ctrl_nn"], it["d_rho_ctrl"])

            active_after, buckets_after, _, _ = self._build_buckets(corpus_after)
            new_active = set(active_after)
            woke_channel = bool(new_active - self.prev_active)
            self.prev_active |= new_active

            child_id = child_rec["run_id"]
            actual_chs = [
                ch for ch in active_after
                if any(r["run_id"] == child_id for r in buckets_after.get(ch, []))
            ]
            if not actual_chs:
                actual_chs = [selected_ch]

            in_selected = selected_ch in actual_chs
            improved_margin = in_selected and (m_val > self.best_margin[selected_ch] + 0.02)

            if it["is_fail"]:
                newly_covered_others = [
                    ch for ch in actual_chs
                    if ch != selected_ch and self.covered[ch] == 0
                ]
                if in_selected and self.covered[selected_ch] == 0:
                    reward = 1.0
                    reason = "first_confirmed_failure"
                elif (not in_selected) and newly_covered_others:
                    reward = 0.5
                    reason = "cross_bucket_failure_discovery"
                elif in_selected and newly_covered_others:
                    reward = 0.5
                    reason = "cross_bucket_failure_discovery"
                elif improved_margin:
                    reward = 0.7
                    reason = "margin_improvement"
                elif woke_channel:
                    reward = 0.5
                    reason = "woke_dormant_channel"
                else:
                    reward = 0.0
                    reason = "already_covered_failure"

                # Mark ONLY actual_chs as covered — NEVER falsely mark selected_ch if cross-bucket!
                for ch in actual_chs:
                    self.covered[ch] = 1
            else:
                if improved_margin:
                    reward = 0.7
                    reason = "margin_improvement"
                elif woke_channel:
                    reward = 0.5
                    reason = "woke_dormant_channel"
                else:
                    reward = 0.0
                    reason = "no_progress"

            # Update best_margin strictly on buckets the child actually belongs to
            for ch in actual_chs:
                if m_val > self.best_margin[ch]:
                    self.best_margin[ch] = m_val

        self.sum_reward[selected_ch] += reward
        return {
            "bucket": selected_ch,
            "actual_channels": actual_chs,
            "reward": reward,
            "reason": reason,
            "n_bucket": self.n_bucket[selected_ch],
            "mean_reward": round(self.sum_reward[selected_ch] / self.n_bucket[selected_ch], 4),
            "covered": dict(self.covered),
            "best_margin": {k: round(v, 4) for k, v in self.best_margin.items() if v > -1e8},
        }


# Non-breaking official WF2027 paper alias (legacy class name kept for pickle compatibility)
HPCliffLockSelector = OursV3PlusSelector
