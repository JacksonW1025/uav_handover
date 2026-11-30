#!/usr/bin/env python3
"""
Crazyflie 2.1 Handover Fuzzing & Counterfactual Attribution Validation Suite.

Compares Random, End-to-End Safety (Tilt / Margin -rho_safe), Static Heuristic,
Lyapunov S_V, Undecomposed J_total, and 4-Channel Perturbation-Guided (J_k) Fuzzers
under the formal zero-circularity Oracle + Classic-Keep admissibility gate +
Module 2 Reverse-Chain Counterfactual Peeling + Leave-One-In Attribution.
"""

import json
import math
import os
import random
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, asdict, replace
from typing import Dict, List, Optional, Tuple

import numpy as np

OUT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKER_BIN = os.path.join(OUT_DIR, "build", "cf_fuzz_worker")
EPS_ADM = 0.05
CO_CAUSE_DELTA_RHO = 0.10


@dataclass(frozen=True)
class HandoverConfig:
    traj_type: int = 0          # 0=STRAIGHT, 1=BANKED_TURN, 2=JTURN_BRAKE, 3=TURN_EXIT, 4=RIGHT_TURN_BRAKE
    V: float = 0.65             # [0.40, 2.00] m/s
    R: float = 1.10             # [0.42, 1.50] m
    z0: float = 2.0             # nominal altitude (m)
    t_sw: float = 3.60          # [2.80, 4.60] s
    use_mellinger: int = 1      # 0=PID, 1=Mellinger
    mass_scale: float = 1.00    # [0.96, 1.10]
    wx: float = 0.0             # [-1.50, +2.00] m/s
    wy: float = 0.0             # [-1.20, +1.20] m/s
    com_x_mm: float = 0.0       # [-5.5, +5.5] mm
    com_y_mm: float = 0.0       # [-5.5, +5.5] mm
    t2_mode: int = 0            # 0=warm, 1=cold_reset(l2f_reset), 2=orig_poison(-0.8)
    ref_gap_ms: int = 0         # [0, 260] ms (or [0, 200] in native Mode-A)
    drop_vel_ff: int = 0        # 0 or 1
    warmup_ms: int = 0          # [0, 500] ms (or {0, 500} in native Mode-A)
    stale_hold_ms: int = 0      # [0, 60] ms (or 0 in native Mode-A)

    def classic_key(self) -> tuple:
        return (
            self.traj_type, round(self.V, 4), round(self.R, 4), round(self.z0, 3),
            round(self.t_sw, 3), self.use_mellinger, round(self.mass_scale, 4),
            round(self.wx, 3), round(self.wy, 3),
            round(self.com_x_mm, 3), round(self.com_y_mm, 3),
        )

    def to_cmd(self, do_handover: int) -> str:
        return (
            f"traj_type={self.traj_type} V={self.V:.4f} R={self.R:.4f} z0={self.z0:.3f} "
            f"t_sw={self.t_sw:.3f} t_end={max(6.4, self.t_sw + 2.6):.3f} "
            f"use_mellinger={self.use_mellinger} do_handover={do_handover} "
            f"mass_scale={self.mass_scale:.4f} wx={self.wx:.3f} wy={self.wy:.3f} "
            f"com_x_mm={self.com_x_mm:.3f} com_y_mm={self.com_y_mm:.3f} "
            f"t2_mode={self.t2_mode} ref_gap_ms={self.ref_gap_ms} drop_vel_ff={self.drop_vel_ff} "
            f"warmup_ms={self.warmup_ms} stale_hold_ms={self.stale_hold_ms} ho_window_ms=600"
        )


class SimRunner:
    def __init__(self, worker_bin: str = WORKER_BIN):
        self.proc = subprocess.Popen(
            [worker_bin],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.classic_cache: Dict[tuple, dict] = {}
        self.sim_calls = 0

    def close(self):
        if self.proc.poll() is None:
            try:
                self.proc.stdin.write("QUIT\n")
                self.proc.stdin.flush()
                self.proc.wait(timeout=3)
            except Exception:
                self.proc.kill()

    def _exec(self, cfg: HandoverConfig, do_handover: int) -> dict:
        self.proc.stdin.write(cfg.to_cmd(do_handover) + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        self.sim_calls += 1
        return json.loads(line)

    def run_classic(self, cfg: HandoverConfig) -> dict:
        key = cfg.classic_key()
        if key not in self.classic_cache:
            self.classic_cache[key] = self._exec(cfg, do_handover=0)
        return self.classic_cache[key]

    def run_neural(self, cfg: HandoverConfig) -> dict:
        return self._exec(cfg, do_handover=1)

    def evaluate_oracle(self, cfg: HandoverConfig) -> dict:
        """
        Formal zero-circularity Oracle:
          1. Evaluate Classic-Keep twin -> INVALID if rho_safe(Classic) < 0.05
          2. Evaluate Handover neural branch -> SAFETY_FAILURE if rho_safe(Neural) < 0
          3. Check inner software contracts Phi_2, Phi_3, Phi_4 (independent of J_k) -> LATENT_VIOLATION or PASS
        """
        cls = self.run_classic(cfg)
        if cls["rho_safe"] < EPS_ADM:
            return {
                "cfg": cfg,
                "verdict": "INVALID",
                "classic": cls,
                "neural": None,
            }
        nn = self.run_neural(cfg)
        if nn["rho_safe"] < 0.0:
            verdict = "SAFETY_FAILURE"
        elif nn["phi2_violated"] or nn["phi3_violated"] or nn["phi4_violated"]:
            verdict = "LATENT_VIOLATION"
        else:
            verdict = "PASS"
        return {
            "cfg": cfg,
            "verdict": verdict,
            "classic": cls,
            "neural": nn,
        }


def run_module2_attribution(runner: SimRunner, ev: dict) -> dict:
    """
    Module 2: Reverse-Chain Counterfactual Peeling (T4 -> T3 -> T2 -> Pure T1)
    + Leave-One-In causal verification using formal rho_safe flip and |Delta rho_safe| > 0.10.
    """
    assert ev["verdict"] == "SAFETY_FAILURE"
    cfg: HandoverConfig = ev["cfg"]
    nn = ev["neural"]
    raw_rho = nn["rho_safe"]

    active_sw = []
    if nn["phi4_violated"]:
        active_sw.append(4)
    if nn["phi3_violated"]:
        active_sw.append(3)
    if nn["phi2_violated"]:
        active_sw.append(2)

    cur_cfg = cfg
    cur_rho = raw_rho
    extra_sims = 0
    peel_trace = [{"stage": "RAW", "rho_safe": raw_rho, "failed": raw_rho < 0.0}]
    delta_peel: Dict[int, float] = {}
    pre_layer_cfg: Dict[int, HandoverConfig] = {}
    pre_layer_rho: Dict[int, float] = {}

    # Step A: Reverse-Chain Peeling (4 -> 3 -> 2), skipping clean layers
    for k in active_sw:
        pre_layer_cfg[k] = cur_cfg
        pre_layer_rho[k] = cur_rho
        if k == 4:
            next_cfg = replace(cur_cfg, warmup_ms=0, stale_hold_ms=0)
        elif k == 3:
            next_cfg = replace(cur_cfg, ref_gap_ms=0, drop_vel_ff=0)
        else:  # k == 2
            next_cfg = replace(cur_cfg, t2_mode=0)
        r_next = runner.run_neural(next_cfg)
        extra_sims += 1
        next_rho = r_next["rho_safe"]
        delta_peel[k] = next_rho - cur_rho
        peel_trace.append({
            "stage": f"STRIP_T{k}",
            "rho_safe": next_rho,
            "failed": next_rho < 0.0,
            "delta_rho": delta_peel[k],
        })
        cur_cfg = next_cfg
        cur_rho = next_rho

    clean_cfg = cur_cfg
    rho_clean = cur_rho

    # Detect multi-layer masking: >=2 software layers active, and peeling the first layer(s) did NOT flip FAIL -> PASS
    masking_observed = False
    if len(active_sw) >= 2 and rho_clean >= 0.0:
        # At least one intermediate peeled step still had rho < 0
        if any(step["failed"] for step in peel_trace[1:-1]):
            masking_observed = True

    # Step B: Leave-One-In causal classification
    labels: Dict[str, str] = {}
    solo_rhos: Dict[str, float] = {"T1": rho_clean}

    if rho_clean < 0.0:
        labels["T1"] = "INDEPENDENT_ROOT_CAUSE"
    else:
        labels["T1"] = "CLEAN"

    for k in active_sw:
        # Check if solo_k was already evaluated!
        if len(active_sw) == 1:
            solo_rho = raw_rho
        elif k == active_sw[-1]:
            # Right before peeling the LAST active software layer, all upstream/other peeled layers were already clean!
            solo_rho = pre_layer_rho[k]
        else:
            if k == 4:
                solo_cfg = replace(clean_cfg, warmup_ms=cfg.warmup_ms, stale_hold_ms=cfg.stale_hold_ms)
            elif k == 3:
                solo_cfg = replace(clean_cfg, ref_gap_ms=cfg.ref_gap_ms, drop_vel_ff=cfg.drop_vel_ff)
            else:
                solo_cfg = replace(clean_cfg, t2_mode=cfg.t2_mode)
            r_solo = runner.run_neural(solo_cfg)
            extra_sims += 1
            solo_rho = r_solo["rho_safe"]

        solo_rhos[f"T{k}"] = solo_rho
        delta_solo = solo_rho - rho_clean
        max_abs_delta = max(abs(delta_peel[k]), abs(delta_solo))

        if rho_clean >= 0.0 and solo_rho < 0.0:
            labels[f"T{k}"] = "INDEPENDENT_ROOT_CAUSE"
        elif max_abs_delta > CO_CAUSE_DELTA_RHO:
            labels[f"T{k}"] = "AMPLIFYING_CO_CAUSE"
        else:
            labels[f"T{k}"] = "NON_CAUSAL"

    indep_causes = [t for t, lbl in labels.items() if lbl == "INDEPENDENT_ROOT_CAUSE"]
    co_causes = [t for t, lbl in labels.items() if lbl == "AMPLIFYING_CO_CAUSE"]
    non_causal = [t for t, lbl in labels.items() if lbl == "NON_CAUSAL"]

    return {
        "active_sw": active_sw,
        "rho_raw": raw_rho,
        "rho_clean": rho_clean,
        "peel_trace": peel_trace,
        "solo_rhos": solo_rhos,
        "labels": labels,
        "independent_causes": indep_causes,
        "amplifying_co_causes": co_causes,
        "non_causal_violations": non_causal,
        "synergistic_compound": (len(indep_causes) == 0 and len(co_causes) >= 2),
        "masking_observed": masking_observed,
        "extra_sims": extra_sims,
    }


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def sample_uniform_config(rng: random.Random, regime: str) -> HandoverConfig:
    traj_type = rng.choice([0, 1, 2, 3, 4])
    V = rng.uniform(0.45, 1.95)
    R = rng.uniform(0.45, 1.45)
    t_sw = rng.uniform(2.90, 4.40)
    use_mellinger = rng.choice([0, 1])
    mass_scale = rng.uniform(0.97, 1.09)
    wx = rng.uniform(-1.4, 1.9)
    wy = rng.uniform(-1.0, 1.0)
    com_x = rng.uniform(-5.4, 5.4)
    com_y = rng.uniform(-5.4, 5.4)

    t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
    if regime == "C_native_modeA":
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 200))
        drop_vel_ff = 0 if rng.random() < 0.80 else 1
        warmup_ms = 0 if rng.random() < 0.70 else 500
        stale_hold_ms = 0
    else:
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 260))
        drop_vel_ff = 0 if rng.random() < 0.85 else 1
        warmup_ms = 0 if rng.random() < 0.72 else (500 if rng.random() < 0.25 else int(rng.uniform(40, 500)))
        stale_hold_ms = 0 if rng.random() < 0.68 else int(rng.uniform(8, 60))

    return HandoverConfig(
        traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw,
        use_mellinger=use_mellinger, mass_scale=mass_scale,
        wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
        t2_mode=t2_mode, ref_gap_ms=ref_gap_ms, drop_vel_ff=drop_vel_ff,
        warmup_ms=warmup_ms, stale_hold_ms=stale_hold_ms,
    )


def mutate_config(parent: HandoverConfig, rng: random.Random, regime: str) -> HandoverConfig:
    """
    Identical generic greybox mutation operator shared across ALL fuzzers.
    Perturbs 1 to 3 randomly chosen mission/environment/handover parameters around parent.
    """
    if rng.random() < 0.08:
        return sample_uniform_config(rng, regime)

    d = asdict(parent)
    if regime == "C_native_modeA":
        field_groups = [
            "traj_type", "V", "R", "t_sw", "use_mellinger",
            "wind", "com", "mass_scale",
            "t2_mode", "t3_ref", "t4_warmup",
        ]
    else:
        field_groups = [
            "traj_type", "V", "R", "t_sw", "use_mellinger",
            "wind", "com", "mass_scale",
            "t2_mode", "t3_ref", "t4_warmup", "t4_hold",
        ]

    n_mut = rng.choices([1, 2, 3], weights=[0.30, 0.45, 0.25])[0]
    chosen = rng.sample(field_groups, k=n_mut)

    for g in chosen:
        if g == "traj_type":
            d["traj_type"] = rng.choice([0, 1, 2, 3, 4])
        elif g == "V":
            d["V"] = clamp(d["V"] + rng.gauss(0.0, 0.38), 0.40, 2.00)
        elif g == "R":
            d["R"] = clamp(d["R"] + rng.gauss(0.0, 0.28), 0.42, 1.50)
        elif g == "t_sw":
            d["t_sw"] = clamp(d["t_sw"] + rng.gauss(0.0, 0.35), 2.80, 4.60)
        elif g == "use_mellinger":
            d["use_mellinger"] = 1 - d["use_mellinger"]
        elif g == "wind":
            d["wx"] = clamp(d["wx"] + rng.gauss(0.0, 0.75), -1.50, 2.00)
            d["wy"] = clamp(d["wy"] + rng.gauss(0.0, 0.50), -1.20, 1.20)
        elif g == "com":
            d["com_x_mm"] = clamp(d["com_x_mm"] + rng.gauss(0.0, 2.4), -5.50, 5.50)
            d["com_y_mm"] = clamp(d["com_y_mm"] + rng.gauss(0.0, 2.4), -5.50, 5.50)
        elif g == "mass_scale":
            d["mass_scale"] = clamp(d["mass_scale"] + rng.gauss(0.0, 0.04), 0.96, 1.10)
        elif g == "t2_mode":
            d["t2_mode"] = rng.choice([0, 1, 2])
        elif g == "t3_ref":
            max_gap = 200 if regime == "C_native_modeA" else 260
            r_act = rng.random()
            if r_act < 0.25:
                d["ref_gap_ms"] = 0
                d["drop_vel_ff"] = 0
            elif r_act < 0.40:
                d["drop_vel_ff"] = 1 - d["drop_vel_ff"]
            else:
                if d["ref_gap_ms"] == 0:
                    d["ref_gap_ms"] = int(rng.uniform(25, max_gap))
                else:
                    d["ref_gap_ms"] = int(clamp(d["ref_gap_ms"] + rng.gauss(0.0, 75.0), 0, max_gap))
        elif g == "t4_warmup":
            if regime == "C_native_modeA":
                d["warmup_ms"] = 500 if d["warmup_ms"] == 0 else 0
            else:
                r_act = rng.random()
                if r_act < 0.30:
                    d["warmup_ms"] = 0
                elif r_act < 0.50:
                    d["warmup_ms"] = 500
                elif d["warmup_ms"] == 0:
                    d["warmup_ms"] = int(rng.uniform(50, 500))
                else:
                    d["warmup_ms"] = int(clamp(d["warmup_ms"] + rng.gauss(0.0, 140.0), 0, 500))
        elif g == "t4_hold":
            if regime == "C_native_modeA":
                d["stale_hold_ms"] = 0
            else:
                r_act = rng.random()
                if r_act < 0.30:
                    d["stale_hold_ms"] = 0
                elif d["stale_hold_ms"] == 0:
                    d["stale_hold_ms"] = int(rng.uniform(10, 60))
                else:
                    d["stale_hold_ms"] = int(clamp(d["stale_hold_ms"] + rng.gauss(0.0, 20.0), 0, 60))

    return HandoverConfig(**d)


def get_initial_seeds(regime: str) -> List[HandoverConfig]:
    """
    4 completely benign, non-crashing initial seeds (rho_safe > +0.75, peak_tilt < 12 deg).
    """
    if regime == "A_benign_latent":
        # 4 gentle flights with realistic benign runtime contexts (all strictly safe, rho > 0.75!)
        return [
            # S0: Gentle PID J-turn, clean software
            HandoverConfig(traj_type=2, V=0.65, R=1.20, t_sw=3.65, use_mellinger=0,
                           t2_mode=0, ref_gap_ms=0, warmup_ms=0, stale_hold_ms=0),
            # S1: Gentle straight flight in upstream rlt.orig mode (latent T2 poison at com=0 -> safe 5.8 deg!)
            HandoverConfig(traj_type=0, V=0.65, R=1.10, t_sw=3.80, use_mellinger=1,
                           t2_mode=2, ref_gap_ms=0, warmup_ms=0, stale_hold_ms=0),
            # S2: Gentle straight flight with mild 30 ms commander jitter (latent T3 -> safe 6.1 deg!)
            HandoverConfig(traj_type=0, V=0.60, R=1.10, t_sw=3.60, use_mellinger=1,
                           t2_mode=0, ref_gap_ms=30, warmup_ms=0, stale_hold_ms=0),
            # S3: Gentle turn-exit with mild 12 ms delivery lag (latent T4 -> safe 7.1 deg!)
            HandoverConfig(traj_type=3, V=0.65, R=1.20, t_sw=3.56, use_mellinger=1,
                           t2_mode=0, ref_gap_ms=0, warmup_ms=0, stale_hold_ms=12),
        ]
    else:
        # Regime B (Zero-Hint 100% clean) & Regime C (Native Mode-A): ZERO faults in any initial seed!
        return [
            HandoverConfig(traj_type=0, V=0.60, R=1.20, t_sw=3.60, use_mellinger=1),
            HandoverConfig(traj_type=1, V=0.65, R=1.20, t_sw=3.70, use_mellinger=1),
            HandoverConfig(traj_type=2, V=0.65, R=1.20, t_sw=3.70, use_mellinger=0),
            HandoverConfig(traj_type=3, V=0.65, R=1.20, t_sw=3.56, use_mellinger=1),
        ]


def pick_from_ranked(scored: List[Tuple[float, dict]], rng: random.Random) -> HandoverConfig:
    """Standard top-K tournament / exploration selection from a ranked list (descending score)."""
    if not scored:
        raise ValueError("Empty archive")
    scored.sort(key=lambda x: x[0], reverse=True)
    r = rng.random()
    if r < 0.70:
        pool = scored[:min(4, len(scored))]
    elif r < 0.90:
        pool = scored[:min(10, len(scored))]
    else:
        pool = scored
    return rng.choice(pool)[1]["cfg"]


def rank_norm_scores(items: List[dict], key_fn) -> List[float]:
    """Scale-free normalized rank in [0, 1] (1.0 = highest key_fn)."""
    n = len(items)
    if n <= 1:
        return [1.0] * n
    order = sorted(range(n), key=lambda i: key_fn(items[i]))
    ranks = [0.0] * n
    for pos, idx in enumerate(order):
        ranks[idx] = pos / (n - 1.0)
    return ranks


def select_parent(method: str, valid_pool: List[dict], step_idx: int, rng: random.Random,
                  regime: str, channel_covered_proxy: Dict[int, bool]) -> Optional[HandoverConfig]:
    """Select next parent config from valid_pool (INVALID entries are NEVER in valid_pool)."""
    if method == "Random-Uniform":
        return None  # signals fresh uniform sampling

    if method == "Random-Walk":
        return rng.choice(valid_pool)["cfg"]

    if method == "Tilt-Guided":
        # Classic end-to-end tilt-guided fuzzing (peak_tilt_deg, crash gets top priority)
        scored = [
            ((90.0 if e["neural"]["crashed"] else e["neural"]["peak_tilt_deg"]), e)
            for e in valid_pool
        ]
        return pick_from_ranked(scored, rng)

    if method == "Margin-Guided":
        # Stronger end-to-end safety fuzzing using formal -rho_safe (tilt + rel alt drop + crash)
        scored = [(-e["neural"]["rho_safe"], e) for e in valid_pool]
        return pick_from_ranked(scored, rng)

    if method == "Static-Heuristic":
        # Open-loop pre-switch physical state heuristic
        scored = [
            (e["neural"]["entry_tilt_deg"] / 47.0 + e["neural"]["entry_speed_xy"] / 2.0, e)
            for e in valid_pool
        ]
        return pick_from_ranked(scored, rng)

    if method == "Lyapunov-SV":
        scored = [(e["neural"]["S_V"], e) for e in valid_pool]
        return pick_from_ranked(scored, rng)

    if method == "J_total-Guided":
        # Undecomposed total motor perturbation impulse ||A - E||_2 dt
        scored = [(e["neural"]["J_total"], e) for e in valid_pool]
        return pick_from_ranked(scored, rng)

    if method in ("Ours-Jk-Pure", "Ours-Jk+Rho", "Ours-Jk+Rho-Adap"):
        # Select target channel k in {1, 2, 3, 4}
        if method == "Ours-Jk+Rho-Adap":
            uncovered = [k for k in (1, 2, 3, 4) if not channel_covered_proxy[k]]
            if uncovered and rng.random() < 0.80:
                ch = uncovered[step_idx % len(uncovered)]
            else:
                ch = (step_idx % 4) + 1
        else:
            ch = (step_idx % 4) + 1

        # Partition valid pool by channel perturbation impulse J_k (100% from decomposition)
        eps = 1e-4
        if ch == 1:
            # Pure-T1 candidates: minimal software-channel perturbation (J2+J3+J4 tiny)
            sub = [
                e for e in valid_pool
                if (e["neural"]["J2"] + e["neural"]["J3"] + e["neural"]["J4"]) < 1e-3
            ]
            if not sub:
                sub = valid_pool
        else:
            jk_key = f"J{ch}"
            sub = [e for e in valid_pool if e["neural"][jk_key] > eps]
            if not sub:
                # Channel not yet observed in valid_pool -> explore uniformly from valid_pool
                return rng.choice(valid_pool)["cfg"]

        if method == "Ours-Jk-Pure":
            if ch == 1:
                scored = [
                    (e["neural"]["J1"] * (e["neural"]["J1"] / (e["neural"]["J1"] + e["neural"]["J2"] + e["neural"]["J3"] + e["neural"]["J4"] + 1e-9)), e)
                    for e in sub
                ]
            else:
                jk_key = f"J{ch}"
                # Prioritize channel impulse magnitude AND purity (avoid being dragged by huge other channels)
                scored = [
                    (e["neural"][jk_key], e)
                    for e in sub
                ]
            return pick_from_ranked(scored, rng)

        else:
            # Ours-Jk+Rho / Ours-Jk+Rho-Adap:
            # Scale-free rank fusion of:
            #   (a) channel impulse magnitude J_k (breaks flat plateau in safe zone)
            #   (b) channel isolation purity (favors isolating channel k over masked chaos)
            #   (c) safety proximity -rho_safe (amplifies physical margin depletion to trigger failure)
            if ch == 1:
                r_j = rank_norm_scores(sub, lambda e: e["neural"]["J1"])
                r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                scored = [
                    (0.45 * r_j[i] + 0.55 * r_rho[i] - (0.15 if sub[i]["verdict"] == "SAFETY_FAILURE" else 0.0), sub[i])
                    for i in range(len(sub))
                ]
            else:
                jk_key = f"J{ch}"
                other_keys = [f"J{o}" for o in (2, 3, 4) if o != ch]
                r_j = rank_norm_scores(sub, lambda e: e["neural"][jk_key])
                r_iso = rank_norm_scores(sub, lambda e: -sum(e["neural"][ok] for ok in other_keys))
                r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                scored = [
                    (0.35 * r_j[i] + 0.25 * r_iso[i] + 0.40 * r_rho[i] - (0.15 if sub[i]["verdict"] == "SAFETY_FAILURE" else 0.0), sub[i])
                    for i in range(len(sub))
                ]
            return pick_from_ranked(scored, rng)

    raise ValueError(f"Unknown method: {method}")


def run_single_trial(args: tuple) -> dict:
    regime, method, seed, budget = args
    rng = random.Random(seed * 10007 + hash(method) % 9973)
    runner = SimRunner()
    try:
        seeds = get_initial_seeds(regime)
        valid_pool: List[dict] = []
        all_evals: List[dict] = []
        channel_covered_proxy = {1: False, 2: False, 3: False, 4: False}

        # Evaluate initial seeds first (counted within the fixed total budget!)
        for idx, scfg in enumerate(seeds):
            ev = runner.evaluate_oracle(scfg)
            ev["step"] = idx + 1
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)

        # Fuzzing loop for remaining budget
        for step in range(len(seeds) + 1, budget + 1):
            parent = select_parent(method, valid_pool, step, rng, regime, channel_covered_proxy)
            if parent is None:
                cand = sample_uniform_config(rng, regime)
            else:
                cand = mutate_config(parent, rng, regime)

            ev = runner.evaluate_oracle(cand)
            ev["step"] = step
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)
                # Online zero-cost channel coverage proxy (uses ONLY J_k dominance + verdict, zero extra sims)
                if ev["verdict"] == "SAFETY_FAILURE":
                    nn = ev["neural"]
                    active_j = [k for k in (2, 3, 4) if nn[f"J{k}"] > 1e-4]
                    if len(active_j) == 0:
                        channel_covered_proxy[1] = True
                    elif len(active_j) == 1:
                        channel_covered_proxy[active_j[0]] = True

        # Post-hoc Module 2 Reverse-Chain Counterfactual Attribution on EVERY SAFETY_FAILURE
        invalid_count = 0
        pass_count = 0
        latent_count = 0
        latent_types = {2: 0, 3: 0, 4: 0}
        safety_failures = 0

        # Ground-truth Module-2 confirmed independent root-cause coverage & TTFF
        indep_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}
        causal_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}  # Independent OR Amplifying Co-Cause
        ttff_any: Optional[int] = None
        ttff_indep: Dict[str, Optional[int]] = {"T1": None, "T2": None, "T3": None, "T4": None}
        ttff_causal: Dict[str, Optional[int]] = {"T1": None, "T2": None, "T3": None, "T4": None}
        cov_curve_indep: List[int] = []  # cumulative distinct independent root causes at step 1..budget
        cov_curve_causal: List[int] = []
        seen_indep = set()
        seen_causal = set()
        masking_cases = 0
        synergistic_cases = 0
        non_causal_count = 0
        m2_extra_sims_list = []
        max_tel_err = 0.0
        max_cancel_ratio = 1.0
        sample_failures = []

        for ev in all_evals:
            v = ev["verdict"]
            if v == "INVALID":
                invalid_count += 1
            else:
                nn = ev["neural"]
                max_tel_err = max(max_tel_err, nn["max_telescoping_err"])
                max_cancel_ratio = max(max_cancel_ratio, nn["cancel_ratio"])
                if v == "PASS":
                    pass_count += 1
                elif v == "LATENT_VIOLATION":
                    latent_count += 1
                    if nn["phi2_violated"]: latent_types[2] += 1
                    if nn["phi3_violated"]: latent_types[3] += 1
                    if nn["phi4_violated"]: latent_types[4] += 1
                elif v == "SAFETY_FAILURE":
                    safety_failures += 1
                    if ttff_any is None:
                        ttff_any = ev["step"]
                    attr = run_module2_attribution(runner, ev)
                    m2_extra_sims_list.append(attr["extra_sims"])
                    if attr["masking_observed"]:
                        masking_cases += 1
                    if attr["synergistic_compound"]:
                        synergistic_cases += 1
                    non_causal_count += len(attr["non_causal_violations"])
                    for t in attr["independent_causes"]:
                        indep_counts[t] += 1
                        seen_indep.add(t)
                        if ttff_indep[t] is None:
                            ttff_indep[t] = ev["step"]
                    for t in (attr["independent_causes"] + attr["amplifying_co_causes"]):
                        causal_counts[t] += 1
                        seen_causal.add(t)
                        if ttff_causal[t] is None:
                            ttff_causal[t] = ev["step"]
                    if len(sample_failures) < 6:
                        sample_failures.append({
                            "step": ev["step"],
                            "cfg": asdict(ev["cfg"]),
                            "rho_classic": ev["classic"]["rho_safe"],
                            "rho_neural": nn["rho_safe"],
                            "peak_tilt": nn["peak_tilt_deg"],
                            "drop_cm": nn["max_world_drop_cm"],
                            "crashed": nn["crashed"],
                            "J": [nn["J1"], nn["J2"], nn["J3"], nn["J4"], nn["J_total"]],
                            "cancel_ratio": nn["cancel_ratio"],
                            "attr": attr,
                        })

            cov_curve_indep.append(len(seen_indep))
            cov_curve_causal.append(len(seen_causal))

        return {
            "regime": regime,
            "method": method,
            "seed": seed,
            "budget": budget,
            "invalid_filtered": invalid_count,
            "valid_evals": budget - invalid_count,
            "pass_count": pass_count,
            "latent_count": latent_count,
            "latent_types_covered": sum(1 for k in (2, 3, 4) if latent_types[k] > 0),
            "latent_types": latent_types,
            "safety_failures": safety_failures,
            "indep_classes_covered": len(seen_indep),
            "causal_classes_covered": len(seen_causal),
            "indep_counts": indep_counts,
            "causal_counts": causal_counts,
            "ttff_any": ttff_any,
            "ttff_indep": ttff_indep,
            "ttff_causal": ttff_causal,
            "cov_curve_indep": cov_curve_indep,
            "cov_curve_causal": cov_curve_causal,
            "masking_cases": masking_cases,
            "synergistic_cases": synergistic_cases,
            "non_causal_count": non_causal_count,
            "m2_avg_sims": float(np.mean(m2_extra_sims_list)) if m2_extra_sims_list else 0.0,
            "max_tel_err": max_tel_err,
            "max_cancel_ratio": max_cancel_ratio,
            "sample_failures": sample_failures,
        }
    finally:
        runner.close()


def mann_whitney_u_and_a12(x: List[float], y: List[float]) -> Tuple[float, float]:
    """
    Exact Vargha-Delaney A12 effect size and two-sided Mann-Whitney U p-value
    (normal approximation with tie correction + continuity correction).
    """
    n1, n2 = len(x), len(y)
    if n1 == 0 or n2 == 0:
        return 1.0, 0.5
    combined = [(v, 0) for v in x] + [(v, 1) for v in y]
    combined.sort(key=lambda t: t[0])
    ranks = [0.0] * (n1 + n2)
    i = 0
    tie_corr = 0.0
    while i < n1 + n2:
        j = i + 1
        while j < n1 + n2 and combined[j][0] == combined[i][0]:
            j += 1
        avg_rank = 0.5 * (i + 1 + j)
        for k in range(i, j):
            ranks[k] = avg_rank
        t = j - i
        if t > 1:
            tie_corr += (t ** 3 - t)
        i = j
    r1 = sum(ranks[k] for k in range(n1 + n2) if combined[k][1] == 0)
    u1 = r1 - n1 * (n1 + 1) / 2.0
    a12 = u1 / (n1 * n2)
    mu = n1 * n2 / 2.0
    N = n1 + n2
    var = (n1 * n2 / 12.0) * ((N + 1.0) - tie_corr / (N * (N - 1.0))) if N > 1 else 0.0
    if var <= 1e-12:
        return 1.0, a12
    z = (abs(u1 - mu) - 0.5) / math.sqrt(var)
    z = max(0.0, z)
    p = math.erfc(z / math.sqrt(2.0))
    return p, a12


def verify_initial_seeds():
    runner = SimRunner()
    try:
        print("=== Verifying All Initial Seeds Against Formal Oracle ===")
        for regime in ["A_benign_latent", "B_zero_hint_clean"]:
            print(f"\n[{regime}]")
            for i, sc in enumerate(get_initial_seeds(regime)):
                ev = runner.evaluate_oracle(sc)
                c = ev["classic"]
                n = ev["neural"]
                print(
                    f"  Seed {i}: verdict={ev['verdict']:16s} | "
                    f"cls_rho={c['rho_safe']:+.3f} (tilt={c['peak_tilt_deg']:4.1f}, drop={c['max_world_drop_cm']:4.1f}) | "
                    f"nn_rho={n['rho_safe']:+.3f} (tilt={n['peak_tilt_deg']:4.1f}, drop={n['max_world_drop_cm']:4.1f}) | "
                    f"J=[{n['J1']:.4f}, {n['J2']:.4f}, {n['J3']:.4f}, {n['J4']:.4f}]"
                )
                assert ev["verdict"] in ("PASS", "LATENT_VIOLATION"), f"Seed {i} not benign!"
                assert c["rho_safe"] >= EPS_ADM, f"Seed {i} Classic not admissible!"
                assert n["rho_safe"] >= 0.50, f"Seed {i} Neural not comfortably safe!"
    finally:
        runner.close()


def summarize_regime(regime: str, results: List[dict], methods: List[str], budget: int):
    print(f"\n{'='*118}")
    print(f"REGIME: {regime}  (Budget = {budget} evals incl. INVALID, Seeds = {len(results)//len(methods)})")
    print(f"{'='*118}")
    header = (
        f"{'Method':18s} | {'Valid':>5s} {'Inv':>4s} | {'Fail':>5s} | "
        f"{'IndepCov':>8s} {'4/4%':>5s} | {'T1%':>4s} {'T2%':>4s} {'T3%':>4s} {'T4%':>4s} | "
        f"{'CausCov':>7s} | {'Latent':>6s} | {'TTFF(1/2/3/4)':>18s}"
    )
    print(header)
    print("-" * len(header))

    by_m = {m: [r for r in results if r["method"] == m] for m in methods}
    for m in methods:
        rs = by_m[m]
        n = len(rs)
        avg_val = np.mean([r["valid_evals"] for r in rs])
        avg_inv = np.mean([r["invalid_filtered"] for r in rs])
        avg_fail = np.mean([r["safety_failures"] for r in rs])
        avg_icov = np.mean([r["indep_classes_covered"] for r in rs])
        all4 = 100.0 * np.mean([1 if r["indep_classes_covered"] == 4 else 0 for r in rs])
        t_rates = [100.0 * np.mean([1 if r["indep_counts"][f"T{k}"] > 0 else 0 for r in rs]) for k in (1, 2, 3, 4)]
        avg_ccov = np.mean([r["causal_classes_covered"] for r in rs])
        avg_lat = np.mean([r["latent_count"] for r in rs])
        # Median TTFF (budget+1 if not found) for each T1..T4
        med_ttff = []
        for k in (1, 2, 3, 4):
            vals = [r["ttff_indep"][f"T{k}"] for r in rs if r["ttff_indep"][f"T{k}"] is not None]
            med_ttff.append(f"{int(np.median(vals)):2d}" if len(vals) >= n // 2 else "--")
        ttff_str = "/".join(med_ttff)
        print(
            f"{m:18s} | {avg_val:5.1f} {avg_inv:4.1f} | {avg_fail:5.1f} | "
            f"{avg_icov:5.2f}/4  {all4:4.0f}% | {t_rates[0]:3.0f}% {t_rates[1]:3.0f}% {t_rates[2]:3.0f}% {t_rates[3]:3.0f}% | "
            f"{avg_ccov:4.2f}/4  | {avg_lat:6.1f} | {ttff_str:>18s}"
        )

    # Statistical significance vs Ours-Jk+Rho-Adap and Ours-Jk-Pure
    for ours in ["Ours-Jk-Pure", "Ours-Jk+Rho", "Ours-Jk+Rho-Adap"]:
        if ours not in by_m:
            continue
        x_cov = [r["indep_classes_covered"] for r in by_m[ours]]
        print(f"\n  [Stats: {ours} IndepCov vs Baselines (Mann-Whitney U p, Vargha-Delaney A12)]")
        for base in ["Random-Uniform", "Random-Walk", "Tilt-Guided", "Margin-Guided", "Static-Heuristic", "Lyapunov-SV", "J_total-Guided"]:
            if base not in by_m:
                continue
            y_cov = [r["indep_classes_covered"] for r in by_m[base]]
            p, a12 = mann_whitney_u_and_a12(x_cov, y_cov)
            sig = "***" if p < 0.001 else ("**" if p < 0.01 else ("*" if p < 0.05 else "ns"))
            print(f"    vs {base:17s}: mean {np.mean(x_cov):.2f} vs {np.mean(y_cov):.2f} | p={p:.4g} ({sig:3s}) | A12={a12:.3f}")


def main():
    n_seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    budget = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    regimes = sys.argv[3].split(",") if len(sys.argv) > 3 else [
        "A_benign_latent",
        "B_zero_hint_clean",
        "C_native_modeA",
    ]

    verify_initial_seeds()

    methods = [
        "Random-Uniform",
        "Random-Walk",
        "Tilt-Guided",
        "Margin-Guided",
        "Static-Heuristic",
        "Lyapunov-SV",
        "J_total-Guided",
        "Ours-Jk-Pure",
        "Ours-Jk+Rho",
        "Ours-Jk+Rho-Adap",
    ]

    all_data = {"budget": budget, "n_seeds": n_seeds, "methods": methods, "regimes": {}}
    t_start = time.perf_counter()

    for regime in regimes:
        tasks = [(regime, m, s, budget) for m in methods for s in range(1, n_seeds + 1)]
        t0 = time.perf_counter()
        with ProcessPoolExecutor(max_workers=8) as ex:
            results = list(ex.map(run_single_trial, tasks))
        dt = time.perf_counter() - t0
        summarize_regime(regime, results, methods, budget)
        print(f"  (Regime {regime} completed {len(tasks)} runs in {dt:.1f}s)")
        all_data["regimes"][regime] = results

    out_json = os.path.join(OUT_DIR, f"fuzz_validation_b{budget}_s{n_seeds}.json")
    with open(out_json, "w") as f:
        json.dump(all_data, f, indent=2)
    print(f"\nSaved full results to {out_json} (total elapsed: {time.perf_counter()-t_start:.1f}s)")


if __name__ == "__main__":
    main()
