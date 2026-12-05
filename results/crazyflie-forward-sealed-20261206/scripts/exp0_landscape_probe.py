#!/usr/bin/env python3
"""
Step 3: Empirical Landscape & Signal-Physics Probe on 4 Unmodified Crazyflie Stacks.
Zero code prior, zero bug tailoring: uniformly samples the 4-dim continuous input space
and measures failure sparsity, 6-DoF modality distribution, inertial masking, and
Spearman/AUROC predictive power of candidate B_u and H_x formulations.
"""
from __future__ import annotations

import atexit
import json
import math
import random
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")
WORKER_BIN = ROOT / "build/cf_forward_worker"

STACK_NAMES = {
    0: "pkt_pid_nowarmup",
    1: "orig_pid",
    2: "orig_mellinger",
    3: "orig_indi",
}

# Unified 4-dim continuous input bounds (pure domain physics, indoor 2m mocap arena)
BOUNDS = {
    "dx1": (-2.0, 2.0), "dy1": (-2.0, 2.0), "dz1": (-0.5, 0.5), "v1": (0.30, 1.80), "yaw1": (-180.0, 180.0),
    "dx2": (-2.0, 2.0), "dy2": (-2.0, 2.0), "dz2": (-0.5, 0.5), "v2": (0.30, 1.80), "yaw2": (-180.0, 180.0),
    "dx3": (-2.0, 2.0), "dy3": (-2.0, 2.0), "dz3": (-0.5, 0.5), "v3": (0.30, 1.80), "yaw3": (-180.0, 180.0),
    "blend": (0.0, 0.80),
    "t_sw1": (1.20, 5.50),
    "dt_n1": (0.35, 2.00),
    "dt_c2": (0.30, 1.80),
    "wx": (-2.2, 2.2), "wy": (-2.2, 2.2), "wz": (-0.5, 0.5),
    "gx": (-2.2, 2.2), "gy": (-2.2, 2.2), "gz": (-0.5, 0.5),
    "t_gust_rel": (-0.25, 0.60), "gust_dur": (0.15, 0.70),
    "mass_scale": (0.90, 1.22),
    "com_x_mm": (-3.5, 3.5), "com_y_mm": (-3.5, 3.5),
    "thrust_scale": (0.88, 1.05),
    "motor_asym": (-0.03, 0.03),
}

CONT_KEYS = list(BOUNDS.keys())


@dataclass
class Scenario:
    stack: int = 0
    z0: float = 2.0
    dx1: float = 1.0
    dy1: float = 0.0
    dz1: float = 0.0
    v1: float = 0.6
    yaw1: float = 0.0
    dx2: float = 0.0
    dy2: float = 1.0
    dz2: float = 0.0
    v2: float = 0.6
    yaw2: float = 0.0
    dx3: float = -1.0
    dy3: float = 0.0
    dz3: float = 0.0
    v3: float = 0.6
    yaw3: float = 0.0
    blend: float = 0.25
    n_switches: int = 1
    t_sw1: float = 2.4
    dt_n1: float = 1.0
    dt_c2: float = 0.6
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0
    gx: float = 0.0
    gy: float = 0.0
    gz: float = 0.0
    t_gust_rel: float = 0.05
    gust_dur: float = 0.35
    mass_scale: float = 1.0
    com_x_mm: float = 0.0
    com_y_mm: float = 0.0
    thrust_scale: float = 1.0
    motor_asym: float = 0.0

    def to_cmd(self) -> str:
        d = asdict(self)
        parts = []
        for k, v in d.items():
            if isinstance(v, int):
                parts.append(f"{k}={v}")
            else:
                parts.append(f"{k}={v:.5f}")
        return " ".join(parts)


class WorkerClient:
    def __init__(self):
        self.proc = subprocess.Popen(
            [str(WORKER_BIN)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def eval(self, sc: Scenario) -> dict:
        assert self.proc.stdin and self.proc.stdout
        self.proc.stdin.write(sc.to_cmd() + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError("Worker terminated unexpectedly")
        return json.loads(line)

    def close(self):
        if self.proc.poll() is None:
            try:
                assert self.proc.stdin
                self.proc.stdin.write("QUIT\n")
                self.proc.stdin.flush()
            except Exception:
                pass
            self.proc.wait(timeout=5)


_CLIENT: Optional[WorkerClient] = None


def _init_proc():
    global _CLIENT
    _CLIENT = WorkerClient()
    atexit.register(_CLIENT.close)


def sample_uniform(rng: random.Random, stack: int) -> Scenario:
    kw = {"stack": stack, "z0": 2.0, "n_switches": 1 if rng.random() < 0.65 else 2}
    for k, (lo, hi) in BOUNDS.items():
        kw[k] = rng.uniform(lo, hi)
    return Scenario(**kw)


def _eval_batch(args):
    stack, seed_base, n = args
    rng = random.Random(seed_base)
    assert _CLIENT is not None
    out = []
    for i in range(n):
        sc = sample_uniform(rng, stack)
        res = _CLIENT.eval(sc)
        res["cfg"] = asdict(sc)
        out.append(res)
    return out


def spearman(x: np.ndarray, y: np.ndarray) -> float:
    if len(x) < 5 or np.std(x) < 1e-12 or np.std(y) < 1e-12:
        return 0.0
    rx = np.argsort(np.argsort(x)).astype(float)
    ry = np.argsort(np.argsort(y)).astype(float)
    return float(np.corrcoef(rx, ry)[0, 1])


def auroc(scores: np.ndarray, labels: np.ndarray) -> float:
    pos = scores[labels == 1]
    neg = scores[labels == 0]
    if len(pos) == 0 or len(neg) == 0:
        return 0.5
    # Vectorized Mann-Whitney U
    diff = pos[:, None] - neg[None, :]
    return float((np.sum(diff > 0) + 0.5 * np.sum(diff == 0)) / (len(pos) * len(neg)))


def main():
    t0 = time.perf_counter()
    n_per_stack = 800
    n_workers = 8
    chunk = n_per_stack // n_workers

    summary = {}
    with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_proc) as ex:
        for stack_id, sname in STACK_NAMES.items():
            ts = time.perf_counter()
            tasks = [(stack_id, 20261204 + stack_id * 10000 + w * 100, chunk) for w in range(n_workers)]
            batches = list(ex.map(_eval_batch, tasks))
            rows = [r for b in batches for r in b]

            n_tot = len(rows)
            n_inv = sum(1 for r in rows if r["verdict"] == "INVALID")
            n_pass = sum(1 for r in rows if r["verdict"] == "PASS")
            n_fail = sum(1 for r in rows if r["verdict"] == "FAILURE")
            valid = [r for r in rows if r["verdict"] != "INVALID"]

            # Failure modality counts
            mod_counts = {"hard_ground": 0, "hard_flip": 0, "rho_z_down": 0, "rho_z_up": 0,
                          "rho_xy": 0, "rho_theta": 0, "rho_omega": 0}
            crash_only_hits = 0
            partial_crop_hits = 0  # only tilt>47 or drop>50cm or hard crash
            for r in valid:
                if r["verdict"] != "FAILURE":
                    continue
                h = r["handover"]
                if h["hard_fail"]:
                    crash_only_hits += 1
                    if h["fail_code"] == 1:
                        mod_counts["hard_ground"] += 1
                    elif h["fail_code"] == 2:
                        mod_counts["hard_flip"] += 1
                if h["hard_fail"] or h["peak_tilt_deg"] >= 47.0 or h["max_dz_down"] >= 0.50:
                    partial_crop_hits += 1
                if h["rho_z"] <= 0.0:
                    if h["max_dz_up"] > h["max_dz_down"]:
                        mod_counts["rho_z_up"] += 1
                    else:
                        mod_counts["rho_z_down"] += 1
                if h["rho_xy"] <= 0.0:
                    mod_counts["rho_xy"] += 1
                if h["rho_theta"] <= 0.0:
                    mod_counts["rho_theta"] += 1
                if h["rho_omega"] <= 0.0:
                    mod_counts["rho_omega"] += 1

            # Single-run false positives (where classic failed AND handover failed)
            single_run_fp = sum(1 for r in rows if r["verdict"] == "INVALID" and not r["pre_crashed"] and r["handover"]["rho_6dof"] <= 0.0)

            print(f"\n================ STACK {stack_id}: {sname} (N={n_tot}, {time.perf_counter()-ts:.1f}s) ================")
            print(f"  INVALID={n_inv} ({100*n_inv/n_tot:.1f}%) | PASS={n_pass} ({100*n_pass/n_tot:.1f}%) | FAILURE={n_fail} ({100*n_fail/n_tot:.1f}%, {100*n_fail/max(1,len(valid)):.1f}% of valid)")
            print(f"  Oracle comparison: 6-DoF-Twin={n_fail} | Crash-Only={crash_only_hits} | Partial-Crop(tilt+drop)={partial_crop_hits} | Single-Run FP={single_run_fp}")
            print(f"  Failure modalities (non-exclusive): {mod_counts}")

            # Signal correlation & AUROC analysis on VALID set AND on PASS set (predicting continuous -rho_N)
            y_fail = np.array([1 if r["verdict"] == "FAILURE" else 0 for r in valid])
            y_neg_rho = np.array([-r["handover"]["rho_6dof"] for r in valid])
            rc = np.array([r["classic"]["rho_6dof"] for r in valid])
            rn = np.array([r["handover"]["rho_6dof"] for r in valid])

            # PASS-only subset (where fuzzer actually has to rank non-failing parents!)
            pass_rows = [r for r in valid if r["verdict"] == "PASS"]
            pass_neg_rho = np.array([-r["handover"]["rho_6dof"] for r in pass_rows])
            pass_deg = np.array([r["classic"]["rho_6dof"] - r["handover"]["rho_6dof"] for r in pass_rows])

            # Mild PASS subset (rho_N > 0.45): tests inertial masking visibility
            mild_rows = [r for r in pass_rows if r["handover"]["rho_6dof"] > 0.45]

            cand_bu_keys = [
                "step_l2_1", "step_l2_5", "step_l2_10", "step_l2_20", "step_linf_10",
                "maxsw_step_l2_10", "maxsw_step_l2_20",
                "twin_l2_20", "twin_l2_50", "twin_l2_100", "twin_l2_150", "twin_l2_200", "twin_l2_300",
                "twin_rms_50", "twin_rms_100", "twin_rms_200",
                "twin_peak_50", "twin_peak_100", "twin_peak_200",
                "twin_coll_50", "twin_coll_100", "twin_coll_200",
                "twin_diff_50", "twin_diff_100", "twin_diff_200",
                "tv_50", "tv_100", "tv_200", "tv_diff_100",
                "sat_100", "sat_200",
            ]
            cand_dx_keys = ["vel_100", "vel_200", "tilt_100", "tilt_200", "omega_100", "omega_200"]

            sig_stats = {}
            print(f"  --- Candidate Upstream Signals (Valid N={len(valid)}, Fail={n_fail}, Pass={len(pass_rows)}, Mild={len(mild_rows)}) ---")
            print(f"  {'Signal':20s} | {'AUROC(F)':>8s} | {'Sp(val,-rn)':>11s} | {'Sp(pass,-rn)':>12s} | {'Sp(pass,deg)':>12s} | {'CV(mild)':>8s}")
            for k in cand_bu_keys:
                v_all = np.array([r["bu"][k] for r in valid])
                v_pass = np.array([r["bu"][k] for r in pass_rows])
                v_mild = np.array([r["bu"][k] for r in mild_rows])
                cv_m = float(np.std(v_mild) / (np.mean(v_mild) + 1e-9)) if len(v_mild) > 3 else 0.0
                st = {
                    "auroc_fail": auroc(v_all, y_fail),
                    "sp_valid_negrn": spearman(v_all, y_neg_rho),
                    "sp_pass_negrn": spearman(v_pass, pass_neg_rho),
                    "sp_pass_deg": spearman(v_pass, pass_deg),
                    "cv_mild": cv_m,
                }
                sig_stats[f"bu.{k}"] = st
                if k in ("step_l2_1", "step_l2_10", "maxsw_step_l2_10", "twin_l2_20", "twin_l2_50",
                         "twin_l2_100", "twin_l2_150", "twin_l2_200", "twin_l2_300",
                         "twin_rms_100", "twin_peak_100", "twin_coll_100", "twin_diff_100",
                         "tv_100", "tv_diff_100", "sat_100", "sat_200"):
                    print(f"  bu.{k:17s} | {st['auroc_fail']:8.3f} | {st['sp_valid_negrn']:+11.3f} | {st['sp_pass_negrn']:+12.3f} | {st['sp_pass_deg']:+12.3f} | {cv_m:8.3f}")

            for k in cand_dx_keys:
                v_all = np.array([r["dx"][k] for r in valid])
                v_pass = np.array([r["dx"][k] for r in pass_rows])
                v_mild = np.array([r["dx"][k] for r in mild_rows])
                cv_m = float(np.std(v_mild) / (np.mean(v_mild) + 1e-9)) if len(v_mild) > 3 else 0.0
                st = {
                    "auroc_fail": auroc(v_all, y_fail),
                    "sp_valid_negrn": spearman(v_all, y_neg_rho),
                    "sp_pass_negrn": spearman(v_pass, pass_neg_rho),
                    "sp_pass_deg": spearman(v_pass, pass_deg),
                    "cv_mild": cv_m,
                }
                sig_stats[f"dx.{k}"] = st
                print(f"  dx.{k:17s} | {st['auroc_fail']:8.3f} | {st['sp_valid_negrn']:+11.3f} | {st['sp_pass_negrn']:+12.3f} | {st['sp_pass_deg']:+12.3f} | {cv_m:8.3f}")

            # Check what drives FAILURE along the 4 input dimensions (purely observational!)
            if n_fail >= 5:
                print("  --- Input-factor correlation with FAILURE (Spearman on valid) ---")
                f_corrs = []
                for k in ["yaw1", "yaw2", "yaw3", "v1", "v2", "v3", "blend", "n_switches",
                          "t_sw1", "wx", "wy", "gx", "gy", "mass_scale", "thrust_scale", "com_x_mm", "com_y_mm"]:
                    arr = np.array([abs(r["cfg"][k]) if k in ("yaw1", "yaw2", "yaw3", "wx", "wy", "gx", "gy", "com_x_mm", "com_y_mm") else r["cfg"][k] for r in valid])
                    sp_f = spearman(arr, y_fail)
                    sp_r = spearman(arr, y_neg_rho)
                    f_corrs.append((abs(sp_r), k, sp_f, sp_r))
                f_corrs.sort(reverse=True)
                for _, k, sp_f, sp_r in f_corrs[:8]:
                    print(f"    {k:14s}: Sp(fail)={sp_f:+.3f}, Sp(-rho_N)={sp_r:+.3f}")

            summary[sname] = {
                "n_tot": n_tot, "n_inv": n_inv, "n_pass": n_pass, "n_fail": n_fail,
                "crash_only_hits": crash_only_hits, "partial_crop_hits": partial_crop_hits,
                "single_run_fp": single_run_fp, "mod_counts": mod_counts,
                "sig_stats": sig_stats,
            }

    out_path = ROOT / "exp0_landscape_probe.json"
    out_path.write_text(json.dumps(summary, indent=2))
    print(f"\nSaved landscape probe to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
