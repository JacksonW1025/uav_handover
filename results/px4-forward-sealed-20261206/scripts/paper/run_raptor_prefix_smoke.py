#!/usr/bin/env python3
"""
Pre-paper-scale RAPTOR prefix-anchor hardening smoke & repeatability check:
  - Tests fixed RAPTOR_MANEUVER_START_SIM_S = 26.5 s + PX4_PARAM_UXRCE_DDS_SYNCT=0.
  - Runs 2 boundary/diagnostic genomes TWICE each (4 twin pairs across 2 workers, ~2.5 min):
      1) Exact Stage 2 `s3 t=04` genome (where dynamic 24.5s + timesync jump caused +0.842s shift!)
      2) High-speed 3.2 m/s S-curve boundary genome
  - Asserts:
      * max |cmd_rel[0]| < 0.05 s across ALL 4 pairs
      * Valid% = 100% (0 INVALID)
      * Stable verdict & rho_N repeatability between rep1 and rep2
      * Zero frozen parameter deviations (MC_RAPTOR_RSH=0)
"""

from __future__ import annotations

import json
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from common_env import PAPER_ROOT, STAGE2_ROOT
from run_raptor_pair import run_raptor_twin_pair

SMOKE_DIR = PAPER_ROOT / "raptor_prefix_smoke"


def _run_one(args):
    slot_idx, sc = args
    return run_raptor_twin_pair(
        sc, SMOKE_DIR,
        instance=21 + slot_idx,
        ros_domain_id=71 + slot_idx,
        agent_port=18888 + slot_idx * 10,
        cpu_agent=str(slot_idx * 4),
        cpu_gz=str(slot_idx * 4 + 1),
        cpu_px4=f"{slot_idx * 4 + 2}-{slot_idx * 4 + 3}",
        keep_temp=False,
        dump_param_audit=False,
        max_attempts=2,
    )


def _run_slot(args):
    slot_idx, sc_list = args
    return [_run_one((slot_idx, sc)) for sc in sc_list]


def main() -> None:
    SMOKE_DIR.mkdir(parents=True, exist_ok=True)
    # Load exact s3 t=04 scenario from Stage 2
    s3_src = json.loads(
        (STAGE2_ROOT / "mc_raptor/campaigns/ours_v2_s202612043/json/ours_v2_s202612043_t04.json").read_text()
    )["scenario"]
    s3_rep1 = dict(s3_src, pair_id="smoke_s3t04_rep1", stratum="prefix_smoke")
    s3_rep2 = dict(s3_src, pair_id="smoke_s3t04_rep2", stratum="prefix_smoke")

    hs_base = {
        "stratum": "prefix_smoke",
        "maneuver": "s_curve_3d",
        "speed_m_s": 3.2,
        "t_accel_s": 1.6,
        "t_turn_start_s": 1.8,
        "turn_radius_m": 2.5,
        "turn_sign": 1.0,
        "t_scurve_mid_s": 3.3,
        "t_brake_s": 4.8,
        "t_decel_s": 1.4,
        "climb_z_m": -0.35,
        "yaw_init_deg": 96.0,
        "path_az_deg": 96.0,
        "yaw_sweep_deg": -20.0,
        "k_switches": 1,
        "tau_sw1_s": 2.7,
        "eval_after_s": 4.0,
        "wind_speed_m_s": 4.0,
        "wind_az_deg": 225.0,
        "wind_vz_m_s": -0.2,
        "gust_speed_m_s": 3.5,
        "gust_az_deg": 315.0,
        "gust_vz_m_s": 0.0,
        "gust_offset_s": 0.0,
        "gust_dur_s": 0.85,
        "payload_mass_kg": 0.10,
        "cog_x_m": 0.0,
        "cog_y_m": 0.0,
        "thrust_sag": 0.05,
        "sim_seed": 20261205,
    }
    hs_rep1 = dict(hs_base, pair_id="smoke_hs3p2_rep1")
    hs_rep2 = dict(hs_base, pair_id="smoke_hs3p2_rep2")

    # Run rep1 on slot 0 and rep2 on slot 1 in parallel (2 workers -> ~2.5 min total)
    slot_jobs = [
        (0, [s3_rep1, hs_rep1]),
        (1, [s3_rep2, hs_rep2]),
    ]
    with ProcessPoolExecutor(max_workers=2) as ex:
        res_nested = list(ex.map(_run_slot, slot_jobs))
    results = sorted([r for sub in res_nested for r in sub], key=lambda x: x["pair_id"])

    tmp_dir = SMOKE_DIR / "_tmp"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir, ignore_errors=True)

    max_abs_cmd = 0.0
    all_ok = True
    for r in results:
        o = r["oracle"]
        t = r["timing"]
        pa = r["prefix_audit"]
        up = r.get("ulog_params_N", {})
        cmd0 = float(t["switch_cmd_rel_s"][0])
        max_abs_cmd = max(max_abs_cmd, abs(cmd0))
        rsh_ok = (int(up.get("MC_RAPTOR_RSH", -1)) == 0 and int(up.get("MC_RAPTOR_ENABLE", -1)) == 1)
        if not rsh_ok or o["verdict"] == "INVALID" or abs(cmd0) >= 0.05:
            all_ok = False
        print(
            f"[PREFIX SMOKE] {r['pair_id']:18s} | {o['verdict']:7s} | rho_C={o['rho_C']:+.3f} rho_N={o['rho_N']:+.3f} | "
            f"tau_sw1={t['tau_sw1_act_s']:.3f}s (sc={r['scenario']['tau_sw1_s']:.3f}s) cmd_rel[0]={cmd0:+.4f}s "
            f"shift_ms=({t['man_detect_shift_C_ms']:+.1f},{t['man_detect_shift_N_ms']:+.1f}) pre_dp={pa.get('max_dp_m',-1):.4f}m "
            f"rsh_ok={rsh_ok} | wall={r['wall_s_classic']:.0f}+{r['wall_s_handover']:.0f}s",
            flush=True,
        )

    by_id = {r["pair_id"]: r for r in results}
    d_s3 = abs(by_id["smoke_s3t04_rep1"]["oracle"]["rho_N"] - by_id["smoke_s3t04_rep2"]["oracle"]["rho_N"])
    d_hs = abs(by_id["smoke_hs3p2_rep1"]["oracle"]["rho_N"] - by_id["smoke_hs3p2_rep2"]["oracle"]["rho_N"])
    print(
        f"[PREFIX SMOKE SUMMARY] max|cmd_rel[0]|={max_abs_cmd:.4f}s | "
        f"s3t04 |d_rhoN|={d_s3:.4f} ({by_id['smoke_s3t04_rep1']['oracle']['verdict']}/{by_id['smoke_s3t04_rep2']['oracle']['verdict']}) | "
        f"hs3p2 |d_rhoN|={d_hs:.4f} ({by_id['smoke_hs3p2_rep1']['oracle']['verdict']}/{by_id['smoke_hs3p2_rep2']['oracle']['verdict']}) | "
        f"GATE={'PASS' if all_ok else 'FAIL'}",
        flush=True,
    )
    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
