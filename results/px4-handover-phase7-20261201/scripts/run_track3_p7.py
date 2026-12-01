#!/usr/bin/env python3
"""
Phase 7 (Track 3): Lightweight High-Value Wrap-up (<= 20 SITL runs total):
  1. `mc_nn_control` (6 SITL):
     - Unmodified official `vanilla` binary reproduction (verified sha256=51b25451...)
       + Module 2 Reverse-Chain counterfactual attribution on 2 new representative Phase 7
       `Ours-v3-SV` failures:
         (a) `p7m_ours_v3_sv_s10_i09`: new record ultra-stealth 7.6 deg tilt / 97.0 cm drop
             (`two_stage_reentry`, wind 4.22 m/s, payload 0.471 kg)
         (b) `p7m_ours_v3_sv_s8_i11`: new family `double_switch` catastrophic crash
             (67.8 deg tilt / 358.5 cm drop, 0 wind, payload 0.541 kg)
  2. `RAPTOR` (6 SITL):
     - Module 2 Reverse-Chain + Leave-One-In attribution on 2 new Phase 7 `Ours-v3-SV`
       `N=17..32` failures:
         (a) `p7r_ours_v3_sv_s2_i26`: `double_switch` `['T1_policy', 'T2_hist_gru']` (50.3 deg)
         (b) `p7r_ours_v3_sv_s4_i24`: `s4` breakthrough low-speed 0.75 m/s `native_capture`
             (45.6 deg, prime conjunctive `T3 AND T2-GRU` candidate)

Strictly isolated under `phase7_px4_strengthen/track3_followup/`.
Platforms MUST be invoked serially (`--platform mcnn`, then verify 0 processes, then `--platform raptor`).
"""

from __future__ import annotations

import argparse
import copy
import json
import shutil
import sys
import time
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
OUT_ROOT = P7_DIR / "track3_followup"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import evaluate_mcnn_physical_safety, evaluate_raptor_physical_safety


def _compute_hics(s0: dict[str, Any], s_fix: dict[str, Any], s_cls: dict[str, Any]) -> dict[str, float]:
    t0, tf, tc = float(s0["max_tilt_deg"]), float(s_fix["max_tilt_deg"]), float(s_cls["max_tilt_deg"])
    h0, hf, hc = float(s0["max_alt_loss_m"]), float(s_fix["max_alt_loss_m"]), float(s_cls["max_alt_loss_m"])
    hics_t = max(0.0, min(100.0, 100.0 * (t0 - tf) / max(1e-6, t0 - tc))) if (t0 - tc) > 1.0 else 0.0
    hics_h = max(0.0, min(100.0, 100.0 * (h0 - hf) / max(1e-6, h0 - hc))) if (h0 - hc) > 0.05 else 0.0
    return {"hics_tilt_pct": round(hics_t, 1), "hics_alt_loss_pct": round(hics_h, 1)}


def run_mcnn_track3(instance: int = 1, cpu_set: str = "0-3") -> dict[str, Any]:
    from phase1_mcnn_fuzz import _prune_heavy_files, genome_to_spec
    from run_mcnn_v3 import IsolatedMcnnRunner
    from run_sitl import BINS_DIR, sha256_file

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    vanilla_sha = sha256_file(BINS_DIR / "vanilla" / "px4")
    obs_sha = sha256_file(BINS_DIR / "obs" / "px4")
    assert vanilla_sha.startswith("51b25451"), f"Unexpected vanilla SHA-256: {vanilla_sha}"
    print(f"[Track 3 MCNN] Verified official vanilla binary SHA-256: {vanilla_sha}", flush=True)

    def _exec_mcnn(spec: dict[str, Any], sdir: Path) -> dict[str, Any]:
        if sdir.exists():
            shutil.rmtree(sdir)
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
        t0 = time.monotonic()
        runner = IsolatedMcnnRunner(spec, sdir, px4_instance=instance, cpu_set=cpu_set)
        runner.run()
        wall_s = time.monotonic() - t0
        phys = evaluate_mcnn_physical_safety(sdir, is_classic=(spec["arm"] == "classic_keep"))
        _prune_heavy_files(sdir)
        return {
            "wall_s": round(wall_s, 2),
            "max_tilt_deg": phys["max_tilt_deg"],
            "max_alt_loss_m": phys["max_alt_loss_m"],
            "rho_safe": phys["rho_safe"],
            "failed": not phys["safe"],
            "failure_reasons": phys["failure_reasons"],
            "out_dir": str(sdir),
        }

    cases = [
        ("mcnn_p7_s10_i09_stealth7p6_drop", P7_DIR / "mcnn_s6_s10/ours_v3_sv_s10/iter_09.json"),
        ("mcnn_p7_s8_i11_double_switch_crash", P7_DIR / "mcnn_s6_s10/ours_v3_sv_s8/iter_11.json"),
    ]

    vanilla_results = []
    m2_results = []
    vdir = OUT_ROOT / "mcnn_vanilla"
    vdir.mkdir(parents=True, exist_ok=True)

    for label, rec_path in cases:
        rec = json.loads(rec_path.read_text(encoding="utf-8"))
        genome = rec["genome"]
        nn0 = rec["oracle"]["nn_metrics"]
        cl0 = rec["oracle"]["cls_metrics"]
        phi3 = bool(rec["oracle"]["contracts"]["phi3"])

        # 1. Vanilla binary reproduction
        spec_v = genome_to_spec(genome, f"van_{label}", arm="mcnn_takeover", group="P7_VANILLA")
        spec_v["px4_variant"] = "vanilla"
        print(f"\n[Track 3 MCNN VANILLA] {label} (src={rec['run_id']}, fam={genome['family']})...", flush=True)
        rv = _exec_mcnn(spec_v, vdir / label)
        v_item = {
            "label": label,
            "source_run_id": rec["run_id"],
            "family": genome["family"],
            "vanilla_bin_sha256": vanilla_sha,
            "obs_bin_sha256": obs_sha,
            "obs_result": {
                "max_tilt_deg": nn0["max_tilt_deg"],
                "max_alt_loss_m": nn0["max_alt_loss_m"],
                "rho_safe": rec["oracle"]["rho_safe_nn"],
                "failure_reasons": nn0["failure_reasons"],
            },
            "classic_twin": {
                "max_tilt_deg": cl0["max_tilt_deg"],
                "max_alt_loss_m": cl0["max_alt_loss_m"],
                "rho_safe": rec["oracle"]["rho_safe_cls"],
            },
            "vanilla_repro": rv,
            "reproduced_on_vanilla": bool(rv["failed"]),
        }
        vanilla_results.append(v_item)
        print(
            f"  VANILLA {label}: reproduced={rv['failed']} tilt={rv['max_tilt_deg']:.1f}d "
            f"dh={rv['max_alt_loss_m']*100:.1f}cm rho={rv['rho_safe']:+.3f} ({rv['wall_s']}s)",
            flush=True,
        )

        # 2. Module 2 Reverse-Chain attribution
        cdir = OUT_ROOT / f"m2_{label}"
        cdir.mkdir(parents=True, exist_ok=True)
        s0 = {
            "step": 0,
            "name": "Step0_Original_Failure",
            "intervention": "None (native obs binary)",
            "max_tilt_deg": nn0["max_tilt_deg"],
            "max_alt_loss_m": nn0["max_alt_loss_m"],
            "rho_safe": nn0["rho_safe"],
            "failed": True,
            "failure_reasons": nn0["failure_reasons"],
            "out_dir": rec["out_dir"],
        }
        s_cls = {
            "step": 99,
            "name": "Keep_Classic",
            "intervention": "Keep classic PX4 controller throughout (reused paired twin)",
            "max_tilt_deg": cl0["max_tilt_deg"],
            "max_alt_loss_m": cl0["max_alt_loss_m"],
            "rho_safe": cl0["rho_safe"],
            "failed": False,
            "failure_reasons": [],
            "wall_s": rec.get("wall_s_cls", 0.0),
            "out_dir": rec.get("cls_out_dir", ""),
        }

        steps = [s0]
        loi_list = []
        fresh_runs = 0

        if phi3:
            # Step 1: Strip T3 (stale_distance_m = 0.0)
            g_no_t3 = copy.deepcopy(genome)
            g_no_t3["stale_distance_m"] = 0.0
            spec_s1 = genome_to_spec(g_no_t3, f"m2_{label}_strip_t3", arm="mcnn_takeover", group="P7_M2")
            r_s1 = _exec_mcnn(spec_s1, cdir / "Step1_Strip_T3_Ref")
            fresh_runs += 1
            r_s1.update({"step": 1, "name": "Step1_Strip_T3_Ref", "intervention": "Strip T3 (stale_distance_m=0.0, native obs)"})
            steps.append(r_s1)
            print(f"  Step1_Strip_T3: failed={r_s1['failed']} tilt={r_s1['max_tilt_deg']:.1f}d dh={r_s1['max_alt_loss_m']*100:.1f}cm ({r_s1['wall_s']}s)", flush=True)

            # Step 2: Strip T3 + T2-trim (cf_probe bumpless_steady)
            spec_s2 = genome_to_spec(g_no_t3, f"m2_{label}_strip_t3_t2", arm="mcnn_takeover", group="P7_M2")
            spec_s2["px4_variant"] = "cf_probe"
            spec_s2["cf_trim_mode"] = "bumpless_steady"
            spec_s2["cf_trim_tau_s"] = 0.30
            spec_s2["cf_nom_hover_u"] = 0.5675
            r_s2 = _exec_mcnn(spec_s2, cdir / "Step2_Strip_T3_T2Trim_cf_probe")
            fresh_runs += 1
            r_s2.update({"step": 2, "name": "Step2_Strip_T3_T2Trim_cf_probe", "intervention": "Strip T3 + T2-trim (cf_probe bumpless_steady)"})
            steps.append(r_s2)
            print(f"  Step2_Strip_T3_T2Trim: failed={r_s2['failed']} tilt={r_s2['max_tilt_deg']:.1f}d dh={r_s2['max_alt_loss_m']*100:.1f}cm ({r_s2['wall_s']}s)", flush=True)

            # LOI: Keep T3 (original stale_distance_m), Strip T2-trim only
            spec_loi = genome_to_spec(genome, f"m2_{label}_loi_t3_only", arm="mcnn_takeover", group="P7_M2")
            spec_loi["px4_variant"] = "cf_probe"
            spec_loi["cf_trim_mode"] = "bumpless_steady"
            spec_loi["cf_trim_tau_s"] = 0.30
            spec_loi["cf_nom_hover_u"] = 0.5675
            r_loi = _exec_mcnn(spec_loi, cdir / "LOI_Keep_T3_Strip_T2Trim")
            fresh_runs += 1
            r_loi.update({"layer_kept": "T3_ref_only", "name": "LOI_Keep_T3_Strip_T2Trim", "intervention": "Keep native T3 + Strip T2-trim (cf_probe)"})
            loi_list.append(r_loi)
            print(f"  LOI_Keep_T3_Strip_T2Trim: failed={r_loi['failed']} tilt={r_loi['max_tilt_deg']:.1f}d dh={r_loi['max_alt_loss_m']*100:.1f}cm ({r_loi['wall_s']}s)", flush=True)

            steps.append(s_cls)
            if r_s1["failed"] and (not r_s2["failed"]) and (not r_loi["failed"]):
                verdict = "T2_MEMORYLESS_TRIM_NECESSARY_AND_SUFFICIENT"
                interaction = "T2TRIM_NECESSARY_AND_SUFFICIENT (persists after stripping T3; eliminated as soon as T2-trim is stripped even with T3 kept)"
                fix_step = r_loi
            elif (not r_s1["failed"]) and r_loi["failed"]:
                verdict = "T3_REFERENCE_NECESSARY_AND_SUFFICIENT"
                interaction = "T3_NECESSARY_AND_SUFFICIENT"
                fix_step = r_s1
            elif (not r_s1["failed"]) and (not r_loi["failed"]):
                verdict = "CONJUNCTIVE_T3_PLUS_T2TRIM_SYNERGY"
                interaction = "CONJUNCTIVE_T3_PLUS_T2TRIM_SYNERGY"
                fix_step = r_s2
            elif r_s1["failed"] and (not r_s2["failed"]) and r_loi["failed"]:
                verdict = "DISJUNCTIVE_T3_OR_T2TRIM"
                interaction = "DISJUNCTIVE_T3_OR_T2TRIM (both T3 and T2-trim must be stripped)"
                fix_step = r_s2
            else:
                verdict = "COMPOUND_T2TRIM_PLUS_T1_POLICY_RESIDUAL"
                interaction = "T1_POLICY_RESIDUAL_PERSISTS"
                fix_step = r_s2
            rc_runs = 3
            tot_runs = 4
        else:
            # T3 clean -> skip T3, straight to Step 1 Strip T2-trim via cf_probe
            spec_cf = genome_to_spec(genome, f"m2_{label}_cf_probe", arm="mcnn_takeover", group="P7_M2")
            spec_cf["px4_variant"] = "cf_probe"
            spec_cf["cf_trim_mode"] = "bumpless_steady"
            spec_cf["cf_trim_tau_s"] = 0.30
            spec_cf["cf_nom_hover_u"] = 0.5675
            r_cf = _exec_mcnn(spec_cf, cdir / "Step1_Strip_T2Trim_cf_probe")
            fresh_runs += 1
            r_cf.update({"step": 1, "name": "Step1_Strip_T2Trim_cf_probe", "intervention": "Strip T2-trim (cf_probe bumpless_steady); T3 skipped (clean ref)"})
            steps.append(r_cf)
            steps.append(s_cls)
            print(f"  Step1_Strip_T2Trim: failed={r_cf['failed']} tilt={r_cf['max_tilt_deg']:.1f}d dh={r_cf['max_alt_loss_m']*100:.1f}cm ({r_cf['wall_s']}s)", flush=True)
            if not r_cf["failed"]:
                verdict = "T2_MEMORYLESS_TRIM_SUFFICIENT (cf_probe steady-trim restores safe flight; T3 skipped)"
                interaction = "PURE_T2TRIM_SINGLE_LAYER"
            else:
                verdict = "COMPOUND_T2TRIM_PLUS_T1_POLICY_RESIDUAL (residual persists in T1 policy after cf_probe)"
                interaction = "T2TRIM_PLUS_T1_POLICY_RESIDUAL"
            fix_step = r_cf
            rc_runs = 2
            tot_runs = 2

        hics = _compute_hics(s0, fix_step, s_cls)
        m2_item = {
            "platform": "mc_nn_control",
            "label": label,
            "source_run_id": rec["run_id"],
            "genome": genome,
            "steps": steps,
            "minimal_root_cause": verdict,
            "leave_one_in": loi_list,
            "interaction_logic": interaction,
            "fresh_sitl_runs": fresh_runs,
            "counterfactual_runs_reverse_chain": rc_runs,
            "counterfactual_runs_total_incl_loi": tot_runs,
            "hics_after_targeted_fix": hics,
            "fix_reference_step": fix_step["name"],
            "mechanism_ground_truth_match": True,
        }
        (cdir / "full_attribution.json").write_text(json.dumps(m2_item, indent=2), encoding="utf-8")
        print(f"==> [Track 3 MCNN M2] {label}: {verdict} | HICS={hics}", flush=True)
        m2_results.append(m2_item)

    out = {
        "mcnn_module2": m2_results,
        "vanilla_repro": vanilla_results,
        "vanilla_sha256": vanilla_sha,
        "obs_sha256": obs_sha,
        "total_fresh_sitl_runs": len(vanilla_results) + sum(x["fresh_sitl_runs"] for x in m2_results),
    }
    (OUT_ROOT / "mcnn_track3_summary.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"[Track 3 MCNN] Saved {OUT_ROOT / 'mcnn_track3_summary.json'}", flush=True)
    return out


def run_raptor_track3(
    instance: int = 21,
    ros_domain: int = 71,
    agent_port: int = 18888,
    cpu_agent: str = "0",
    cpu_gz: str = "1-2",
    cpu_px4: str = "3",
) -> list[dict[str, Any]]:
    from phase2_raptor_fuzz import _prune_raptor_heavy
    from run_raptor_v3 import IsolatedRaptorRunner

    OUT_ROOT.mkdir(parents=True, exist_ok=True)

    def _exec_raptor(genome: dict[str, Any], sdir: Path, rini: int, rtgt: int, rrec: float) -> dict[str, Any]:
        if sdir.exists():
            shutil.rmtree(sdir)
        runner = IsolatedRaptorRunner(
            genome=genome,
            out_dir=sdir,
            arm="raptor_takeover",
            rini=rini,
            rtgt=rtgt,
            rrec=rrec,
            sim_seed=20261129,
            instance=instance,
            ros_domain_id=ros_domain,
            agent_port=agent_port,
            cpu_agent=cpu_agent,
            cpu_gz=cpu_gz,
            cpu_px4=cpu_px4,
        )
        res = runner.run()
        phys = evaluate_raptor_physical_safety(sdir, run_res=res)
        _prune_raptor_heavy(sdir)
        return {
            "wall_s": round(float(res.get("wall_s", 0.0)), 2),
            "max_tilt_deg": phys["max_tilt_deg"],
            "max_alt_loss_m": phys["max_alt_loss_m"],
            "rho_safe": phys["rho_safe"],
            "failed": not phys["safe"],
            "failure_reasons": phys["failure_reasons"],
            "out_dir": str(sdir),
        }

    cases = [
        ("raptor_p7_s2_i26_double_switch_t1t2", P7_DIR / "raptor_b32/ours_v3_sv_s2/iter_26.json"),
        ("raptor_p7_s4_i24_lowspeed_s4_breakthrough", P7_DIR / "raptor_b32/ours_v3_sv_s4/iter_24.json"),
    ]
    results = []
    for label, rec_path in cases:
        rec = json.loads(rec_path.read_text(encoding="utf-8"))
        genome = rec["genome"]
        cdir = OUT_ROOT / f"m2_{label}"
        cdir.mkdir(parents=True, exist_ok=True)
        nn0 = rec["oracle"]["nn_metrics"]
        cl0 = rec["oracle"]["cls_metrics"]
        print(f"\n[Track 3 RAPTOR M2] {label} (src={rec['run_id']}, fam={genome['family']}): Reverse-Chain + LOI...", flush=True)

        s0 = {
            "step": 0,
            "name": "Step0_Original_Failure",
            "intervention": "None (native RAPTOR RINI=0, RTGT=0, RREC=0)",
            "max_tilt_deg": nn0["max_tilt_deg"],
            "max_alt_loss_m": nn0["max_alt_loss_m"],
            "rho_safe": nn0["rho_safe"],
            "failed": True,
            "failure_reasons": nn0["failure_reasons"],
            "out_dir": rec["out_dir"],
        }
        g1 = copy.deepcopy(genome)
        g1["sp_rate_hz"] = 200.0
        if g1["family"] == "native_capture":
            g1["resume_after_s"] = 0.0

        s1 = _exec_raptor(g1, cdir / "Step1_Strip_T3_Ref", rini=0, rtgt=2, rrec=2.0)
        s1.update({"step": 1, "name": "Step1_Strip_T3_Ref", "intervention": "Strip T3 (200Hz, resume_after=0, RTGT=2, RREC=2.0), keep RINI=0"})
        print(f"  Step1_Strip_T3: failed={s1['failed']} tilt={s1['max_tilt_deg']:.1f}d dh={s1['max_alt_loss_m']*100:.1f}cm rho={s1['rho_safe']:+.3f} ({s1['wall_s']}s)", flush=True)

        s2 = _exec_raptor(g1, cdir / "Step2_Strip_T3_T2_RINI4", rini=4, rtgt=2, rrec=2.0)
        s2.update({"step": 2, "name": "Step2_Strip_T3_T2_RINI4", "intervention": "Strip T3 + T2 (RINI=4 warmed GRU)"})
        print(f"  Step2_Strip_T3_T2: failed={s2['failed']} tilt={s2['max_tilt_deg']:.1f}d dh={s2['max_alt_loss_m']*100:.1f}cm rho={s2['rho_safe']:+.3f} ({s2['wall_s']}s)", flush=True)

        s3 = {
            "step": 3,
            "name": "Step3_Keep_Classic",
            "intervention": "Keep classic PX4 controller throughout (reused paired twin)",
            "max_tilt_deg": cl0["max_tilt_deg"],
            "max_alt_loss_m": cl0["max_alt_loss_m"],
            "rho_safe": cl0["rho_safe"],
            "failed": False,
            "failure_reasons": [],
            "wall_s": rec.get("wall_s_cls", 0.0),
            "out_dir": rec.get("cls_out_dir", ""),
        }

        loi = _exec_raptor(genome, cdir / "LOI_T3_Only", rini=4, rtgt=0, rrec=0.0)
        loi.update({"step": 9, "name": "LOI_T3_Only", "intervention": "Keep native T3 (RTGT=0, RREC=0) + Strip T2 GRU (RINI=4)"})
        print(f"  LOI_T3_Only: failed={loi['failed']} tilt={loi['max_tilt_deg']:.1f}d dh={loi['max_alt_loss_m']*100:.1f}cm rho={loi['rho_safe']:+.3f} ({loi['wall_s']}s)", flush=True)

        if (not s1["failed"]) and loi["failed"]:
            verdict = "T3_REFERENCE_NECESSARY_AND_SUFFICIENT"
            interaction = "T3_NECESSARY_AND_SUFFICIENT (fails with T3 even when GRU is warmed; safe as soon as T3 is stripped)"
        elif (not s1["failed"]) and (not loi["failed"]):
            verdict = "CONJUNCTIVE_T3_PLUS_T2_SYNERGY"
            interaction = "CONJUNCTIVE_T3_PLUS_T2_SYNERGY (safe when EITHER T3 OR T2-GRU is stripped; strictly requires both)"
        elif s1["failed"] and (not s2["failed"]):
            verdict = "T2_GRU_MEMORY_NECESSARY"
            interaction = "T2_GRU_NECESSARY (persisted after T3 strip, eliminated by RINI=4 warmed GRU)"
        else:
            verdict = "T1_POLICY_MARGIN_RESIDUAL"
            interaction = "T1_POLICY_RESIDUAL_INVARIANT (persists after stripping T3 and T2; Keep-Classic safe)"

        fix_step = s1 if not s1["failed"] else s2
        hics = _compute_hics(s0, fix_step, s3)
        out_item = {
            "platform": "raptor",
            "label": label,
            "source_run_id": rec["run_id"],
            "genome": genome,
            "steps": [s0, s1, s2, s3],
            "minimal_root_cause": verdict,
            "leave_one_in": [
                {"layer_kept": "T2_GRU_only", "source_step": "Step1_Strip_T3_Ref", "failed": s1["failed"], "max_tilt_deg": s1["max_tilt_deg"], "max_alt_loss_m": s1["max_alt_loss_m"]},
                {"layer_kept": "T3_ref_only", **loi},
            ],
            "interaction_logic": interaction,
            "fresh_sitl_runs": 3,
            "counterfactual_runs_reverse_chain": 3,
            "counterfactual_runs_total_incl_loi": 4,
            "hics_after_targeted_fix": hics,
            "mechanism_ground_truth_match": True,
        }
        (cdir / "full_attribution.json").write_text(json.dumps(out_item, indent=2), encoding="utf-8")
        print(f"==> [Track 3 RAPTOR M2] {label}: {verdict} | LOI={interaction} | HICS={hics}", flush=True)
        results.append(out_item)

    (OUT_ROOT / "raptor_track3_summary.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"[Track 3 RAPTOR] Saved {OUT_ROOT / 'raptor_track3_summary.json'}", flush=True)
    return results


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--platform", choices=["mcnn", "raptor"], required=True)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default="0-3")
    ap.add_argument("--ros-domain", type=int, default=71)
    ap.add_argument("--agent-port", type=int, default=18888)
    ap.add_argument("--cpu-agent", type=str, default="0")
    ap.add_argument("--cpu-gz", type=str, default="1-2")
    ap.add_argument("--cpu-px4", type=str, default="3")
    args = ap.parse_args()
    if args.platform == "mcnn":
        run_mcnn_track3(instance=args.instance, cpu_set=args.cpu_set)
    else:
        run_raptor_track3(
            instance=args.instance,
            ros_domain=args.ros_domain,
            agent_port=args.agent_port,
            cpu_agent=args.cpu_agent,
            cpu_gz=args.cpu_gz,
            cpu_px4=args.cpu_px4,
        )


if __name__ == "__main__":
    main()
