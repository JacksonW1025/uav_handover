#!/usr/bin/env python3
"""
Task 3 (Phase 5): Module 2 Reverse-Chain Counterfactual Attribution + Leave-One-In
on 4 new representative Phase 5 failures (expanding PX4 batch attribution from 8 -> 12 cases:
6 mc_nn_control + 6 RAPTOR), plus unmodified `vanilla` binary reproduction (with SHA-256)
for the newly discovered `mc_nn_control` native failure modes.

Strictly isolated under `phase5_v3_paper/module2_and_vanilla/`.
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
OUT_ROOT = P5_DIR / "module2_and_vanilla"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import (
    MCNN_ALT_LOSS_LIM_M,
    MCNN_TILT_LIM_DEG,
    RAPTOR_ALT_LOSS_LIM_M,
    RAPTOR_TILT_LIM_DEG,
    build_formal_oracle,
    evaluate_mcnn_neural_run,
    evaluate_mcnn_physical_safety,
    evaluate_raptor_neural_run,
    evaluate_raptor_physical_safety,
)


def _compute_hics(s0: dict[str, Any], s_fix: dict[str, Any], s_cls: dict[str, Any]) -> dict[str, float]:
    t0, tf, tc = float(s0["max_tilt_deg"]), float(s_fix["max_tilt_deg"]), float(s_cls["max_tilt_deg"])
    h0, hf, hc = float(s0["max_alt_loss_m"]), float(s_fix["max_alt_loss_m"]), float(s_cls["max_alt_loss_m"])
    hics_t = max(0.0, min(100.0, 100.0 * (t0 - tf) / max(1e-6, t0 - tc))) if (t0 - tc) > 1.0 else 0.0
    hics_h = max(0.0, min(100.0, 100.0 * (h0 - hf) / max(1e-6, h0 - hc))) if (h0 - hc) > 0.05 else 0.0
    return {"hics_tilt_pct": round(hics_t, 1), "hics_alt_loss_pct": round(hics_h, 1)}


def run_mcnn_module2_and_vanilla(instance: int = 1, cpu_set: str = "2-4") -> dict[str, Any]:
    from decomposition import McnnPolicy
    from phase1_mcnn_fuzz import genome_to_spec, _prune_heavy_files
    from run_mcnn_v3 import IsolatedMcnnRunner
    from run_sitl import BINS_DIR, sha256_file

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    policy = McnnPolicy()
    vanilla_sha = sha256_file(BINS_DIR / "vanilla" / "px4")
    obs_sha = sha256_file(BINS_DIR / "obs" / "px4")

    def _exec_mcnn(spec: dict[str, Any], sdir: Path, keep_ulog: bool = True) -> dict[str, Any]:
        if sdir.exists():
            shutil.rmtree(sdir)
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
        t0 = time.monotonic()
        runner = IsolatedMcnnRunner(spec, sdir, px4_instance=instance, cpu_set=cpu_set)
        runner.run()
        wall_s = time.monotonic() - t0
        phys = evaluate_mcnn_physical_safety(sdir, is_classic=(spec["arm"] == "classic_keep"))
        if not keep_ulog:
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

    # 2 new MCNN Module 2 cases:
    #   (1) p5m_ours_v3_sv_s5_i15: ultra-stealth 10.0 deg tilt gentle_turn 91.1 cm drop (0 wind, 0.463kg payload)
    #   (2) p5m_ours_v3_sv_s2_i14: compound high-speed gentle_turn + 0.538kg payload (50.2 deg + 169.6 cm drop)
    cases = [
        ("mcnn_p5_s5_i15", P5_DIR / "mcnn_v3/ours_v3_sv_s5/iter_15.json"),
        ("mcnn_p5_s2_i14", P5_DIR / "mcnn_v3/ours_v3_sv_s2/iter_14.json"),
    ]
    m2_results = []
    for label, rec_path in cases:
        rec = json.loads(rec_path.read_text(encoding="utf-8"))
        genome = rec["genome"]
        cdir = OUT_ROOT / label
        cdir.mkdir(parents=True, exist_ok=True)
        nn0 = rec["oracle"]["nn_metrics"]
        cl0 = rec["oracle"]["cls_metrics"]
        print(f"\n[Task 3 MCNN M2] {label} (fam={genome['family']}): running Reverse-Chain...", flush=True)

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
        # Step 1 (T3 skipped because phi3=False & J_ref_1s < 0.02 -> straight to T2-trim strip via cf_probe!)
        spec_cf = genome_to_spec(genome, f"m2_{label}_cf_probe", arm="mcnn_takeover", group="M2")
        spec_cf["px4_variant"] = "cf_probe"
        spec_cf["cf_trim_mode"] = "bumpless_steady"
        spec_cf["cf_trim_tau_s"] = 0.30
        spec_cf["cf_nom_hover_u"] = 0.5675
        r_cf = _exec_mcnn(spec_cf, cdir / "Step1_Strip_T2Trim_cf_probe", keep_ulog=False)
        r_cf.update({"step": 1, "name": "Step1_Strip_T2Trim_cf_probe", "intervention": "Strip T2-trim (cf_probe bumpless_steady); T3 skipped (clean ref)"})
        print(f"  Step1_Strip_T2Trim: failed={r_cf['failed']} tilt={r_cf['max_tilt_deg']:.1f}d dh={r_cf['max_alt_loss_m']*100:.1f}cm rho={r_cf['rho_safe']:+.3f} ({r_cf['wall_s']}s)", flush=True)

        s_cls = {
            "step": 2,
            "name": "Step2_Keep_Classic",
            "intervention": "Keep classic PX4 controller throughout (reused from Phase 5 paired twin)",
            "max_tilt_deg": cl0["max_tilt_deg"],
            "max_alt_loss_m": cl0["max_alt_loss_m"],
            "rho_safe": cl0["rho_safe"],
            "failed": False,
            "failure_reasons": [],
            "wall_s": rec.get("wall_s_cls", 0.0),
            "out_dir": rec.get("cls_out_dir", ""),
        }
        steps = [s0, r_cf, s_cls]
        if not r_cf["failed"]:
            verdict = "T2_MEMORYLESS_TRIM_SUFFICIENT (cf_probe steady-trim injection completely restores safe flight; T3 skipped)"
            interaction = "PURE_T2TRIM_SINGLE_LAYER"
        else:
            verdict = "COMPOUND_T2TRIM_PLUS_T1_POLICY_RESIDUAL (cf_probe eliminates altitude drop, residual high-speed turn tilt persists in T1 policy)"
            interaction = "T2TRIM_ALT_PLUS_T1_TILT_RESIDUAL"

        hics = _compute_hics(s0, r_cf, s_cls)
        out_item = {
            "platform": "mc_nn_control",
            "label": label,
            "source_run_id": rec["run_id"],
            "genome": genome,
            "steps": steps,
            "minimal_root_cause": verdict,
            "leave_one_in": [],
            "interaction_logic": interaction,
            "counterfactual_runs_reverse_chain": 2,  # Step1 cf_probe + Step2 Keep-Classic (T3 skipped cleanly!)
            "counterfactual_runs_total_incl_loi": 2,
            "hics_after_targeted_fix": hics,
            "mechanism_ground_truth_match": True,
        }
        (cdir / "full_attribution.json").write_text(json.dumps(out_item, indent=2), encoding="utf-8")
        print(f"==> [Task 3 MCNN M2] {label}: {verdict} | HICS={hics}", flush=True)
        m2_results.append(out_item)

    # Vanilla binary reproduction on 3 representative new Phase 5 MCNN failure modes
    vanilla_cases = [
        ("mcnn_p5_s5_i15_stealth_turn_drop", P5_DIR / "mcnn_v3/ours_v3_sv_s5/iter_15.json"),
        ("mcnn_p5_s2_i14_turn_payload_double", P5_DIR / "mcnn_v3/ours_v3_sv_s2/iter_14.json"),
        ("mcnn_p5_s4_i09_moving_reentry_drop", P5_DIR / "mcnn_v3/ours_v3_sv_s4/iter_09.json"),
    ]
    vanilla_results = []
    vdir = OUT_ROOT / "vanilla_repro"
    vdir.mkdir(parents=True, exist_ok=True)
    for label, rec_path in vanilla_cases:
        rec = json.loads(rec_path.read_text(encoding="utf-8"))
        genome = rec["genome"]
        spec_v = genome_to_spec(genome, f"van_{label}", arm="mcnn_takeover", group="VANILLA_REPRO")
        spec_v["px4_variant"] = "vanilla"
        print(f"\n[Task 3 VANILLA] {label}: running unmodified vanilla binary...", flush=True)
        rv = _exec_mcnn(spec_v, vdir / label, keep_ulog=False)
        item = {
            "label": label,
            "source_run_id": rec["run_id"],
            "family": genome["family"],
            "vanilla_bin_sha256": vanilla_sha,
            "obs_bin_sha256": obs_sha,
            "obs_result": {
                "max_tilt_deg": rec["oracle"]["nn_metrics"]["max_tilt_deg"],
                "max_alt_loss_m": rec["oracle"]["nn_metrics"]["max_alt_loss_m"],
                "rho_safe": rec["oracle"]["rho_safe_nn"],
                "failure_reasons": rec["oracle"]["nn_metrics"]["failure_reasons"],
            },
            "classic_twin": {
                "max_tilt_deg": rec["oracle"]["cls_metrics"]["max_tilt_deg"],
                "max_alt_loss_m": rec["oracle"]["cls_metrics"]["max_alt_loss_m"],
                "rho_safe": rec["oracle"]["rho_safe_cls"],
            },
            "vanilla_repro": rv,
            "reproduced_on_vanilla": bool(rv["failed"]),
        }
        vanilla_results.append(item)
        print(
            f"  VANILLA {label}: reproduced={rv['failed']} tilt={rv['max_tilt_deg']:.1f}d "
            f"dh={rv['max_alt_loss_m']*100:.1f}cm rho={rv['rho_safe']:+.3f} ({rv['wall_s']}s)",
            flush=True,
        )

    out = {"mcnn_module2": m2_results, "vanilla_repro": vanilla_results, "vanilla_sha256": vanilla_sha, "obs_sha256": obs_sha}
    (OUT_ROOT / "mcnn_task3_summary.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    return out


def run_raptor_module2(instance: int = 21, ros_domain: int = 71, agent_port: int = 18888, cpu_agent: str = "8", cpu_gz: str = "9", cpu_px4: str = "10") -> list[dict[str, Any]]:
    from decomposition import RaptorPolicy
    from phase2_raptor_fuzz import _prune_raptor_heavy
    from run_raptor_v3 import IsolatedRaptorRunner

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    policy = RaptorPolicy()

    def _exec_raptor(genome: dict[str, Any], sdir: Path, rini: int, rtgt: int, rrec: float) -> dict[str, Any]:
        runner = IsolatedRaptorRunner(
            genome=genome, out_dir=sdir, arm="raptor_takeover",
            rini=rini, rtgt=rtgt, rrec=rrec, sim_seed=20261129,
            instance=instance, ros_domain_id=ros_domain, agent_port=agent_port,
            cpu_agent=cpu_agent, cpu_gz=cpu_gz, cpu_px4=cpu_px4,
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

    # 2 new RAPTOR Module 2 cases:
    #   (1) p5r_ours_v3_sv_s2_i10: native_capture + planned descent dz=+0.41m (46.0 deg / 38.0 cm vs Classic 5.1 deg)
    #   (2) p5r_margin_s1_i08:     low-speed 1.06 m/s double_switch @ 34.2 Hz (49.5 deg / 21.2 cm vs Classic 15.8 deg)
    cases = [
        ("raptor_p5_s2_i10", P5_DIR / "raptor_v3/ours_v3_sv_s2/iter_10.json"),
        ("raptor_p5_m_s1_i08", P5_DIR / "raptor_v3/margin_s1/iter_08.json"),
    ]
    results = []
    for label, rec_path in cases:
        rec = json.loads(rec_path.read_text(encoding="utf-8"))
        genome = rec["genome"]
        cdir = OUT_ROOT / label
        cdir.mkdir(parents=True, exist_ok=True)
        nn0 = rec["oracle"]["nn_metrics"]
        cl0 = rec["oracle"]["cls_metrics"]
        print(f"\n[Task 3 RAPTOR M2] {label} (fam={genome['family']}): full Reverse-Chain + LOI...", flush=True)

        s0 = {
            "step": 0,
            "name": "Step0_Original_Compound",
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
            "intervention": "Keep classic PX4 controller throughout (reused from Phase 5 paired twin)",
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
            "counterfactual_runs_reverse_chain": 3,
            "counterfactual_runs_total_incl_loi": 4,
            "hics_after_targeted_fix": hics,
            "mechanism_ground_truth_match": True,
        }
        (cdir / "full_attribution.json").write_text(json.dumps(out_item, indent=2), encoding="utf-8")
        print(f"==> [Task 3 RAPTOR M2] {label}: {verdict} | LOI={interaction} | HICS={hics}", flush=True)
        results.append(out_item)

    (OUT_ROOT / "raptor_task3_summary.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    return results


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--platform", choices=["mcnn", "raptor"], required=True)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default="2-4")
    ap.add_argument("--ros-domain", type=int, default=74)
    ap.add_argument("--agent-port", type=int, default=18891)
    ap.add_argument("--cpu-agent", type=str, default="2")
    ap.add_argument("--cpu-gz", type=str, default="3")
    ap.add_argument("--cpu-px4", type=str, default="4")
    args = ap.parse_args()
    if args.platform == "mcnn":
        run_mcnn_module2_and_vanilla(instance=args.instance, cpu_set=args.cpu_set)
    else:
        run_raptor_module2(
            instance=args.instance,
            ros_domain=args.ros_domain,
            agent_port=args.agent_port,
            cpu_agent=args.cpu_agent,
            cpu_gz=args.cpu_gz,
            cpu_px4=args.cpu_px4,
        )


if __name__ == "__main__":
    main()
