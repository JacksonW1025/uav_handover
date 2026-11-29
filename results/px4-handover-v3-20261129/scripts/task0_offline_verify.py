#!/usr/bin/env python3
"""
Task 0: Zero-SITL Offline Verification of `oracle_metrics.py` & `ours_v3_sv.py`
across archived Phase 1-4 `mc_nn_control` and `RAPTOR` ULogs.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))

from decomposition import McnnPolicy, RaptorPolicy
from oracle_metrics import (
    build_formal_oracle,
    evaluate_mcnn_neural_run,
    evaluate_raptor_neural_run,
)
from ours_v3_sv import OursV3SVSelector


def _check_finite(obj: Any, path: str = "") -> list[str]:
    errs = []
    if isinstance(obj, float):
        if not math.isfinite(obj):
            errs.append(f"Non-finite float at {path}: {obj}")
    elif isinstance(obj, dict):
        for k, v in obj.items():
            errs.extend(_check_finite(v, f"{path}.{k}"))
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            errs.extend(_check_finite(v, f"{path}[{i}]"))
    return errs


def verify_mcnn() -> dict[str, Any]:
    print("=== TASK 0 OFFLINE CHECK: mc_nn_control ===", flush=True)
    pol = McnnPolicy()
    seeds = json.loads((PILOT_DIR / "phase1_mcnn/initial_seeds/seeds_summary.json").read_text())
    rows = []
    for lp in [PILOT_DIR / "phase1_mcnn/ledger.jsonl", PILOT_DIR / "phase4_followup/mcnn_v2/ledger.jsonl"]:
        for line in lp.read_text().splitlines():
            if line.strip():
                rows.append(json.loads(line))
    fails = [r for r in rows if r.get("confirmed_handover_failure") and list(Path(r["out_dir"]).rglob("*.ulg"))]
    # Take all 4 seeds + up to 10 diverse archived failures
    sample = []
    seen = set()
    for r in seeds + fails:
        if r["run_id"] in seen:
            continue
        seen.add(r["run_id"])
        if len(sample) < 14:
            sample.append(r)

    recs = []
    max_j_diff = 0.0
    nan_errs = []
    for r in sample:
        od = Path(r["out_dir"])
        ev = evaluate_mcnn_neural_run(od, pol)
        assert ev["status"] == "OK", f"MCNN eval failed on {r['run_id']}: {ev}"
        nan_errs.extend(_check_finite(ev, r["run_id"]))

        # Synthesize classic twin from logged classic_twin (or benign 0.90 for mild seeds)
        ct = r.get("classic_twin")
        if ct and ct.get("safe"):
            c_rho = min(1.0 - ct["max_tilt_deg"] / 45.0, 1.0 - ct["max_alt_loss_m"] / 0.80)
            cls_phys = {"status": "OK", "rho_safe": round(c_rho, 5), "safe": True}
        else:
            cls_phys = {"status": "OK", "rho_safe": 0.90, "safe": True}

        orc = build_formal_oracle("mc_nn_control", r["genome"], ev, cls_phys)
        nan_errs.extend(_check_finite(orc, f"{r['run_id']}.oracle"))

        # Compare J_1s against archived decomposition.py
        old_imp = r["decomp"]["impulses"]
        new_j1 = ev["v3_metrics"]["J_1s"]
        d_pol = abs(new_j1["T1"] - old_imp["J_pol"])
        d_ref = abs(new_j1["T3"] - old_imp["J_ref"])
        max_j_diff = max(max_j_diff, d_pol, d_ref)

        rec = {
            "run_id": r["run_id"],
            "genome": r["genome"],
            "exec_status": "OK",
            "v3_metrics": ev["v3_metrics"],
            "oracle": orc,
        }
        recs.append(rec)
        jf = ev["v3_metrics"]["J_full"]
        es = ev["v3_metrics"]["E_short"]
        c = orc["contracts"]
        print(
            f"  {r['run_id']:24s} fam={r['genome']['family']:17s} st={orc['state']:16s} "
            f"rho={orc['rho_safe_nn']:+6.3f} drho={orc['delta_rho_twin']:+6.3f} SV={ev['v3_metrics']['S_V']:6.3f} | "
            f"Jf=({jf['T1']:.3f},{jf['T2']:.3f},{jf['T3']:.3f},{jf['T4']:.4f}) "
            f"Es=({es['T1']:.4f},{es['T3']:.4f}) phi=({int(c['phi2'])},{int(c['phi3'])},{int(c['phi4'])}) cats={orc['categories']}",
            flush=True,
        )

    # Test OursV3SVSelector on the 4 initial seeds and on the full sample
    sel_seed = OursV3SVSelector()
    init_diag = sel_seed.initialize_from_seeds(recs[:4])
    p0, d0 = sel_seed.select(recs[:4], iteration=1)
    print(f"  [MCNN Ours-v3-SV on 4 seeds] init={init_diag}", flush=True)
    print(f"  [MCNN Ours-v3-SV iter 1] parent={p0['run_id']} diag={d0}", flush=True)

    sel_all = OursV3SVSelector()
    all_diag = sel_all.initialize_from_seeds(recs)
    p1, d1 = sel_all.select(recs, iteration=5)
    print(f"  [MCNN Ours-v3-SV on 14 runs] active={all_diag['active_channels']} modes={all_diag['bucket_modes']} sizes={all_diag['bucket_sizes']}", flush=True)
    print(f"  [MCNN Ours-v3-SV iter 5] parent={p1['run_id']} diag={d1}", flush=True)

    return {
        "n_checked": len(recs),
        "nan_errors": nan_errs,
        "max_j1s_diff_vs_decomp": round(max_j_diff, 6),
        "seed_init": init_diag,
        "seed_iter1": {"parent": p0["run_id"], **d0},
    }


def verify_raptor() -> dict[str, Any]:
    print("\n=== TASK 0 OFFLINE CHECK: RAPTOR ===", flush=True)
    pol = RaptorPolicy()
    seeds = json.loads((PILOT_DIR / "phase2_raptor/initial_seeds/seeds_summary.json").read_text())
    rows = []
    for lp in [PILOT_DIR / "phase2_raptor/ledger.jsonl", PILOT_DIR / "phase4_followup/raptor_v2/ledger.jsonl"]:
        for line in lp.read_text().splitlines():
            if line.strip():
                rows.append(json.loads(line))
    fails = [r for r in rows if r.get("confirmed_handover_failure") and (Path(r["out_dir"]) / "flight.ulg").exists()]
    sample = []
    seen = set()
    for r in seeds + fails:
        if r["run_id"] in seen:
            continue
        seen.add(r["run_id"])
        sample.append(r)

    recs = []
    max_j_diff = 0.0
    nan_errs = []
    for r in sample:
        od = Path(r["out_dir"])
        ev = evaluate_raptor_neural_run(od, r["genome"], pol, run_res=r.get("run_result"))
        assert ev["status"] == "OK", f"RAPTOR eval failed on {r['run_id']}: {ev}"
        nan_errs.extend(_check_finite(ev, r["run_id"]))

        ct = r.get("classic_twin")
        if ct and ct.get("safe"):
            c_rho = min(1.0 - ct["max_tilt_deg"] / 45.0, 1.0 - ct["max_alt_loss_m"] / 1.00)
            cls_phys = {"status": "OK", "rho_safe": round(c_rho, 5), "safe": True}
        else:
            cls_phys = {"status": "OK", "rho_safe": 0.90, "safe": True}

        orc = build_formal_oracle("raptor", r["genome"], ev, cls_phys)
        nan_errs.extend(_check_finite(orc, f"{r['run_id']}.oracle"))

        old_imp = r["decomp"]["impulses"]
        new_j1 = ev["v3_metrics"]["J_1s"]
        d_pol = abs(new_j1["T1"] - old_imp["J_pol"])
        d_hist = abs(new_j1["T2"] - old_imp["J_hist"])
        d_ref = abs(new_j1["T3"] - old_imp["J_ref"])
        max_j_diff = max(max_j_diff, d_pol, d_hist, d_ref)

        rec = {
            "run_id": r["run_id"],
            "genome": r["genome"],
            "exec_status": "OK",
            "v3_metrics": ev["v3_metrics"],
            "oracle": orc,
        }
        recs.append(rec)
        jf = ev["v3_metrics"]["J_full"]
        es = ev["v3_metrics"]["E_short"]
        c = orc["contracts"]
        print(
            f"  {r['run_id']:24s} fam={r['genome']['family']:14s} st={orc['state']:16s} "
            f"rho={orc['rho_safe_nn']:+6.3f} drho={orc['delta_rho_twin']:+6.3f} SV={ev['v3_metrics']['S_V']:6.3f} | "
            f"Jf=({jf['T1']:.3f},{jf['T2']:.3f},{jf['T3']:.3f},{jf['T4']:.4f}) "
            f"Es=({es['T1']:.4f},{es['T2']:.4f},{es['T3']:.4f}) phi=({int(c['phi2'])},{int(c['phi3'])},{int(c['phi4'])}) cats={orc['categories']}",
            flush=True,
        )

    sel_seed = OursV3SVSelector()
    init_diag = sel_seed.initialize_from_seeds(recs[:4])
    p0, d0 = sel_seed.select(recs[:4], iteration=1)
    print(f"  [RAPTOR Ours-v3-SV on 4 seeds] init={init_diag}", flush=True)
    print(f"  [RAPTOR Ours-v3-SV iter 1] parent={p0['run_id']} diag={d0}", flush=True)

    sel_all = OursV3SVSelector()
    all_diag = sel_all.initialize_from_seeds(recs)
    p1, d1 = sel_all.select(recs, iteration=5)
    print(f"  [RAPTOR Ours-v3-SV on {len(recs)} runs] active={all_diag['active_channels']} modes={all_diag['bucket_modes']} sizes={all_diag['bucket_sizes']}", flush=True)
    print(f"  [RAPTOR Ours-v3-SV iter 5] parent={p1['run_id']} diag={d1}", flush=True)

    return {
        "n_checked": len(recs),
        "nan_errors": nan_errs,
        "max_j1s_diff_vs_decomp": round(max_j_diff, 6),
        "seed_init": init_diag,
        "seed_iter1": {"parent": p0["run_id"], **d0},
    }


def main() -> None:
    mcnn = verify_mcnn()
    raptor = verify_raptor()
    out = {"mcnn": mcnn, "raptor": raptor}
    out_path = P5_DIR / "task0_offline_verify.json"
    out_path.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"\nSaved {out_path}", flush=True)
    assert not mcnn["nan_errors"] and not raptor["nan_errors"], f"NaN errors found: {mcnn['nan_errors']} {raptor['nan_errors']}"
    print("TASK 0 OFFLINE VERIFICATION: 100% PASS (0 NaN, 0 exceptions)!", flush=True)


if __name__ == "__main__":
    main()
