#!/usr/bin/env python3
"""
Task 0: Zero-SITL Offline Verification & Historical Log Replay for `OursV3PlusSelector`.

All 5 mandatory assertions (+ attribution-aligned UCB check) must PASS before any SITL runs.
Strictly read-only on `phase5_v3_paper/`.
"""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P6_DIR = PILOT_DIR / "phase6_v3plus"

sys.path.insert(0, str(P6_DIR))
from ours_v3_plus import OursV3PlusSelector, extract_v3plus_fields


def _load_iters(arm_dir: Path, max_it: int = 16) -> list[dict[str, Any]]:
    recs = []
    for it in range(1, max_it + 1):
        fp = arm_dir / f"iter_{it:02d}.json"
        if fp.exists():
            recs.append(json.loads(fp.read_text(encoding="utf-8")))
    return recs


def _make_synth_rec(
    run_id: str,
    j1s: tuple[float, float, float, float],
    e_short: tuple[float, float, float, float],
    phi: tuple[bool, bool, bool],
    rho_s2: float = 0.85,
    rho_s3: float = 0.90,
    rho_s1: float = 0.95,
    cls_rho: float = 0.95,
    sv: float = 0.1,
    is_fail: bool = False,
) -> dict[str, Any]:
    rho_safe = -0.10 if is_fail else min(rho_s1, rho_s2, rho_s3)
    state = "SAFETY_FAILURE" if is_fail else ("LATENT_VIOLATION" if any(phi) else "PASS")
    return {
        "run_id": run_id,
        "exec_status": "OK",
        "v3_metrics": {
            "J_full": {"T1": j1s[0] * 1.5, "T2": j1s[1] * 1.5, "T3": j1s[2] * 1.5, "T4": j1s[3] * 1.5},
            "J_1s": {"T1": j1s[0], "T2": j1s[1], "T3": j1s[2], "T4": j1s[3]},
            "E_short": {"T1": e_short[0], "T2": e_short[1], "T3": e_short[2], "T4": e_short[3]},
            "S_V": sv,
        },
        "oracle": {
            "state": state,
            "rho_safe_nn": rho_safe,
            "rho_safe_cls": cls_rho,
            "delta_rho_twin": cls_rho - rho_safe,
            "nn_metrics": {"rho_s1": rho_s1, "rho_s2": rho_s2, "rho_s3": rho_s3, "rho_safe": rho_safe},
            "cls_metrics": {"rho_s1": cls_rho, "rho_s2": cls_rho, "rho_s3": cls_rho, "rho_safe": cls_rho},
            "contracts": {"phi2": phi[0], "phi3": phi[1], "phi4": phi[2]},
        },
    }


def check_1_raptor_partitioning() -> dict[str, Any]:
    print("=== [Check 1] RAPTOR Three-State Partitioning (Seeds + s4 full history) ===", flush=True)
    seeds = json.loads((P5_DIR / "raptor_v3/initial_seeds_v3.json").read_text(encoding="utf-8"))
    s4_iters = _load_iters(P5_DIR / "raptor_v3/ours_v3_sv_s4", 16)

    sel = OursV3PlusSelector()
    init_diag = sel.initialize_from_seeds(seeds)
    active0, buckets0, modes0, states0 = sel._build_buckets(seeds)
    assert states0 == {"T2": "omnipresent", "T3": "selective", "T4": "dormant"}, f"Unexpected seed states: {states0}"
    assert active0 == ["T1", "T3"], f"Expected exactly ['T1', 'T3'] on RAPTOR seeds, got {active0}"
    ids_t1_0 = {r["run_id"] for r in buckets0["T1"]}
    ids_t3_0 = {r["run_id"] for r in buckets0["T3"]}
    assert ids_t1_0.isdisjoint(ids_t3_0), f"Overlapping seed buckets: {ids_t1_0 & ids_t3_0}"
    assert len(ids_t1_0) + len(ids_t3_0) == len(seeds), "Seed buckets do not partition corpus!"
    assert "fallback_rank_dom" not in modes0.values(), f"Unexpected fallback mode on seeds: {modes0}"

    # Verify across EVERY incremental step of s4 (iters 1..16)
    corpus = list(seeds)
    step_summaries = []
    for rec in s4_iters:
        if rec["exec_status"] == "OK" and rec["oracle"]["state"] != "INVALID":
            corpus.append(rec)
        active, buckets, modes, states = sel._build_buckets(corpus)
        assert states == {"T2": "omnipresent", "T3": "selective", "T4": "dormant"}, (
            f"Iter {rec['iter']} states mismatch: {states}"
        )
        assert active == ["T1", "T3"], f"Iter {rec['iter']} expected ['T1', 'T3'], got {active}"
        id1 = {r["run_id"] for r in buckets["T1"]}
        id3 = {r["run_id"] for r in buckets["T3"]}
        assert id1.isdisjoint(id3), f"Iter {rec['iter']} overlapping buckets: {id1 & id3}"
        assert len(id1) + len(id3) == len(corpus), f"Iter {rec['iter']} partition size mismatch"
        assert "fallback_rank_dom" not in modes.values(), f"Iter {rec['iter']} fell back to Top-35%: {modes}"
        step_summaries.append({"iter": rec["iter"], "T1": len(id1), "T3": len(id3), "modes": modes})

    print(
        f"  PASS: RAPTOR seeds -> states={states0}, buckets={{T1:{len(ids_t1_0)}, T3:{len(ids_t3_0)}}}; "
        f"s4 full history (M={len(corpus)}) -> 16/16 steps strictly 2 disjoint clean buckets {{T1:{step_summaries[-1]['T1']}, T3:{step_summaries[-1]['T3']}}}",
        flush=True,
    )
    return {
        "pass": True,
        "seed_states": states0,
        "seed_bucket_sizes": {"T1": len(ids_t1_0), "T3": len(ids_t3_0)},
        "s4_final_bucket_sizes": {"T1": step_summaries[-1]["T1"], "T3": step_summaries[-1]["T3"]},
        "s4_modes": step_summaries[-1]["modes"],
    }


def check_2_raptor_s5_descent_decoupling() -> dict[str, Any]:
    print("=== [Check 2] RAPTOR s5 Planned-Descent S1 Decoupling ===", flush=True)
    seeds = json.loads((P5_DIR / "raptor_v3/initial_seeds_v3.json").read_text(encoding="utf-8"))
    s5_iters = _load_iters(P5_DIR / "raptor_v3/ours_v3_sv_s5", 16)
    corpus = list(seeds) + [r for r in s5_iters if r["exec_status"] == "OK" and r["oracle"]["state"] != "INVALID"]

    descent_lines = []
    for r in s5_iters:
        if r["genome"]["family"] == "line" and float(r["genome"].get("climb_z_m", 0.0)) >= 0.4:
            it = extract_v3plus_fields(r)
            descent_lines.append((r["run_id"], it["rho_nn"], it["rho_ctrl_nn"], it["d_rho_ctrl"], r["oracle"]["nn_metrics"]["max_tilt_deg"]))
            assert it["rho_ctrl_nn"] > 0.85, (
                f"Planned-descent line {r['run_id']} expected rho_ctrl_nn > 0.85, got {it['rho_ctrl_nn']}"
            )
    assert len(descent_lines) >= 4, f"Expected >=4 planned-descent line runs in s5, found {len(descent_lines)}"

    # Score inside T1 (base bucket) and confirm high-tilt turn/double_switch ranks WELL above planned-descent lines!
    sel = OursV3PlusSelector()
    sel.initialize_from_seeds(seeds)
    active, buckets, _, _ = sel._build_buckets(corpus)
    assert "T1" in buckets
    cands, _ = sel.score_bucket_items("T1", buckets["T1"])
    rank_by_id = {c["run_id"]: idx for idx, c in enumerate(cands)}
    top_cand = cands[0]
    top_fam = top_cand["rec"]["genome"]["family"]
    top_tilt = float(top_cand["rec"]["oracle"]["nn_metrics"]["max_tilt_deg"])
    t1_descent_ids = [rid for rid, *_ in descent_lines if rid in rank_by_id]
    assert t1_descent_ids, "Expected planned-descent line runs inside T1 bucket"
    min_descent_rank = min(rank_by_id[rid] for rid in t1_descent_ids)
    # Also verify turn/high-tilt runs (R2_mild_turn or it09 double_switch 10.8deg) beat ALL planned-descent lines
    high_tilt_ids = [
        c["run_id"] for c in cands
        if float(c["rec"]["oracle"]["nn_metrics"]["max_tilt_deg"]) >= 7.0
    ]
    assert high_tilt_ids, "Expected high-tilt runs in T1 bucket"
    worst_high_tilt_rank = max(rank_by_id[rid] for rid in high_tilt_ids)
    assert worst_high_tilt_rank < min_descent_rank, (
        f"High-tilt runs (worst rank {worst_high_tilt_rank}) should outrank all planned-descent lines (best rank {min_descent_rank})"
    )

    print(
        f"  PASS: {len(descent_lines)} planned-descent lines restored to rho_ctrl_nn in "
        f"[{min(x[2] for x in descent_lines):.3f}, {max(x[2] for x in descent_lines):.3f}] (>0.85); "
        f"T1 top={top_cand['run_id']} ({top_fam}, tilt={top_tilt:.1f}deg, rank 0) vs "
        f"planned-descent best rank={min_descent_rank}/{len(cands)-1}",
        flush=True,
    )
    return {
        "pass": True,
        "descent_line_runs": [
            {"run_id": rid, "rho_safe_nn": round(rs, 4), "rho_ctrl_nn": round(rc, 4), "d_rho_ctrl": round(dr, 4), "tilt_deg": round(t, 2)}
            for rid, rs, rc, dr, t in descent_lines
        ],
        "t1_top_run": {"run_id": top_cand["run_id"], "family": top_fam, "tilt_deg": round(top_tilt, 2)},
        "t1_worst_high_tilt_rank": worst_high_tilt_rank,
        "t1_best_descent_line_rank": min_descent_rank,
        "t1_bucket_size": len(cands),
    }


def check_3_raptor_s4_cliff_lock() -> dict[str, Any]:
    print("=== [Check 3] RAPTOR s4 44.8 deg Cliff-Lock (nsel=0,1,2 & UCB #1) ===", flush=True)
    seeds = json.loads((P5_DIR / "raptor_v3/initial_seeds_v3.json").read_text(encoding="utf-8"))
    s4_1_6 = _load_iters(P5_DIR / "raptor_v3/ours_v3_sv_s4", 6)
    cliff_rec = s4_1_6[5]
    cliff_id = cliff_rec["run_id"]
    cliff_tilt = float(cliff_rec["oracle"]["nn_metrics"]["max_tilt_deg"])
    assert cliff_tilt >= 44.5, f"Expected iter 6 to be ~44.8 deg cliff sample, got {cliff_tilt}"

    # Replay selector state cleanly through iter 1..6 using s4 records
    sel = OursV3PlusSelector()
    sel.initialize_from_seeds(seeds)
    corpus = list(seeds)
    for rec in s4_1_6:
        corpus.append(rec)
        # Attribute prior selections according to the actual bucket so n_bucket reflects 6 prior steps
        active, buckets, _, _ = sel._build_buckets(corpus)
        ch = "T3" if any(r["run_id"] == rec["run_id"] for r in buckets.get("T3", [])) else "T1"
        sel.update(ch, rec, corpus)

    # Confirm T3 is uncovered and contains cliff_id
    active, buckets, _, _ = sel._build_buckets(corpus)
    assert active == ["T1", "T3"]
    assert sel.covered["T3"] == 0
    assert any(r["run_id"] == cliff_id for r in buckets["T3"]), f"Cliff sample {cliff_id} not in T3!"

    # Call select() 3 consecutive times (nsel = 0, 1, 2 for cliff_id) and assert:
    #   (a) T3 wins UCB #1 (even with repeated selections!)
    #   (b) cliff_id is #1 inside T3 and gets selected as parent for nsel = 0, 1, 2!
    select_trace = []
    for step_offset in range(3):
        nsel_before = sel.n_parent_sel.get(cliff_id, 0)
        assert nsel_before == step_offset, f"Expected nsel={step_offset}, got {nsel_before}"
        parent, diag = sel.select(corpus, iteration=7 + step_offset)
        assert diag["selected_channel"] == "T3", (
            f"At nsel={nsel_before}, expected UCB to lock onto T3, got {diag['selected_channel']} (ucb={diag['ucb_scores']})"
        )
        assert parent["run_id"] == cliff_id, (
            f"At nsel={nsel_before}, expected 44.8deg cliff sample {cliff_id} to be #1 in T3, got {parent['run_id']}"
        )
        assert diag["cliff_proximity"]["T3"] > 0.99, f"Expected p_T3 > 0.99, got {diag['cliff_proximity']}"
        select_trace.append(
            {
                "nsel_before": nsel_before,
                "iteration": 7 + step_offset,
                "selected_channel": diag["selected_channel"],
                "parent_id": parent["run_id"],
                "ucb_scores": diag["ucb_scores"],
                "cliff_proximity": diag["cliff_proximity"],
                "parent_score_adj": diag["parent_score_adj"],
            }
        )
        # Simulate non-failing child update on T3 (n_bucket['T3'] increments, no progress) so UCB pressure grows
        sel.n_bucket["T3"] += 1

    print(
        f"  PASS: {cliff_id} ({cliff_tilt:.1f}deg, p_T3={select_trace[0]['cliff_proximity']['T3']:.4f}) "
        f"won UCB #1 and bucket #1 at nsel=0, 1, 2: UCB(T3 vs T1) = "
        f"{[(t['ucb_scores']['T3'], t['ucb_scores']['T1']) for t in select_trace]}",
        flush=True,
    )
    return {"pass": True, "cliff_id": cliff_id, "cliff_tilt_deg": cliff_tilt, "trace": select_trace}


def check_4_mcnn_no_regression() -> dict[str, Any]:
    print("=== [Check 4] MCNN Clean 2-Bucket Non-Regression ===", flush=True)
    seeds = json.loads((P5_DIR / "mcnn_v3/initial_seeds_v3.json").read_text(encoding="utf-8"))
    sel = OursV3PlusSelector()
    init_diag = sel.initialize_from_seeds(seeds)
    active, buckets, modes, states = sel._build_buckets(seeds)
    assert states == {"T2": "dormant", "T3": "selective", "T4": "dormant"}, f"Unexpected MCNN states: {states}"
    assert active == ["T1", "T3"], f"Expected ['T1', 'T3'] on MCNN seeds, got {active}"
    assert modes == {"T1": "isolated", "T3": "isolated"}, f"Expected clean isolated modes, got {modes}"
    assert len(buckets["T1"]) == 3 and len(buckets["T3"]) == 1, f"Unexpected MCNN bucket sizes: {init_diag['bucket_sizes']}"
    p1, d1 = sel.select(seeds, iteration=1)
    print(
        f"  PASS: MCNN seeds -> states={states}, buckets={{T1:3, T3:1}}, modes={modes}, iter1=({d1['selected_channel']}, {p1['run_id']})",
        flush=True,
    )
    return {"pass": True, "init": init_diag, "iter1_parent": p1["run_id"], "iter1_ch": d1["selected_channel"]}


def check_5_crazyflie_synthetic() -> dict[str, Any]:
    print("=== [Check 5] Cross-Platform Crazyflie Synthetic Scenarios ===", flush=True)
    # 5a. Stack_T2: T2 omnipresent (100% phi2=True), T3 & T4 dormant -> MUST degenerate to 1 bucket ["T1"]
    stack_t2 = [
        _make_synth_rec(f"st2_{i}", (0.08, 0.09, 0.005, 0.002), (0.01, 0.02, 0.001, 0.0001), (True, False, False), rho_s2=0.8 - 0.05 * i)
        for i in range(6)
    ]
    sel_t2 = OursV3PlusSelector()
    act_t2, bkt_t2, mod_t2, st_t2 = sel_t2._build_buckets(stack_t2)
    assert st_t2 == {"T2": "omnipresent", "T3": "dormant", "T4": "dormant"}, st_t2
    assert act_t2 == ["T1"], f"Stack_T2 expected 1 bucket ['T1'], got {act_t2}"
    assert len(bkt_t2["T1"]) == len(stack_t2), f"Stack_T2 single bucket must contain full corpus, got {len(bkt_t2['T1'])}"

    # 5b. A_Sparse_4Ch: T2, T3, T4 all selective + pure-T1 baseline -> MUST produce 4 clean isolated buckets
    sparse_4ch = [
        _make_synth_rec("sp_t1_a", (0.08, 0.005, 0.005, 0.002), (0.02, 0.001, 0.001, 0.001), (False, False, False)),
        _make_synth_rec("sp_t1_b", (0.09, 0.004, 0.004, 0.002), (0.03, 0.001, 0.001, 0.001), (False, False, False)),
        _make_synth_rec("sp_t2_a", (0.05, 0.090, 0.005, 0.002), (0.01, 0.050, 0.001, 0.001), (True, False, False)),
        _make_synth_rec("sp_t3_a", (0.05, 0.005, 0.110, 0.002), (0.01, 0.001, 0.060, 0.001), (False, True, False)),
        _make_synth_rec("sp_t4_a", (0.05, 0.005, 0.005, 0.180), (0.01, 0.001, 0.001, 0.090), (False, False, True)),
        _make_synth_rec("sp_t2_t4_polluted", (0.05, 0.080, 0.005, 0.250), (0.01, 0.040, 0.001, 0.120), (True, False, True)),
    ]
    sel_4 = OursV3PlusSelector()
    act_4, bkt_4, mod_4, st_4 = sel_4._build_buckets(sparse_4ch)
    assert st_4 == {"T2": "selective", "T3": "selective", "T4": "selective"}, st_4
    assert act_4 == ["T1", "T2", "T3", "T4"], f"A_Sparse_4Ch expected 4 buckets, got {act_4}"
    assert all(m == "isolated" for m in mod_4.values()), f"Expected all isolated modes, got {mod_4}"
    # Verify T4 pollution filter worked on T2!
    t2_ids = {r["run_id"] for r in bkt_4["T2"]}
    assert "sp_t2_a" in t2_ids and "sp_t2_t4_polluted" not in t2_ids, f"T4 pollution filter failed on T2: {t2_ids}"

    # 5c. FixedMulti: T2, T3, T4 ALL omnipresent -> MUST trigger 4 Top-35% relative-rank dominance buckets
    fixed_multi = [
        _make_synth_rec(
            f"fm_{i}",
            (0.08, 0.09, 0.10, 0.11),
            (0.05 if i % 4 == 0 else 0.01, 0.05 if i % 4 == 1 else 0.01, 0.05 if i % 4 == 2 else 0.01, 0.05 if i % 4 == 3 else 0.01),
            (True, True, True),
        )
        for i in range(12)
    ]
    sel_fm = OursV3PlusSelector()
    act_fm, bkt_fm, mod_fm, st_fm = sel_fm._build_buckets(fixed_multi)
    assert st_fm == {"T2": "omnipresent", "T3": "omnipresent", "T4": "omnipresent"}, st_fm
    assert act_fm == ["T1", "T2", "T3", "T4"], f"FixedMulti expected 4 buckets, got {act_fm}"
    assert all(m == "fallback_rank_dom" for m in mod_fm.values()), f"FixedMulti expected fallback_rank_dom, got {mod_fm}"
    assert all(len(bkt_fm[ch]) == 5 for ch in act_fm), f"Expected ceil(0.35*12)=5 items per bucket, got {[len(bkt_fm[ch]) for ch in act_fm]}"

    print(
        f"  PASS: Stack_T2 -> {act_t2} (size={len(bkt_t2['T1'])}); "
        f"A_Sparse_4Ch -> {act_4} (all isolated, T4-filter verified); "
        f"FixedMulti -> {act_fm} (all fallback_rank_dom, top_k=5/12)",
        flush=True,
    )
    return {
        "pass": True,
        "Stack_T2": {"active": act_t2, "modes": mod_t2, "size": len(bkt_t2["T1"])},
        "A_Sparse_4Ch": {"active": act_4, "modes": mod_4, "sizes": {k: len(v) for k, v in bkt_4.items()}},
        "FixedMulti": {"active": act_fm, "modes": mod_fm, "sizes": {k: len(v) for k, v in bkt_fm.items()}},
    }


def check_6_attribution_aligned_ucb() -> dict[str, Any]:
    print("=== [Check 6] Attribution-Aligned Update & Finish-then-Switch ===", flush=True)
    corpus = [
        _make_synth_rec("b1", (0.08, 0.08, 0.005, 0.002), (0.01, 0.01, 0.001, 0.0001), (True, False, False), rho_s2=0.80),
        _make_synth_rec("b2", (0.08, 0.08, 0.005, 0.002), (0.01, 0.01, 0.001, 0.0001), (True, False, False), rho_s2=0.75),
        _make_synth_rec("r1", (0.08, 0.08, 0.090, 0.002), (0.01, 0.01, 0.030, 0.0001), (True, True, False), rho_s2=0.01),
    ]
    sel = OursV3PlusSelector()
    sel.initialize_from_seeds(corpus)

    # Cross-bucket failure: selected T1, child mutated into T3 and failed!
    cross_fail = _make_synth_rec("cross_t3_fail", (0.08, 0.08, 0.200, 0.002), (0.01, 0.01, 0.05, 0.0001), (True, True, False), is_fail=True)
    corpus.append(cross_fail)
    upd1 = sel.update("T1", cross_fail, corpus)
    assert upd1["reward"] == 0.5, f"Expected cross-bucket reward 0.5, got {upd1}"
    assert sel.covered["T3"] == 1 and sel.covered["T1"] == 0, f"Covered flags wrong after cross-bucket fail: {sel.covered}"

    # Next select() must IMMEDIATELY switch to uncovered T1 (even though r1 in T3 has rho_s2=0.01)!
    p_next, d_next = sel.select(corpus, iteration=2)
    assert d_next["selected_channel"] == "T1", f"Expected Finish-then-Switch to T1 after T3 covered, got {d_next}"

    # In-bucket failure on T1 -> reward 1.0, covered['T1'] = 1
    t1_fail = _make_synth_rec("t1_fail", (0.20, 0.08, 0.005, 0.002), (0.05, 0.01, 0.001, 0.0001), (True, False, False), is_fail=True)
    corpus.append(t1_fail)
    upd2 = sel.update("T1", t1_fail, corpus)
    assert upd2["reward"] == 1.0 and sel.covered["T1"] == 1, f"Expected in-bucket fail reward 1.0, got {upd2}"

    print(
        f"  PASS: cross-bucket T1->T3 fail gave reward={upd1['reward']}, covered={upd1['covered']}; "
        f"immediate switch to {d_next['selected_channel']}; in-bucket T1 fail gave reward={upd2['reward']}",
        flush=True,
    )
    return {"pass": True, "cross_update": upd1, "post_switch_ch": d_next["selected_channel"], "in_bucket_update": upd2}


def snapshot_phase5_checksums() -> dict[str, str]:
    """Record SHA-256 of frozen Phase 5 scripts and key outputs for final zero-modification audit."""
    targets = [
        "oracle_metrics.py",
        "ours_v3_sv.py",
        "run_mcnn_v3.py",
        "run_raptor_v3.py",
        "aggregate_v3_paper.py",
        "final_metrics_v3.json",
        "PX4_V3_PAPER_FINAL.zh.md",
        "mcnn_v3/initial_seeds_v3.json",
        "raptor_v3/initial_seeds_v3.json",
    ]
    hashes: dict[str, str] = {}
    for rel in targets:
        fp = P5_DIR / rel
        if fp.exists():
            hashes[rel] = hashlib.sha256(fp.read_bytes()).hexdigest()
    return hashes


def main() -> None:
    P6_DIR.mkdir(parents=True, exist_ok=True)
    res = {
        "check_1_raptor_partitioning": check_1_raptor_partitioning(),
        "check_2_raptor_s5_descent_decoupling": check_2_raptor_s5_descent_decoupling(),
        "check_3_raptor_s4_cliff_lock": check_3_raptor_s4_cliff_lock(),
        "check_4_mcnn_no_regression": check_4_mcnn_no_regression(),
        "check_5_crazyflie_synthetic": check_5_crazyflie_synthetic(),
        "check_6_attribution_aligned_ucb": check_6_attribution_aligned_ucb(),
        "phase5_frozen_sha256_baseline": snapshot_phase5_checksums(),
    }
    out_path = P6_DIR / "task0_v3plus_verify.json"
    out_path.write_text(json.dumps(res, indent=2), encoding="utf-8")
    print(f"\nSaved {out_path}", flush=True)
    print("TASK 0 ALL 6 OFFLINE ASSERTIONS: 100% PASS!", flush=True)


if __name__ == "__main__":
    main()
