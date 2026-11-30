#!/usr/bin/env python3
"""
Follow-up Experiment F3 (Branch C High-Value Deliverables):
  1. High-Resolution 2D Safe Handover Envelope Atlas (4 dense grids under formal rho_safe >= 0 & Classic >= 0.05):
     - Grid 1 (T1): Cruise Speed V x Tailwind wx (J-turn brake, PID->RL, clean T2/T3/T4)
     - Grid 2 (T2): CoM Shift x Cruise Speed V across Warm-Shadow / Cold-Reset / Orig-Poison (-0.8)
     - Grid 3 (T3): Reference Gap ms x Turn Radius R (constant-altitude U-turn)
     - Grid 4 (T4): Downstream Stale Hold ms x Entry Maneuver Intensity / Entry Tilt (turn-exit)
  2. 20-Scenario Benign Mitigation Transparency Audit (verifying zero rho_safe regression).
  3. Exact Runtime Overhead Benchmark: full 1000 Hz telescoping decomposition vs plain lockstep firmware sim.
"""

import json, os, subprocess, sys, time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_fuzz_validation import OUT_DIR, HandoverConfig, SimRunner, EPS_ADM

FOLLOWUP_DIR = OUT_DIR
DATA_DIR = os.path.join(FOLLOWUP_DIR, "data")
os.makedirs(DATA_DIR, exist_ok=True)


def eval_grid_chunk(args):
    chunk = args
    runner = SimRunner()
    out = []
    try:
        for item in chunk:
            cfg = HandoverConfig(**item["cfg"])
            cls = runner.run_classic(cfg)
            nn = runner.run_neural(cfg)
            out.append({
                "i": item["i"], "j": item["j"], "k": item.get("k", 0),
                "x": item["x"], "y": item["y"],
                "cls_rho": cls["rho_safe"],
                "nn_rho": nn["rho_safe"],
                "invalid": cls["rho_safe"] < EPS_ADM,
                "failed": (cls["rho_safe"] >= EPS_ADM) and (nn["rho_safe"] < 0.0),
                "entry_tilt": nn["entry_tilt_deg"],
                "peak_tilt": nn["peak_tilt_deg"],
                "drop_cm": nn["max_world_drop_cm"],
                "J": [nn["J1"], nn["J2"], nn["J3"], nn["J4"]],
            })
    finally:
        runner.close()
    return out


def run_parallel_grid(items: list) -> list:
    n_workers = 8
    chunks = [items[k::n_workers] for k in range(n_workers)]
    res = []
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        for ch in ex.map(eval_grid_chunk, chunks):
            res.extend(ch)
    return res


def run_4_envelopes():
    t0 = time.perf_counter()

    # Grid 1 (T1): V in [0.80, 2.00] (25) x wx in [-0.50, 2.00] (21) on J-turn brake (PID -> RL)
    Vs1 = np.linspace(0.80, 2.00, 25)
    Wxs1 = np.linspace(-0.50, 2.00, 21)
    items1 = []
    for i, V in enumerate(Vs1):
        for j, wx in enumerate(Wxs1):
            cfg = HandoverConfig(traj_type=2, V=float(V), R=0.55, z0=2.0, t_sw=3.85, use_mellinger=0, wx=float(wx))
            items1.append({"i": i, "j": j, "x": float(V), "y": float(wx), "cfg": asdict(cfg)})
    g1 = run_parallel_grid(items1)
    print(f"  Grid 1 (T1 Speed x Tailwind): {len(g1)} pts | valid={sum(not r['invalid'] for r in g1)}, fail={sum(r['failed'] for r in g1)}")

    # Grid 2 (T2): CoM in [0.0, 5.6] mm (23) x Speed V in [0.60, 1.70] m/s (15) across 3 T2 modes (0=Warm, 1=Cold, 2=Poison)
    # Right-turn brake (traj=4, R=0.62, t_sw=3.55, mass=1.05, wx=-0.8)
    Coms2 = np.linspace(0.0, 5.6, 23)
    Vs2 = np.linspace(0.60, 1.70, 15)
    items2 = []
    for k, t2m in enumerate([0, 1, 2]):
        for i, com in enumerate(Coms2):
            for j, V in enumerate(Vs2):
                cfg = HandoverConfig(
                    traj_type=4, V=float(V), R=0.62, z0=2.0, t_sw=3.55, use_mellinger=1,
                    mass_scale=1.05, wx=-0.8, com_y_mm=float(com), com_x_mm=float(-0.75 * com),
                    t2_mode=t2m,
                )
                items2.append({"i": i, "j": j, "k": k, "x": float(com), "y": float(V), "cfg": asdict(cfg)})
    g2 = run_parallel_grid(items2)
    for k, nm in enumerate(["Warm-Shadow", "Cold-Reset", "Orig-Poison(-0.8)"]):
        sub = [r for r in g2 if r["k"] == k]
        print(f"  Grid 2 (T2 CoM x Speed | {nm:17s}): {len(sub)} pts | valid={sum(not r['invalid'] for r in sub)}, fail={sum(r['failed'] for r in sub)}")

    # Grid 3 (T3): ref_gap_ms in [0, 260] (27) x Turn Radius R in [0.45, 1.25] (17) on Banked Turn (V=1.55, t_sw=3.80)
    Gaps3 = np.linspace(0, 260, 27).astype(int)
    Rs3 = np.linspace(0.45, 1.25, 17)
    items3 = []
    for i, gap in enumerate(Gaps3):
        for j, R in enumerate(Rs3):
            cfg = HandoverConfig(
                traj_type=1, V=1.55, R=float(R), z0=2.0, t_sw=3.80, use_mellinger=1,
                ref_gap_ms=int(gap),
            )
            items3.append({"i": i, "j": j, "x": float(gap), "y": float(R), "cfg": asdict(cfg)})
    g3 = run_parallel_grid(items3)
    print(f"  Grid 3 (T3 RefGap x Radius): {len(g3)} pts | valid={sum(not r['invalid'] for r in g3)}, fail={sum(r['failed'] for r in g3)}")

    # Grid 4 (T4-B): stale_hold_ms in [0, 72] (25) x Speed V in [0.80, 1.60] (17) on Turn-Exit (R=0.58, t_sw=3.56, com_y=2.5mm)
    Holds4 = np.linspace(0, 72, 25).astype(int)
    Vs4 = np.linspace(0.80, 1.60, 17)
    items4 = []
    for i, hold in enumerate(Holds4):
        for j, V in enumerate(Vs4):
            cfg = HandoverConfig(
                traj_type=3, V=float(V), R=0.58, z0=2.0, t_sw=3.56, use_mellinger=1,
                com_y_mm=2.5, stale_hold_ms=int(hold),
            )
            items4.append({"i": i, "j": j, "x": float(hold), "y": float(V), "cfg": asdict(cfg)})
    g4 = run_parallel_grid(items4)
    print(f"  Grid 4 (T4-B StaleHold x Turn-Exit Intensity): {len(g4)} pts | valid={sum(not r['invalid'] for r in g4)}, fail={sum(r['failed'] for r in g4)} ({time.perf_counter()-t0:.1f}s)")

    return {
        "T1_speed_tailwind": {"x_vals": Vs1.tolist(), "y_vals": Wxs1.tolist(), "points": g1},
        "T2_com_speed_modes": {"x_vals": Coms2.tolist(), "y_vals": Vs2.tolist(), "modes": ["Warm-Shadow", "Cold-Reset", "Orig-Poison(-0.8)"], "points": g2},
        "T3_gap_radius": {"x_vals": Gaps3.tolist(), "y_vals": Rs3.tolist(), "points": g3},
        "T4_hold_entry": {"x_vals": Holds4.tolist(), "y_vals": Vs4.tolist(), "points": g4},
    }


def run_20_benign_transparency():
    """
    20 diverse benign safe missions (all trajectories, PID & Mellinger, mild wind/CoM/speeds):
    Compare unmitigated native stack configurations (cold_reset / orig_poison / mild 30ms gap / mild 16ms hold)
    vs clean mitigated stack (Warm-Shadow + Cont-Ref + 0ms Delivery), verifying ZERO safety regression on benign flights.
    """
    scenarios = []
    # 20 structured diverse benign missions covering all 5 trajectory shapes & both classic controllers
    specs = [
        (0, 0.50, 1.20, 3.50, 1, 0.0, 0.0, 0.0, 0.0, 1.00),
        (0, 0.85, 1.20, 3.80, 1, -0.5, 0.0, 0.0, 1.5, 1.02),
        (0, 1.00, 1.20, 3.90, 0, 0.4, 0.2, -1.0, 1.0, 1.00),
        (0, 0.70, 1.10, 4.10, 1, 0.6, -0.3, 1.2, -1.2, 0.98),
        (1, 0.65, 1.15, 3.70, 1, 0.0, 0.0, 0.0, 0.0, 1.00),
        (1, 0.95, 1.00, 3.85, 1, 0.3, -0.2, 0.5, 1.5, 1.02),
        (1, 1.10, 0.95, 3.95, 0, -0.3, 0.3, -1.2, 0.8, 1.00),
        (1, 0.80, 0.85, 4.10, 1, 0.5, 0.0, 1.0, 1.0, 1.03),
        (2, 0.65, 1.20, 3.65, 0, 0.0, 0.0, 0.0, 0.0, 1.00),
        (2, 0.90, 1.00, 3.80, 1, 0.3, 0.2, 0.0, 1.2, 1.01),
        (2, 1.05, 0.95, 3.85, 0, -0.4, 0.0, -0.8, 0.8, 1.00),
        (2, 0.85, 0.90, 4.00, 1, 0.0, -0.4, 1.5, -1.0, 1.02),
        (3, 0.65, 1.20, 3.56, 1, 0.0, 0.0, 0.0, 0.0, 1.00),
        (3, 0.85, 1.00, 3.56, 1, 0.4, 0.0, 0.5, 0.5, 1.01),
        (3, 0.75, 1.10, 3.40, 0, -0.3, 0.2, -0.5, 1.0, 1.00),
        (3, 0.95, 0.90, 3.70, 1, 0.2, -0.2, 1.0, -0.5, 0.99),
        (4, 0.70, 1.10, 3.55, 1, 0.0, 0.0, 0.0, 0.0, 1.00),
        (4, 0.95, 0.95, 3.65, 1, -0.5, 0.2, -1.2, 1.8, 1.03),
        (4, 1.05, 0.90, 3.75, 0, 0.4, -0.3, 0.8, -1.2, 1.00),
        (4, 0.85, 0.85, 3.85, 1, -0.3, 0.0, -1.5, 2.0, 1.02),
    ]
    runner = SimRunner()
    try:
        for idx, (tr, V, R, tsw, mel, wx, wy, cx, cy, ms) in enumerate(specs, 1):
            clean = HandoverConfig(
                traj_type=tr, V=V, R=R, z0=2.0, t_sw=tsw, use_mellinger=mel,
                wx=wx, wy=wy, com_x_mm=cx, com_y_mm=cy, mass_scale=ms,
                t2_mode=0, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=0,
            )
            cls_r = runner.run_classic(clean)
            mit_r = runner.run_neural(clean)
            # Compare against 3 benign unmitigated variants (safe flights with latent software issues):
            orig_t2 = runner.run_neural(replace(clean, t2_mode=2))
            orig_t3 = runner.run_neural(replace(clean, ref_gap_ms=40))
            orig_t4 = runner.run_neural(replace(clean, stale_hold_ms=16))
            scenarios.append({
                "id": idx,
                "traj_type": tr, "V": V, "R": R, "mel": mel,
                "cls_rho": cls_r["rho_safe"],
                "mitigated_rho": mit_r["rho_safe"],
                "orig_t2_rho": orig_t2["rho_safe"],
                "orig_t3_rho": orig_t3["rho_safe"],
                "orig_t4_rho": orig_t4["rho_safe"],
                "delta_vs_t2": mit_r["rho_safe"] - orig_t2["rho_safe"],
                "delta_vs_t3": mit_r["rho_safe"] - orig_t3["rho_safe"],
                "delta_vs_t4": mit_r["rho_safe"] - orig_t4["rho_safe"],
                "mitigated_pass": mit_r["rho_safe"] >= 0.0,
            })
    finally:
        runner.close()

    all_pass = all(s["mitigated_pass"] for s in scenarios)
    d2 = [s["delta_vs_t2"] for s in scenarios]
    d3 = [s["delta_vs_t3"] for s in scenarios]
    d4 = [s["delta_vs_t4"] for s in scenarios]
    print(f"\n=== 20-Scenario Benign Mitigation Transparency Audit ===")
    print(f"  All 20 mitigated flights pass E_safe : {all_pass} (min mitigated rho_safe = {min(s['mitigated_rho'] for s in scenarios):+.3f})")
    print(f"  Mean Δρ_safe (Mitigated - Orig T2)   : {np.mean(d2):+.4f} (min={min(d2):+.4f}, improved/equal={sum(x>=-0.01 for x in d2)}/20)")
    print(f"  Mean Δρ_safe (Mitigated - Orig T3)   : {np.mean(d3):+.4f} (min={min(d3):+.4f}, improved/equal={sum(x>=-0.01 for x in d3)}/20)")
    print(f"  Mean Δρ_safe (Mitigated - Orig T4)   : {np.mean(d4):+.4f} (min={min(d4):+.4f}, improved/equal={sum(x>=-0.01 for x in d4)}/20)")
    return scenarios


def run_overhead_benchmark():
    """
    Build a stripped plain lockstep simulator binary (WITHOUT shadow B/C/D/E telescoping decomposition)
    using identical -O3 flags, and benchmark 500 identical 1000 Hz flights against cf_fuzz_worker.
    """
    # Generate stripped cf_plain_worker.cpp from cf_fuzz_worker.cpp by disabling shadow C/D/E calls
    src_in = os.path.join(OUT_DIR, "scripts", "cf_fuzz_worker.cpp")
    plain_cpp = os.path.join(OUT_DIR, "scripts", "cf_plain_worker.cpp")
    plain_bin = os.path.join(OUT_DIR, "build", "cf_plain_worker")

    with open(src_in) as f:
        code = f.read()
    # Replace in_ho_win for sim_jk_set_true_ref and skip shadow_mel / B,C,D decomposition in plain worker
    plain_code = code.replace(
        "sim_jk_set_true_ref(in_ho_win, (cfg.do_handover && step == sw_step), true_pe, true_ve);",
        "(void)true_pe; (void)true_ve;"
    ).replace(
        "    // Compute exact classic reference E(t) = u_C^*(x(t), r*(t)) without disturbing actual motors",
        "    float E_cmd[4] = {0,0,0,0}; (void)E_cmd;\n    if (false) { // disabled in plain baseline"
    ).replace(
        "    float m_app[4], m_pub[4];",
        "    }\n    float m_app[4], m_pub[4];"
    ).replace(
        "    // Exact four-channel telescoping decomposition in handover window [sw_step, ho_end)\n    if (in_ho_win) {",
        "    if (false) {"
    ).replace(
        "sim_jk_get_bcd(B_cmd, C_cmd, D_cmd);",
        "for (int _k=0; _k<4; _k++) { B_cmd[_k]=C_cmd[_k]=D_cmd[_k]=0.0f; }"
    )
    with open(plain_cpp, "w") as f:
        f.write(plain_code)

    # Compile plain worker linking original sim_executor.o (NO shadow executor!) from harness/build
    H = os.path.abspath(os.path.join(OUT_DIR, "..", "..", "evidence", "crazyflie", "harness"))
    DEPS = f"{H}/.deps"
    BUILD_ORIG = os.path.join(OUT_DIR, "build")
    plain_exec_o = os.path.join(BUILD_ORIG, "sim_executor_plain.o")
    cmd_compile_exec = [
        "clang++", "-std=c++17", "-O3",
        f"-I{H}/stubs", f"-I{H}", f"-I{DEPS}/crazyflie-controller-blob", f"-I{DEPS}/rl-tools/include",
        "-c", f"{H}/sim_executor.cpp", "-o", plain_exec_o
    ]
    subprocess.run(cmd_compile_exec, check=True)

    # Link all firmware .o from BUILD_ORIG except sim_executor_jk.o
    objs = [os.path.join(BUILD_ORIG, f) for f in os.listdir(BUILD_ORIG) if f.endswith(".o") and f != "sim_executor_jk.o"]
    objs.append(plain_exec_o)
    cmd_link = [
        "clang++", "-std=c++17", "-O3", "-fno-strict-aliasing",
        "-Wno-address-of-packed-member", "-Wno-absolute-value", "-Wno-unused-variable", "-Wno-unused-function",
        f"-I{H}/stubs", f"-I{H}", f"-I{DEPS}/crazyflie-controller",
        f"-I{DEPS}/crazyflie-firmware/src/modules/interface",
        f"-I{DEPS}/crazyflie-firmware/src/modules/interface/controller",
        f"-I{DEPS}/crazyflie-firmware/src/modules/interface/kalman_core",
        f"-I{DEPS}/crazyflie-firmware/src/modules/interface/outlierfilter",
        f"-I{DEPS}/crazyflie-firmware/src/hal/interface",
        f"-I{DEPS}/crazyflie-firmware/src/utils/interface",
        f"-I{DEPS}/crazyflie-firmware/src/utils/interface/lighthouse",
        f"-I{DEPS}/crazyflie-firmware/src/config",
        f"-I{DEPS}/crazyflie-firmware/src/drivers/interface",
        f"-I{DEPS}/crazyflie-firmware/src/platform/interface",
        f"-I{DEPS}/rl-tools/include",
        plain_cpp, *objs, "-o", plain_bin
    ]
    subprocess.run(cmd_link, check=True)

    # Prepare 500 identical diverse workloads
    cmds = []
    for k in range(500):
        c = HandoverConfig(
            traj_type=k % 5, V=0.7 + 0.002 * k, R=0.55 + 0.001 * (k % 80),
            t_sw=3.60, use_mellinger=k % 2, t2_mode=k % 3,
            ref_gap_ms=(120 if k % 4 == 0 else 0), stale_hold_ms=(24 if k % 5 == 0 else 0),
        )
        cmds.append(c.to_cmd(1))
    payload = "\n".join(cmds) + "\nQUIT\n"

    def bench(binary: str, repeats: int = 3):
        times = []
        for _ in range(repeats):
            t0 = time.perf_counter()
            p = subprocess.run([binary], input=payload, text=True, capture_output=True, check=True)
            dt = time.perf_counter() - t0
            assert len(p.stdout.strip().splitlines()) == 500
            times.append(dt)
        return float(np.median(times)), [float(x) for x in times]

    t_plain, runs_plain = bench(plain_bin)
    t_decomp, runs_decomp = bench(os.path.join(OUT_DIR, "build", "cf_fuzz_worker"))
    overhead_pct = 100.0 * (t_decomp - t_plain) / t_plain
    ms_plain = 1000.0 * t_plain / 500.0
    ms_decomp = 1000.0 * t_decomp / 500.0

    print(f"\n=== Runtime Decomposition Overhead Benchmark (500 x 1000Hz flights, median of 3 repeats) ===")
    print(f"  Plain lockstep sim (no J_k)       : {t_plain:.3f}s total ({ms_plain:.2f} ms/flight)")
    print(f"  With 1000 Hz 4-ch telescoping J_k : {t_decomp:.3f}s total ({ms_decomp:.2f} ms/flight)")
    print(f"  Absolute added latency            : +{ms_decomp - ms_plain:.2f} ms/flight (+{overhead_pct:.1f}%)")
    return {
        "n_flights": 500,
        "plain_total_s": t_plain, "plain_ms_per_flight": ms_plain, "plain_runs_s": runs_plain,
        "decomp_total_s": t_decomp, "decomp_ms_per_flight": ms_decomp, "decomp_runs_s": runs_decomp,
        "added_ms_per_flight": ms_decomp - ms_plain,
        "overhead_pct": overhead_pct,
    }


if __name__ == "__main__":
    t_start = time.perf_counter()
    print("=== Running F3: 4 Dense 2D Safe Handover Envelopes ===")
    envelopes = run_4_envelopes()
    transparency = run_20_benign_transparency()
    overhead = run_overhead_benchmark()

    out_path = os.path.join(DATA_DIR, "f3_envelopes_transparency_overhead.json")
    with open(out_path, "w") as f:
        json.dump({
            "envelopes": envelopes,
            "transparency_20": transparency,
            "overhead": overhead,
        }, f)
    print(f"\nSaved F3 deliverables to {out_path} (total elapsed: {time.perf_counter()-t_start:.1f}s)")
