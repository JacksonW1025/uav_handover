# Crazyflie 2.1 Forward-Method Multi-Stack Sealed Archive (`Ours_HxNC` / `SingleObj_HxNC` Locked)

Sealed Crazyflie 2.1 (27 g, 1000 Hz lockstep unmodified firmware) experimental archive (2026-12-04 ~ 2026-12-06, Exp 0 – Exp 12, totaling >700,000 twin closed-loop rollouts; Exp 12 sealed benchmark: **129,600 twin rollouts** across 6 unmodified stacks × 30 paired seeds × 80 budget × 9 arms).
All algorithms are permanently frozen with **`Ours_HxNC` (`SingleObj_HxNC`)** locked as the cross-platform main method.

## Contents

- **[FINAL_CF_SEALED_REPORT.md](FINAL_CF_SEALED_REPORT.md)**: Final 9-arm × 6-stack sealed comparison (`Ours_HxNC`, `SingleObj_Hx`, `ICov2_HxNC`, `Abl-HardMin-STL`, `SA-TaLiRo(Twin)`, `NoTwin-StateOnly`, `SaFUZZ-Style`, `SA-TaLiRo(NoTwin)`, `Random-Uniform`), unified offline deduplicated `Mech` diversity, paired nonparametric tests (`A12`, Wilcoxon `wp`), and Exp 0–12 evolution log.
- **[data/exp12_final_cf_sealed.json](data/exp12_final_cf_sealed.json)**: Complete machine-readable Exp 12 sealed benchmark results (6 unmodified stacks × 30 paired seeds × 80 budget × 9 arms).
- **[data/](data/)**: All 18 experiment JSON snapshots from Exp 0 (landscape probe) through Exp 12 (final sealed benchmark).
- **[scripts/](scripts/)**: Frozen C++17 1000 Hz lockstep twin worker ([cf_forward_worker.cpp](scripts/cf_forward_worker.cpp), [sim_executor_clean.cpp](scripts/sim_executor_clean.cpp), [build_forward_worker.sh](scripts/build_forward_worker.sh)), unified fuzzer core ([fuzz_core.py](scripts/fuzz_core.py)), nonparametric statistics ([stats_utils.py](scripts/stats_utils.py)), and all Exp 0–12 benchmark drivers ([exp12_final_cf_sealed.py](scripts/exp12_final_cf_sealed.py)).
