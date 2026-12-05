# PX4 `x500` Forward-Method Dual-Stack Sealed Archive (`SingleObj_HxNC` Locked)

Sealed PX4 `x500` dual-stack (`mc_nn_control` & `mc_raptor`) experimental archive (2026-12-04 ~ 2026-12-06).
All algorithms are permanently frozen with **`SingleObj_HxNC`** locked as the cross-platform main method (`Ours`).

## Contents

- **[FINAL_PX4_SEALED_REPORT.md](FINAL_PX4_SEALED_REPORT.md)**: Final 7-arm dual-stack sealed comparison (`SingleObj_HxNC`, `SA-TaLiRo`, `Random-Uniform`, `SingleObj_Hx`, `ICov2_HxNC`, `ICov2_Hx`, `Abl-HardMin-STL`), unified offline deduplicated `Mech` diversity, hygiene audit, and exact nonparametric tests.
- **[final_sealed_analysis.json](final_sealed_analysis.json)**: Complete machine-readable 7-arm dual-stack metrics, per-seed curves, `Mech` counts, and exact permutation `A12 / p / wp` tests.
- **[reports/](reports/)**: Historical milestone reports (`STAGE1_PX4_DIAGNOSIS.md`, `STAGE2_PX4_REPORT.md`, `PAPER_PX4_REPORT.md`, `OFFLINE_QD_NC_DIAGNOSTIC.md`, `PHASE2_QD_PX4_REPORT.md`).
- **[analysis/](analysis/)**: Stage 1, Stage 2, Paper (1,236 pairs), Phase 1 offline diagnostic, Phase 2 QD+NC (960 pairs), and `SA-TaLiRo` (270 pairs) aggregate JSONs.
- **[campaigns/](campaigns/)**: Every per-seed `campaign_result.json` and full per-iteration `checkpoint.json` across `px4_phase2_qd` and `px4_paper` (raw `.npz` / `.ulg` omitted to keep repo lightweight).
- **[scripts/](scripts/)**: Exact frozen runners, 6-DoF twin differential Oracle & extractor, `SA-TaLiRo` runner, and offline `Mech` analyzer.
