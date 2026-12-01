# 无人机神经-经典控制器交接测试与反事实归因（`HandoverProbe` / `uav_handover`）

本仓库提供跨 **Crazyflie 2.1（1000 Hz 固件闭环 + 16 维 GRU）**、**PX4 官方 `mc_nn_control`（x500 SITL）** 与 **PX4 `RAPTOR`（x500 SITL）** 三套平台的交接安全模糊测试框架 **`HandoverProbe`**、四通道致动伸缩分解、逆链反事实归因（Module 2）及基础 T1–T4 机理验证证据。

## 论文实验总结果（推荐入口）

- **[三平台论文成果总览、正式命名映射与 RQ1–RQ5 汇总表](results/README.md)**（累计 **~233,795+ 次**闭环仿真：Crazyflie ~230k + PX4 3,795 SITL，含全部轻量指标、300 DPI 图谱与复现脚本）
  - [Crazyflie 2.1 终稿报告](results/crazyflie-handover-v3-20261130/CF_V3_PAPER_FINAL.zh.md)（`HandoverProbe` 6 场景试金石、40 例 $2^4=16$ 真值归因、4 张 2D 安全包线、20 场景透明性与开销）
  - [PX4 `mc_nn_control` & `RAPTOR` Phase 7 统计显著性与预算纵深终稿报告](results/px4-handover-phase7-20261201/PX4_PHASE7_STRENGTHEN_REPORT.zh.md)（`mc_nn_control` **10-Seed × `N=16`** [$p=0.0156$ vs `Margin`, $p=0.0216$ vs `Random`]、`RAPTOR` 5-Seed **`N=32`**、累计 **`16/16`** Module 2 归因与 **`10/10`** `vanilla` 原生 Bug 复现）
  - [PX4 Phase 5 基线首版报告](results/px4-handover-v3-20261129/PX4_V3_PAPER_FINAL.zh.md)（Phase 1–5 5-Seed × `N=16` 首轮对照与历史明细）
  - [PX4 `HP-CliffLock` 探索-利用权衡消融报告（RQ2）](results/px4-handover-v3plus-20261130/PX4_V3PLUS_PAPER_FINAL.zh.md)（`RAPTOR` `N=16` AUCC `0.2344` #1 / TTFF `9.80` #1 与 Stage 1 闸门剖析）

## 基础 T1–T4 交接机理证据

- [双飞控交接证据汇总](docs/handover/README.md)
- [PX4/RAPTOR T1–T4](docs/handover/T1.md)（[T1](docs/handover/T1.md) · [T2](docs/handover/T2.md) · [T3](docs/handover/T3.md) · [T4](docs/handover/T4.md)）
- [Crazyflie 2.1 69 组基础案例](docs/handover/CRAZYFLIE_CASES.md)
- [PX4 / MCNN Control 洁净室交接案例](docs/handover/PX4_MCNN_CASES.md)
- [跨平台交接证据索引](docs/handover/CROSS_PLATFORM_EVIDENCE.md)

## 本地离线校验

使用 Python 3.10 或更新版本，在仓库根目录运行：

```bash
python3 tests/check_baseline.py
python3 tests/check_evidence.py
```

## 仿真环境与工具

[环境锁](environment.lock)记录实验环境与依赖版本，[仿真配置](config/experiment.json)定义运行参数，[工具目录](tools/)包含环境准备、仿真启动与日志分析脚本。
