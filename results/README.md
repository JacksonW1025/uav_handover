# 跨平台神经-经典无人机交接测试与反事实归因论文成果总览（ISSTA 2027）

本目录汇集了 **Crazyflie 2.1（1000 Hz 固件闭环 + 16 维 GRU）**、**PX4 官方 `mc_nn_control`（x500 Gazebo SITL）** 与 **PX4 `RAPTOR`（16 维 GRU, x500 Gazebo SITL）** 三套平台的全部轻量级论文实验数据、核心算法脚本、300 DPI 图谱与分析报告（累计 **~232,183+ 次**真实闭环仿真，零 `.ulg` 大日志与二进制冗余）。

---

## 1. 三平台目录索引（按论文结构直达）

| 平台与实验包 | 定位 | 核心报告 | 核心聚合 JSON | 代码与图谱 |
| :--- | :--- | :--- | :--- | :--- |
| **跨平台正式 Test Oracle 统一规范** | 零循环双层差分四态 Oracle 定义、三平台代码级实例化表、分类法对齐与 100 臂 $\alpha$ 敏感性审计 | [ORACLE_SPEC.md](ORACLE_SPEC.md) | — | 代码溯源：`cf_fuzz_worker.cpp` · `oracle_metrics.py` |
| **Crazyflie 2.1 (`Ours-v3-SV` + $2^4=16$ + 2D 包线)** | 高吞吐 20-Seed 统计显著性 + 40 例穷举真值归因 + 2D 红线包线 + 透明性/开销 | [CF_V3_PAPER_FINAL.zh.md](crazyflie-handover-v3-20261130/CF_V3_PAPER_FINAL.zh.md) | [cf_final_metrics.json](crazyflie-handover-v3-20261130/cf_final_metrics.json) | [scripts/](crazyflie-handover-v3-20261130/scripts/) · [figures/](crazyflie-handover-v3-20261130/figures/) · [data/](crazyflie-handover-v3-20261130/data/) |
| **PX4 `mc_nn_control` & `RAPTOR`（主方法 `Ours-v3-SV`）** | 5-Seed × `N=16` 全基线对照（含 `Margin-Guided`）+ 12 例归因 + `8/8` `vanilla` 原生 Bug 复现 | [PX4_V3_PAPER_FINAL.zh.md](px4-handover-v3-20261129/PX4_V3_PAPER_FINAL.zh.md)<br>[PHASE1_TO_4_HISTORICAL_SUMMARY.zh.md](px4-handover-v3-20261129/PHASE1_TO_4_HISTORICAL_SUMMARY.zh.md) | [final_metrics_v3.json](px4-handover-v3-20261129/final_metrics_v3.json) | [scripts/](px4-handover-v3-20261129/scripts/) · [arm_summaries/](px4-handover-v3-20261129/arm_summaries/) · [module2_and_vanilla/](px4-handover-v3-20261129/module2_and_vanilla/) |
| **PX4 `Ours-v3+`（RQ4 探索-利用权衡消融）** | 5-Seed × `N=16` 紧预算深化消融（`RAPTOR` AUCC `0.2344` #1 / TTFF `9.80` #1）与预注册 Stage 1 闸门报告 | [PX4_V3PLUS_PAPER_FINAL.zh.md](px4-handover-v3plus-20261130/PX4_V3PLUS_PAPER_FINAL.zh.md) | [final_metrics_v3plus.json](px4-handover-v3plus-20261130/final_metrics_v3plus.json) | [scripts/](px4-handover-v3plus-20261130/scripts/) · [arm_summaries/](px4-handover-v3plus-20261130/arm_summaries/) |

---

## 2. 三平台核心量化结果总表（RQ1 – RQ4）

| 论文研究问题 | **Crazyflie 2.1 (`rl-tools`)**<br>（~230,000 次 1000 Hz 闭环） | **PX4 `mc_nn_control`**<br>（5-Seed × `N=16`，零注入） | **PX4 `RAPTOR` (GRU)**<br>（5-Seed × `N=16`，零注入） |
| :--- | :--- | :--- | :--- |
| **分解精度与零侵入开销** | 恒等式误差 **`0.00e+00`**（抵消比 `3.07×`）<br>探针 `+5.22 ms/次`（相对 SITL `<0.01%`） | 恒等式误差 **`2.3e-7`**<br>`vanilla vs obs` 壁钟 **`-0.06%`** | 恒等式误差 **`2.3e-7 – 3.0e-7`**<br>Mode A `T4` 自动休眠（0% 浪费） |
| **RQ1：多通道发现效率与防饥饿** | • 零开关极稀有固定栈：`Stack_T2 (1.1%)` `Ours-v3-Lite` **`95.0%`** ($p=0.013\text{–}0.046$) / `Ours-v3-SV` `90.0%`；`Stack_T4B (1.3%)` `Ours-v3-SV` **`65.0%` #1**（TTFF `34` vs `Margin >60`）；双栈均值 **`77.5%` #1**<br>• 稀疏 4 通道 `A_Sparse_4Ch`：`v3-SV 3.07` / `v3-Closed 3.20` 击败 `Margin 2.47` ($p=0.047$) & `Random 2.67`<br>• `FixedMulti`：**`53%` 4/4 #1 引导法**，`INVALID 4.7%`（`Margin 18.6%` 的 1/4） | • **`Ours-v3-SV`（主方法）**：**AUCC `0.4406`**（`2.82×` `Margin 0.1562`、`2.39×` `Tilt 0.1844`、`3.61×` `Random 0.1219`）、类别均值 **`2.80/4`（并集 `4/4` vs `Margin 3/4`）**、命中 **`4/5`**、**TTFF `8.60` #1**、`INVALID 0.00%`、大效应量 $\hat{A}_{12}=0.70\text{–}0.84$<br>• **`Ours-v3+`（消融）**：AUCC **`0.3125`**（仍 `2.00× Margin`）、TTFF `10.60`、并集 `4/4` | • **`Ours-v3-SV`（主方法）**：并集扫齐 **`3/4` 全活跃通道**（`Margin` 80 轮 `0` 次纯 `T1`），`s2` 单种子 AUCC `0.5781` 全场最高；受固定 `RINI=0` 重叠桶稀释命中 `2/5`<br>• **`Ours-v3+`（消融）**：**AUCC `0.2344` #1**（超越 `Margin 0.2125` / `Tilt 0.1875`）、**TTFF `9.80` #1**、并集 `3/4`、命中 `3/5`、`INVALID 0.00%`<br>• 同源 `Ours-NoDiv` ($\sum J_k$) `13` 失效全场 #1 |
| **RQ2：Module 2 逆链因果归因（累计 52 例）** | **40 例对照 $2^4=16$ 真值**：<br>• 独立主谋精确匹配 **`100.0%` (`40/40`，复合 `20/20`)**（vs 朴素日志 `5.0%`、单层剥离 `70.0%`、$J_k$-argmax `70.0%`）<br>• 平均 **`2.38` 次**（**`6.74×`** 省 `85.2%`）<br>• 定向修复 **`%HICS_k = 100.0%` (`30/30`)** | **6 例**：**`100.0%` (`6/6`)** 机制一致<br>• 新增 `10.0°` 超隐蔽掉高 `91.1 cm`，`cf_probe` 单步修复 `%HICS_alt = 98.3%` | **6 例**：**`100.0%` (`6/6`)** 机制一致<br>• 实锤 **3 例严格合取协同 `T3 AND T2-GRU`**（`49.5° → 16.0°`, `%HICS_tilt = 98.7%`）<br>• PX4 12 例合并：均值 **`2.75` 次**（省 `82.8%`） |
| **RQ3 & RQ4：原生 Bug、安全包线与良性透明性** | • **8 类超越原 69 例的新失效组合**（含 23 例纯协同）<br>• **4 张 2D 红线包线**（T2 `-0.8` 毒化放大失效区 **`5.6×`**）<br>• 良性任务透明性 **`20/20`** 零退化 | • 未修改官方 `vanilla` 二进制 **`8/8 (100%)` 原生 Bug 复现**（含 `9.0° / 90.7 cm` 超隐蔽转弯掉高）<br>• 良性任务透明性 **`4/4`** 零退化 | 跨 16 维循环神经网络架构同构验证 |

---

## 3. 快速离线校验与复现说明

- **一键全仓库离线校验**（检查全部 Python 语法、JSON 完整性、已归档 T1–T4 证据一致性及全仓 Markdown 相对链接）：
  ```bash
  python3 tests/check_baseline.py
  python3 tests/check_evidence.py
  ```
- **Crazyflie C++17 1000 Hz 锁步 worker 复现**（先运行 `evidence/crazyflie/harness/build.sh` 拉取固定提交上游依赖，再编译并运行）：
  ```bash
  bash results/crazyflie-handover-v3-20261130/scripts/build_worker.sh
  python3 results/crazyflie-handover-v3-20261130/scripts/run_v3_litmus.py
  ```
- **基础机理证据库**：详见 [docs/handover/README.md](../docs/handover/README.md)（PX4/RAPTOR T1–T4、Crazyflie 69 组原生对照与 PX4 `mc_nn_control` 洁净室交接研究）。
