# 跨平台神经-经典无人机交接测试与反事实归因论文成果总览（WF2027）

本目录汇集了 **Crazyflie 2.1（27 g, 1000 Hz 未修改原版固件闭环）**、**PX4 官方 `mc_nn_control`（2.0 kg `x500` Gazebo SITL）** 与 **PX4 `RAPTOR`（2.0 kg `x500` 16 维 GRU Gazebo SITL）** 三套平台的全部轻量级论文实验数据、核心算法脚本、300 DPI 图谱与分析报告（含 **2026-12-06 最终封库正向黑盒方法 `Ours_HxNC` / `SingleObj_HxNC` 双平台全量成果**及历史 v3/Phase 7 归档，零 `.ulg` / `.npz` 大文件冗余）。

---

## 0. 最终封库主方法成果（2026-12-06 · 零先验正向黑盒 `Ours_HxNC` / `SingleObj_HxNC`）

> **封版方法锁定**：仅依赖未修改原版飞控外部 6-DoF 状态轨迹 $(x_N(t), x_C(t))$，采用 `LHS 10–15%` 空间填充冷启动 + 同前缀 6-DoF 双生差分三态 Oracle（$\varepsilon = 0.05$）+ 零超参时空双正交反馈 $Q(c) = 0.5\,\text{rank}(H_{\text{mod}}) + 0.5\,\text{rank}_K(e_{\text{late}})$ + `lin025` / `fail_policy = keep` + 4 物理块裕度自适应高斯（65%）与严格不退化零阶动量（35%）。原始电机 $B_u$ 配平混淆与 16 格覆盖地图 `ICov2` 对比同步完整留档为 RQ3 设计空间消融证据。

| 封库实验包 | 规模与协议 | 核心封库报告 | 核心汇总 JSON | 冻结代码与全量数据 |
| :--- | :--- | :--- | :--- | :--- |
| **Crazyflie 2.1 六栈封库终验（Exp 0–12）** | 6 个未修改官方栈 × 30 配对种子 × 80 预算 × 9 臂（Exp 12 = **129,600 次双生仿真**，含 `SA-TaLiRo` 双变体与统一 `Mech`） | [FINAL_CF_SEALED_REPORT.md](crazyflie-forward-sealed-20261206/FINAL_CF_SEALED_REPORT.md) | [exp12_final_cf_sealed.json](crazyflie-forward-sealed-20261206/data/exp12_final_cf_sealed.json) | [README.md](crazyflie-forward-sealed-20261206/README.md) · [scripts/](crazyflie-forward-sealed-20261206/scripts/) · [data/](crazyflie-forward-sealed-20261206/data/) |
| **PX4 `x500` 双栈封库终验（`mc_nn_control` + `mc_raptor`）** | 5 配对种子 × 7 臂（`mc_nn_control` `N=24`、`mc_raptor` `N=30`），零偏移 `26.5 s + UXRCE_DDS_SYNCT=0`（`0/1,506` 偏差），含 `SA-TaLiRo`、统一 `Mech` 与 Stage 1–Paper 全阶段复盘 | [FINAL_PX4_SEALED_REPORT.md](px4-forward-sealed-20261206/FINAL_PX4_SEALED_REPORT.md) | [final_sealed_analysis.json](px4-forward-sealed-20261206/final_sealed_analysis.json) | [README.md](px4-forward-sealed-20261206/README.md) · [scripts/](px4-forward-sealed-20261206/scripts/) · [analysis/](px4-forward-sealed-20261206/analysis/) · [campaigns/](px4-forward-sealed-20261206/campaigns/) · [reports/](px4-forward-sealed-20261206/reports/) |

### 封库主方法跨平台核心战绩（`Ours_HxNC` / `SingleObj_HxNC`）

| 评测集 | Hit% | TTFF | Mean ± Std FAIL | Mech (去重机理) | DivSig | AUC_Fail | Valid% | 关键显著性对照 |
| :--- |---:|---:|---:|---:|---:|---:|---:|:---|
| **Crazyflie 2.1（6 栈均值，`N=30 × B=80`）** | **`98.9%`** | `13.0` | **`37.08 ± 10.37`** | **`3.68`** | **`10.26`** | **`15.74`** | `87.3%` | **5.05× Random / 2.03× SA-TaLiRo(NoTwin) / +51.8% SA-TaLiRo(Twin)**（全 6 栈 $p<0.001$）；`Mech` **6/6 胜 `SingleObj_Hx`**；胜 `ICov2_HxNC` & `HardMin-STL` |
| **PX4 `mc_nn_control`（5 种子 × `N=24`）** | **`100%`** | **`2.2`** | **`21.00 ± 1.67`** | `2.80 / 5` | **`2.40 / 4`** | **`238.8`** | **`100.0%`** | 对 `Random` & `HardMin-STL` 均达 **$A_{12}=1.00, p=0.0079$**；优于 `SA-TaLiRo`（21.0 vs 18.8，方差缩近 3×，TTFF 2.2 vs 3.6，零 FP） |
| **PX4 `mc_raptor`（5 种子 × `N=30`）** | **`100%`** | `11.6` | **`9.40 ± 5.31`** | **`2.20 / 4`** | `1.80 / 3` | **`105.4`** | **`100.0%`** | **4.70× Random**（$p=0.0159$）；**`Mech` 5.5× HardMin**（$p=0.0476$）；全面击败 `ICov2_HxNC`（100% vs 80% Hit）；`Mech / Div / TTFF` 胜过 `SA-TaLiRo` |

---

## 1. 历史阶段目录索引（v3 / Phase 7 归档，原样冻结保留）

| 平台与实验包 | 定位 | 核心报告 | 核心聚合 JSON | 代码与图谱 |
| :--- | :--- | :--- | :--- | :--- |
| **跨平台正式 Test Oracle 统一规范** | 零循环双层差分四态 Oracle 定义、三平台代码级实例化表、分类法对齐与 100 臂 $\alpha$ 敏感性审计 | [ORACLE_SPEC.md](ORACLE_SPEC.md) | — | 代码溯源：`cf_fuzz_worker.cpp` · `oracle_metrics.py` |
| **Crazyflie 2.1 (`HandoverProbe` + $2^4=16$ + 2D 包线)** | 高吞吐 20-Seed 统计显著性 + 40 例穷举真值归因 + 2D 红线包线 + 透明性/开销 | [CF_V3_PAPER_FINAL.zh.md](crazyflie-handover-v3-20261130/CF_V3_PAPER_FINAL.zh.md) | [cf_final_metrics.json](crazyflie-handover-v3-20261130/cf_final_metrics.json) | [scripts/](crazyflie-handover-v3-20261130/scripts/) · [figures/](crazyflie-handover-v3-20261130/figures/) · [data/](crazyflie-handover-v3-20261130/data/) |
| **PX4 Phase 7 统计显著性与预算纵深补强（主表定稿）** | `mc_nn_control` **10-Seed × `N=16`**（$p=0.0156$ vs `Margin`）+ `RAPTOR` 5-Seed **`N=32`** + 累计 **`16/16`** 归因与 **`10/10`** `vanilla` | [PX4_PHASE7_STRENGTHEN_REPORT.zh.md](px4-handover-phase7-20261201/PX4_PHASE7_STRENGTHEN_REPORT.zh.md) | [final_metrics_phase7.json](px4-handover-phase7-20261201/final_metrics_phase7.json) | [scripts/](px4-handover-phase7-20261201/scripts/) · [arm_summaries/](px4-handover-phase7-20261201/arm_summaries/) · [track3_followup/](px4-handover-phase7-20261201/track3_followup/) |
| **PX4 Phase 1–5 冻结首轮对照（`s1..s5` / `N=16`）** | 5-Seed × `N=16` 首轮全基线对照 + 前 12 例归因 + 前 `8/8` `vanilla` 原生 Bug 复现 | [PX4_V3_PAPER_FINAL.zh.md](px4-handover-v3-20261129/PX4_V3_PAPER_FINAL.zh.md)<br>[PHASE1_TO_4_HISTORICAL_SUMMARY.zh.md](px4-handover-v3-20261129/PHASE1_TO_4_HISTORICAL_SUMMARY.zh.md) | [final_metrics_v3.json](px4-handover-v3-20261129/final_metrics_v3.json) | [scripts/](px4-handover-v3-20261129/scripts/) · [arm_summaries/](px4-handover-v3-20261129/arm_summaries/) · [module2_and_vanilla/](px4-handover-v3-20261129/module2_and_vanilla/) |
| **PX4 Phase 6 `HP-CliffLock`（RQ2 探索-利用权衡消融）** | 5-Seed × `N=16` 紧预算深化消融（`RAPTOR` AUCC `0.2344` #1 / TTFF `9.80` #1）与预注册 Stage 1 闸门报告 | [PX4_V3PLUS_PAPER_FINAL.zh.md](px4-handover-v3plus-20261130/PX4_V3PLUS_PAPER_FINAL.zh.md) | [final_metrics_v3plus.json](px4-handover-v3plus-20261130/final_metrics_v3plus.json) | [scripts/](px4-handover-v3plus-20261130/scripts/) · [arm_summaries/](px4-handover-v3plus-20261130/arm_summaries/) |

---

## 2. 论文正式方法名 ↔ 冻结实验键名映射表（Reproducibility Mapping）

> **完整性说明**：为严格保留已冻结 Phase 5/6 与 Crazyflie 原始结果 JSON 的 SHA-256 一致性及远程检查点 `checkpoint.pkl` 反序列化兼容，底层 JSON 键名与历史执行脚本文件名保持原样不改；论文、手册与全部报告均使用下表左侧正式定名。

| 论文正式定名（紧凑缩写） | 角色定位 | 冻结 JSON 键名 / 历史内部代号 | 脚本类与别名 |
| :--- | :--- | :--- | :--- |
| **`HandoverProbe`** (`HP`) | 定型主方法（正交三轴解耦 Fuzzing + Module 2 逆链归因） | `ours_v3_sv` / `Ours-v3-SV` | `OursV3SVSelector`（别名 `HandoverProbeSelector`） |
| **`HP-NoSV`** | RQ2 消融：移除短窗闭环能量 $S_V$（纯孪生裕度） | `ours_v3_lite` / `Ours-v3-Lite` | Crazyflie C++ worker / `run_v3_litmus.py` |
| **`HP-Flat`** | RQ2 消融：移除通道分桶（单池标量 $\sum J_k$） | `ours_nodiv` / `Ours-NoDiv` (`Ours-NoDiversity`) | `BaselineSelector("ours_nodiv")` |
| **`HP-Static`** | RQ2 消融：静态四池轮询 + 纯 $E_k$（旧版基线） | `ours_v1_rr` / `Ours-v1-RR` (`Ours-v1`) | Crazyflie `run_v3_litmus.py` / Phase 1–4 历史对照 |
| **`HP-OnlineM2`** | RQ2 消融：在 Fuzzing 预算内在线运行 Module 2 | `ours_v3_closed` / `Ours-v3-Closed` | Crazyflie `run_v3_litmus.py` |
| **`HP-CliffLock`** | RQ2 消融：紧预算搜索代理（三态收束 + $\rho_{\text{ctrl}}$ + 悬崖锁定） | `ours_v3_plus` / `Ours-v3+` | `OursV3PlusSelector`（别名 `HPCliffLockSelector`） |

---

## 3. 三平台核心量化结果总表（RQ1 – RQ5）

| 论文研究问题 | **Crazyflie 2.1 (`rl-tools`)**<br>（~230,000 次 1000 Hz 闭环） | **PX4 `mc_nn_control`**<br>（**10-Seed × `N=16`**，零注入） | **PX4 `RAPTOR` (GRU)**<br>（5-Seed × **`N=32`**，零注入） |
| :--- | :--- | :--- | :--- |
| **分解精度与零侵入开销** | 恒等式误差 **`0.00e+00`**（抵消比 `3.07×`）<br>探针 `+5.22 ms/次`（相对 SITL `<0.01%`） | 恒等式误差 **`2.3e-7`**<br>`vanilla vs obs` 壁钟 **`-0.06%`** | 恒等式误差 **`2.3e-7 – 3.0e-7`**<br>Mode A `T4` 自动休眠（0% 浪费） |
| **RQ1 & RQ2：多通道发现效率、防饥饿与五臂消融** | • 零开关极稀有固定栈：`Stack_T2 (1.1%)` `HP-NoSV` **`95.0%`** ($p=0.013\text{–}0.046$) / `HandoverProbe` `90.0%`；`Stack_T4B (1.3%)` `HandoverProbe` **`65.0%` #1**（TTFF `34` vs `Margin >60`）；双栈均值 **`77.5%` #1**（vs `HP-Flat` `42.5%` 暴跌 `-35 pp`）<br>• 稀疏 4 通道 `A_Sparse_4Ch`：`HandoverProbe 3.07` / `HP-OnlineM2 3.20` 击败 `Margin 2.47` ($p=0.047$) & `HP-Flat 2.13`<br>• `FixedMulti`：**`53%` 4/4 #1 引导法**，`INVALID 4.7%`（`Margin 18.6%` 的 1/4） | • **`HandoverProbe`（主方法）**：**AUCC `0.4312`**（`4.38× Random` MWU **$p=0.0216$**；`1.90× Margin 0.2265` 配对 Wilcoxon **$p=0.0156$**；高于 `Tilt 0.3297`）、**`4/4` 单种子数 `4/10` vs `Margin 0/10`**、类别均值 `2.50/4`（vs `Random` $p=0.0126$）、TTFF `9.00`、**`INVALID 0.00%`**<br>• **`HP-Flat`（RQ2 去分桶消融）**：紧预算 `N=16` 下靠耦合 `two_stage_reentry` 爆发 **AUCC `0.5062` / `3.10/4`**（vs `Margin` $p=0.0120\text{–}0.0156$，印证 $J_k$ 核心信号威力，但 10 种子 0 次 `double_switch`）<br>• **`HP-CliffLock`（Phase 6 5-Seed 消融）**：AUCC `0.3125`（较主方法回撤触发 NO-GO） | • **`HandoverProbe`（主方法）**：`N=16 → N=32` 失效 **`3 → 16`**、命中 **`2/5 → 4/5`**、AUCC `0.1719 → 0.2578`（攻破 `s3`/`s4`，验证预算分摊假说；但 `s5` 离地耦合与常驻 `RINI=0` 三幽灵桶致仍落后 `Margin 0.3781` / `Tilt 0.3344` / `HP-Flat 0.3312`）<br>• **`HP-CliffLock`（Phase 6 `N=16` 消融）**：三态合并 + $\rho_{\text{ctrl}}$ 在 `N=16` 登顶 **AUCC `0.2344` #1 / TTFF `9.80` #1**（根除 `s5` 陷阱）<br>• `HP-Flat` 160 轮 `24` 失效 #1 但 `23/24` 塌缩 `native_capture`（仅 `1` 次 `T1`） |
| **RQ3 & RQ4：双层 Oracle（100 臂）与 Module 2 逆链归因（56 例）** | **40 例对照 $2^4=16$ 真值**：<br>• 独立主谋精确匹配 **`100.0%` (`40/40`，复合 `20/20`)**（vs 朴素日志 `5.0%`、单层剥离 `70.0%`、$J_k$-argmax `70.0%`）<br>• 平均 **`2.38` 次**（**`6.74×`** 省 `85.2%`）<br>• 定向修复 **`%HICS_k = 100.0%` (`30/30`)** | **8 例**：**`100.0%` (`8/8`)** 机制一致<br>• 新增 **`7.6° / 97.0 cm`** 超隐蔽掉高与 `double_switch` `121.1°` 坠机，`cf_probe` 削减掉高 **`97.2%–98.9%`** | **8 例**：**`100.0%` (`8/8`)** 机制一致<br>• 实锤 **3 例严格合取协同 `T3 AND T2-GRU`**、新增纯 `T1_POLICY_MARGIN_RESIDUAL` 与 `0.75 m/s` `T3` 主谋（`%HICS_tilt = 96.8%`）<br>• PX4 16 例合计 **`100.0%`**（Phase 5 前 12 例均值 `2.75` 次） |
| **RQ5：原生 Bug、安全包线、良性透明性与开销** | • **8 类超越原 69 例的新失效组合**（含 23 例纯协同）<br>• **4 张 2D 红线包线**（T2 `-0.8` 毒化放大失效区 **`5.6×`**）<br>• 良性任务透明性 **`20/20`** 零退化 | • 未修改官方 `vanilla` 二进制 **`10/10 (100%)` 原生 Bug 复现**（刷新 **`8.2° / 95.7 cm`** 超隐蔽掉高与 **`121.1°`** 倾覆）<br>• 良性任务透明性 **`4/4`** 零退化 | 跨 16 维循环神经网络架构同构验证 |

---

## 4. 快速离线校验与复现说明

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
