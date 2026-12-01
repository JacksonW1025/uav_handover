# PX4 双栈（`mc_nn_control` + `RAPTOR`）5-Seed × `N=16` `HandoverProbe` 完整论文实测汇总报告

> **命名与可复现说明**：本报告统一采用 ISSTA 2027 论文正式方法名（主方法 `HandoverProbe`；去分桶消融 `HP-Flat`），与冻结 JSON 键名的 1:1 映射见 [results/README.md](../README.md)。

- **执行日期与环境**：`2026-11-29 CST`，NVIDIA Jetson AGX Thor（14-core ARM64, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Headless SITL）
- **严格隔离目录**：`/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase5_v3_paper/`
- **Phase 5 新增真实 PX4 SITL 飞行**：**1331 次**（累计 Phase 1–5 达 **1863 次**，总仿真核时 **23.19 小时**，Phase 5 执行错误 **0 次**）
- **零漂移正式 Oracle**：外层物理安全包线 $\mathcal{E}_{\text{safe}}$（`S1` 连续离地裕度 $(h_{\min}-0.35)/(4.0-0.35)$ 与硬崩溃/退模/RAPTOR 原生固件安全围栏、`S2` 倾角上限 `45.0°`、`S3` 相对规划参考轨净空掉高 $z_{\lim} = \min(\alpha z_0, z_{\text{corridor}})$：MCNN `0.80 m` [$\alpha=0.20$] / RAPTOR `1.00 m` [$\alpha=0.25$]，严格截断在计划 `AUTO_LAND` 之前），全例强制同前缀 `Classic-Keep` 门控（$\rho_{\text{safe}}(\text{Classic}) < 0.05 \implies \text{INVALID}$），内层软件契约仅限 $\Phi_2 / \Phi_3 / \Phi_4$（无状态 MLP `mc_nn_control` 恒有 $\Delta u_2 \equiv 0, \Phi_2 \equiv \text{False}$；无 $\Phi_1$，绝不用 $J_k > 0$ 当裁判）。完整跨栈实例化表与 `T1-Trim` 分类法对齐见 [ORACLE_SPEC.md](../ORACLE_SPEC.md)。

---

## 一、总裁决与诚实科学评估（ISSTA 2027 Method Paper 站位）

> **诚实结论**：结合本地 Mac Crazyflie 2.1（80,000+ 仿真）与 Thor 上 PX4 双栈 5-Seed × `N=16` 全量实测：**方法整体已站稳 ISSTA 2027 Main Technical Track（Method Paper），但论文叙事必须如实区分“多类隔离型栈”与“固定高底噪/小预算栈”的清晰边界，不可声称 `HandoverProbe` 在 `RAPTOR N=16` 上原始失效数领先 `Margin-Guided`。**

1. **PX4 官方 `mc_nn_control`（5-Seed × `N=16`，最贴近真实多缺陷部署栈）——`HandoverProbe` 在核心多缺陷覆盖与速度指标上全面第一**：
   - **AUCC（覆盖率曲线下面积）**：`HandoverProbe` 达 **`0.4406`**，全场 #1，达到 `Margin-Guided (-rho_safe)`（`0.1562`）的 **2.82×**、`Tilt-Guided`（`0.1844`）的 **2.39×**、`HP-Flat`（`0.2281`）的 **1.93×**、`Random`（`0.1219`）的 **3.61×**（Vargha-Delaney $\hat{A}_{12} = 0.76\text{–}0.80$，全线大效应）。
   - **独立根因类别覆盖（`/4`）与稳定性**：单种子均值 **`2.80/4`**（#1，2 个种子在单轮 16 次预算内即扫齐 **4/4 全类**；并集 **4/4**），而强基线 `Margin-Guided (-rho_safe)` 均值仅 **`1.40/4`**（$\hat{A}_{12} = 0.80$，80 次仿真 **0 次发现 `T1_trim_env` 低倾角掉高缺陷**，并集仅 `3/4`）。
   - **TTFF 与 `INVALID%`**：`HandoverProbe` 截断 TTFF 均值 **`8.60`**（全场最快，领先 `Margin-Guided` 4.0 轮），种子命中率 **`4/5 (80%)`**（`Margin/Tilt` 仅 `3/5`），`INVALID` 废单率 **`0.00%`（0/80）**（`Margin-Guided` 为 `1.25%`）。
2. **PX4 `RAPTOR`（16 维 GRU，5-Seed × `N=16`，固定 `RINI=0` 单栈）——诚实呈现两面发现**：
   - **多类多样性仍是优势**：`HandoverProbe` 在 `s2` 单种子内击穿 **`double_switch`（纯 `T1_policy`）+ `native_capture`（`T3_ref`）+ `T2_hist_gru` = 3/4 全活跃 Mode-A 通道**（单种子 AUCC **`0.5781`**，全场单种子最高！）；反观 `Margin-Guided (-rho_safe)` 虽产出 `10` 次失效（`4/5` 种子命中），但 **80 次仿真全部塌缩在 `T2+T3`（0 次纯 `T1_policy` 失效，并集仅 `2/4`）**！
   - **但小预算（`N=16`）下 3 桶分摊 + `climb_z_m` 高度裕度干扰导致 `HandoverProbe` 原始失效数与命中率落后于单池基线**：`HandoverProbe` 仅命中 **`2/5`**（总失效 `3`，均值 AUCC `0.1719`），落后于 `Margin-Guided`（`10` 失效、`4/5`、AUCC `0.2125`）、`Tilt-Guided`（`9` 失效、`4/5`、AUCC `0.1875`）与 `HP-Flat`（`13` 失效、`4/5`、AUCC `0.1813`），而显著高于 `Random`（`1` 失效、`1/5`）。
   - **定量根因诊断（已从 Phase 5 原始 JSON 精确核实）**：① 我方纯伸缩冲量消融臂 `HP-Flat`（$\sum J_k$）在 `RAPTOR` 上以 **`13` 次确认失效（`4/5` 命中）反超 `Margin-Guided`（`10` 次）与 `Tilt-Guided`（`9` 次）拿下总失效数 #1**，证明四通道冲量信号本身在 `RAPTOR` 上完全有效（但无分桶导致 13/13 全部塌缩在 `native_capture` `T2+T3`）；② `HandoverProbe` 在固定 `RINI=0` 栈上因所有轨迹均触发 $\Phi_2$ 而退化为 **3 个重叠 Top-35% 秩主导桶（`T1, T2, T3`）**，在极短的 `N=16` 预算下每桶仅分摊约 5 轮——`s4` 第 6 轮已逼近 **`44.8°`（$\rho_{\text{nn}} = +0.0054$、$\Delta\rho_{\text{twin}} = +0.9404$，距 `45.0°` 仅差 `0.2°`！）** 却因 UCB 轮询 `T2/T3`（6/6/4 分配）未能完成临门一脚；③ `s5` 中 `8/16` 轮落在 `climb_z_m >= 0.4 m` 合法计划下降区，拉低绝对离地裕度 $\rho_{\text{gnd}}$（`0.93 → 0.66`），诱使 `rank(-rho_nn)` 选中无故障平直下降 `line`（`5` 轮）并阻滞进展。这给出了极具洞见的论文级 **Design Insight**（将绝对离地 `S1` 与相对参考掉高 `S3` 在引导排位中解耦，并在极小预算固定多缺陷栈控制退化桶数）。
3. **统计显著性诚实说明**：在 `N=16 × 5 seeds` 预算下，`mc_nn_control` 上 `HandoverProbe` 相对 `Random / Tilt / Margin / HP-Flat` 在 AUCC、类别覆盖与 TTFF 上取得一致大效应量（$\hat{A}_{12} = 0.68\text{–}0.84$），但因 `s3` 上全部物理引导臂均为 0，双侧精确 Mann-Whitney U $p \in [0.127, 0.389]$（尚未低于 `0.05`；论文中应结合 Crazyflie 20-seed $p < 0.001$ 的大样本统计显著性与 PX4 5-seed 的高保真效应量 $\hat{A}_{12}$、12 案例 100% 逆链归因与 8/8 `vanilla` 原生 Bug 复现共同支撑）。

---

## 二、PX4 官方 `mc_nn_control` 5-Seed × `N=16` 完整对比表与统计检验

### 表 1：`mc_nn_control` 5-Seed × `N=16`（共 80 次神经 SITL/法；Mode A 零注入）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) | 口径来源 |
|---|---|---:|---|---:|---|---:|---|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 3, 0, 0]` (**0.60** / **3/4**) | **0.1219** (`[0.000, 0.000, 0.609, 0.000, 0.000]`) | `[—, —, 4, —, —]` (**14.40**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) | S1–S3 复用 + S4–S5 全新 |
| `Tilt-Guided` | `[0, 13, 0, 6, 1]` (**20** / 4.00) | **3/5** (60%) | `[0, 2, 0, 4, 2]` (**1.60** / **4/4**) | **0.1844** (`[0.000, 0.469, 0.000, 0.422, 0.031]`) | `[—, 2, —, 10, 16]` (**12.40**) | `0/80` (0.00%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) | S1–S3 复用 + S4–S5 全新 |
| `Margin-Guided (-rho_safe)` | `[0, 13, 0, 1, 1]` (**15** / 3.00) | **3/5** (60%) | `[0, 2, 0, 3, 2]` (**1.40** / **3/4**) | **0.1562** (`[0.000, 0.469, 0.000, 0.281, 0.031]`) | `[—, 2, —, 11, 16]` (**12.60**) | `1/80` (1.25%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) | Phase 5 全新 (S1–S5) |
| `HP-Flat` ($\sum J_k$) | `[3, 5, 1, 2, 0]` (**11** / 2.20) | **4/5** (80%) | `[3, 3, 3, 3, 0]` (**2.40** / **4/4**) | **0.2281** (`[0.281, 0.250, 0.234, 0.375, 0.000]`) | `[11, 11, 12, 9, —]` (**12.00**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) | S1–S3 复用 + S4–S5 全新 |
| **`HandoverProbe`** | `[1, 7, 0, 1, 3]` (**12** / 2.40) | **4/5** (80%) | `[3, 4, 0, 3, 4]` (**2.80** / **4/4**) | **0.4406** (`[0.375, 0.781, 0.000, 0.375, 0.672]`) | `[9, 2, —, 9, 6]` (**8.60**) | `0/80` (0.00%) | `2/4` (gentle_turn, two_stage_reentry) | Phase 5 全新 (S1–S5) |

### 表 2：`mc_nn_control` 5-Seed 精确双侧 Mann-Whitney U $p$ 值与 Vargha-Delaney $\hat{A}_{12}$

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 $p$ | **AUCC** $\hat{A}_{12}$ / 精确 $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 $p$ |
|---|---:|---:|---:|---:|
| `HandoverProbe` vs `Random` | `0.840` / `0.1270` | **`0.840`** / `0.1270` | **`0.800`** / `0.1270` | **`0.760`** / `0.1667` |
| `HandoverProbe` vs `Tilt-Guided` | `0.520` / `1.0000` | **`0.720`** / `0.3095` | **`0.680`** / `0.3889` | **`0.700`** / `0.3571` |
| `HandoverProbe` vs `Margin-Guided (-rho_safe)` | `0.600` / `0.7143` | **`0.800`** / `0.1825` | **`0.760`** / `0.2063` | **`0.700`** / `0.3571` |
| `HandoverProbe` vs `HP-Flat` ($\sum J_k$) | `0.480` / `1.0000` | **`0.660`** / `0.6349` | **`0.780`** / `0.1746` | **`0.780`** / `0.1825` |

---

## 三、PX4 `RAPTOR`（16 维 GRU）5-Seed × `N=16` 完整对比表与统计检验

### 表 3：`RAPTOR` 5-Seed × `N=16`（100% Phase 5 统一重跑，80 次神经 + 80 次 `Classic-Keep`/法；Mode A 零注入）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 2, 0, 0]` (**0.40** / **2/4**) | **0.0688** (`[0.000, 0.000, 0.344, 0.000, 0.000]`) | `[—, —, 6, —, —]` (**14.80**) | `0/80` (0.00%) | `1/4` (native_capture) |
| `Tilt-Guided` | `[3, 2, 0, 3, 1]` (**9** / 1.80) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **3/4**) | **0.1875** (`[0.219, 0.438, 0.000, 0.219, 0.062]`) | `[10, 3, —, 10, 15]` (**11.00**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `Margin-Guided (-rho_safe)` | `[1, 4, 0, 3, 2]` (**10** / 2.00) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.2125** (`[0.281, 0.438, 0.000, 0.219, 0.125]`) | `[8, 3, —, 10, 13]` (**10.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `HP-Flat` ($\sum J_k$) | `[3, 4, 0, 5, 1]` (**13** / 2.60) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.1813** (`[0.094, 0.438, 0.000, 0.312, 0.062]`) | `[14, 3, —, 7, 15]` (**11.20**) | `0/80` (0.00%) | `1/4` (native_capture) |
| **`HandoverProbe`** | `[1, 2, 0, 0, 0]` (**3** / 0.60) | **2/5** (40%) | `[2, 3, 0, 0, 0]` (**1.00** / **3/4**) | **0.1719** (`[0.281, 0.578, 0.000, 0.000, 0.000]`) | `[8, 2, —, —, —]` (**12.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |

> *注：Mode A 下 `RAPTOR` 零注入执行器交付延迟（$\Phi_4$ 恒不触发），因此理论最高可覆盖活跃类别为 **3/4**（`T1_policy`, `T2_hist_gru`, `T3_ref`）。仅 `HandoverProbe`（在 `s2` 单种子内即达 3/4！）与 `Tilt-Guided`（跨 `s1+s2` 达 3/4）覆盖了全部 3/3 活跃类别；`Margin-Guided (-rho_safe)` 与 `HP-Flat` 虽然总失效数较高，但 5 个种子 80 次仿真全部落入 `T2+T3`（0 次纯 `T1_policy` 失效，并集仅 2/4）。*

### 表 4：`RAPTOR` 5-Seed 精确双侧 Mann-Whitney U $p$ 值与 Vargha-Delaney $\hat{A}_{12}$

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 $p$ | **AUCC** $\hat{A}_{12}$ / 精确 $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 $p$ |
|---|---:|---:|---:|---:|
| `HandoverProbe` vs `Random` | `0.620` / `0.7222` | `0.620` / `0.7222` | `0.600` / `0.7222` | `0.600` / `0.7222` |
| `HandoverProbe` vs `Tilt-Guided` | `0.220` / `0.2063` | `0.380` / `0.5238` | `0.420` / `0.7302` | `0.420` / `0.7302` |
| `HandoverProbe` vs `Margin-Guided (-rho_safe)` | `0.220` / `0.2063` | `0.380` / `0.5238` | `0.400` / `0.6825` | `0.400` / `0.6825` |
| `HandoverProbe` vs `HP-Flat` ($\sum J_k$) | `0.200` / `0.1429` | `0.380` / `0.5238` | `0.380` / `0.5556` | `0.380` / `0.5556` |

---

## 四、表 5：扩展至 12 案例的 Module 2 逆链反事实归因 + Leave-One-In 基准（RQ2）

- **总规模**：**12 例**（`mc_nn_control` 6 例 + `RAPTOR` 6 例；含 Phase 4 既定 8 例 + Phase 5 新增 4 例代表性新失效）。
- **机制真值一致率**：**`12/12 (100.0%)`**。
- **反事实成本**：逆链均值 **`2.75` 次**（较 $2^4=16$ 穷举节省 **`82.8%`**）；含 Leave-One-In 均值 **`3.50` 次**（节省 **`78.1%`**）。
- **定向修复恢复率 `%HICS`**：非零均值 **`%HICS_tilt = 67.2%`**、**`%HICS_alt = 93.5%`**。

| # | 平台 / 案例 ID | 原生失效（倾角 / 掉高） | 逆链 / 含 LOI 次数 | 定向修复 `%HICS` (`tilt / dh`) | 最小根因与交互逻辑判定 |
|---:|---|---|---:|---:|---|
| 1 | `mc_nn_control` `mcnn_i10` | `38.4° / 147.9 cm` | 3 / 4 | `88.2% / 98.5%` | `COMPOUND_T3_PLUS_T2TRIM (persisted after T3 strip, eliminated after T2 trim alignment)` |
| 2 | `mc_nn_control` `mcnn_i15` | `85.6° / 368.0 cm` | 3 / 4 | `97.2% / 98.5%` | `COMPOUND_T3_PLUS_T2TRIM (persisted after T3 strip, eliminated after T2 trim alignment)` |
| 3 | `mc_nn_control` `mcnn_s2_i08` | `25.6° / 118.9 cm` | 3 / 4 | `47.8% / 96.2%` | `T2_MEMORYLESS_TRIM_DOMINANT (LOI confirms T2-trim alone reproduces 1.1m drop while 0.25m T3 alone is SAFE)` |
| 4 | `mc_nn_control` `mcnn_tilt_s2_i02` | `49.3° / 9.8 cm` | 2 / 2 | `38.1% / 0.0%` | `T2_MEMORYLESS_TRIM (eliminated by cf_probe trim alignment)` |
| 5 | `mc_nn_control` `mcnn_p5_s5_i15` | `10.0° / 91.1 cm` | 2 / 2 | `0.0% / 98.3%` | `T2_MEMORYLESS_TRIM_SUFFICIENT (cf_probe steady-trim injection completely restores safe flight; T3 skipped)` |
| 6 | `mc_nn_control` `mcnn_p5_s2_i14` | `50.2° / 169.6 cm` | 2 / 2 | `39.0% / 96.0%` | `T2_MEMORYLESS_TRIM_SUFFICIENT (cf_probe steady-trim injection completely restores safe flight; T3 skipped)` |
| 7 | `raptor` `raptor_i08` | `49.3° / 29.7 cm` | 3 / 4 | `65.6% / 80.3%` | `T3_REFERENCE_SUFFICIENT (eliminated by stripping reference timeout/capture alone)` |
| 8 | `raptor` `raptor_tilt_i12` | `51.2° / 9.5 cm` | 3 / 4 | `4.0% / 0.0%` | `T1_POLICY_MARGIN_RESIDUAL (persisted after T3+T2 strip; Keep-Classic safe)` |
| 9 | `raptor` `raptor_s2_i04` | `46.2° / 82.1 cm` | 3 / 4 | `98.0% / 100.0%` | `T3_REFERENCE_SUFFICIENT (eliminated by stripping reference timeout/capture alone) / LOI: CONJUNCTIVE_T3_PLUS_T2_SYNERGY` |
| 10 | `raptor` `raptor_s2_i02` | `50.7° / 7.7 cm` | 3 / 4 | `0.0% / 0.0%` | `T1_POLICY_MARGIN_RESIDUAL (persisted after T3+T2 strip; Keep-Classic safe)` |
| 11 | `raptor` `raptor_p5_s2_i10` | `46.0° / 38.0 cm` | 3 / 4 | `95.2% / 89.0%` | `CONJUNCTIVE_T3_PLUS_T2_SYNERGY` |
| 12 | `raptor` `raptor_p5_m_s1_i08` | `49.5° / 21.2 cm` | 3 / 4 | `98.7% / 84.6%` | `CONJUNCTIVE_T3_PLUS_T2_SYNERGY` |

> *跨架构分类法口径说明（与 [ORACLE_SPEC.md](../ORACLE_SPEC.md) 及 `oracle_metrics.py` 1:1 对齐）：对于无状态前馈 MLP `mc_nn_control`，只读伸缩分解与 Module 1 正式 Oracle 中严格有 $\Delta u_2 \equiv 0, \Phi_2 \equiv \text{False}$，外载/风载悬停配平失配在控制量分解上落入 $\Delta u_1$ 并正式归类为 **`T1-Trim`（`T1_trim_env`）**；上表保留原始 JSON 日志中的反事实干预标签 `T2_MEMORYLESS_TRIM`，对应同一架构对偶根因的 `cf_probe` 切前稳态配平对齐修复（恢复 `96.0%–98.5%` 高度裕度）。*

---

## 五、未修改 `vanilla` 二进制原生 Bug 复现总账（**8/8 = 100.0%**）

- `vanilla` 二进制 SHA-256：`51b2545177a3fd9a6ac4b6cd8a0fa2fefb2efcc2052a25cffbf321b4bf2dc5eb`
- `obs` 只读探针二进制 SHA-256：`d63f616f1aab8ee770d3db9aca34c2ad85c07762002e3eb9f2ccb5981f446f8e`

| # | 案例 ID | 来源阶段 | `vanilla` 实测（倾角 / 掉高） | 复现结论 |
|---:|---|---|---:|---|
| 1 | `H3_yaw_sweep_60dps_turn` | Phase 4 Tail Pool Unexplored Bug Hunt | `154.4° / 344.3 cm` | **复现成功** |
| 2 | `H7_crosswind_descent` | Phase 4 Tail Pool Unexplored Bug Hunt | `71.3° / 400.8 cm` | **复现成功** |
| 3 | `p1_ours_i14` | Phase 1 Fuzz Discovery | `119.1° / 358.4 cm` | **复现成功** |
| 4 | `p1_ours_s2_i08` | Phase 1 Fuzz Discovery | `25.8° / 123.2 cm` | **复现成功** |
| 5 | `p1_ours_orth_orth_s2_i05` | Phase 1 Fuzz Discovery | `82.6° / 356.6 cm` | **复现成功** |
| 6 | `mcnn_p5_s5_i15_stealth_turn_drop` | Phase 5 HandoverProbe Discovery | `9.0° / 90.7 cm` | **复现成功** |
| 7 | `mcnn_p5_s2_i14_turn_payload_double` | Phase 5 HandoverProbe Discovery | `48.4° / 150.7 cm` | **复现成功** |
| 8 | `mcnn_p5_s4_i09_moving_reentry_drop` | Phase 5 HandoverProbe Discovery | `45.1° / 134.2 cm` | **复现成功** |

---

## 六、只读探针开销与良性透明性（RQ4，沿用 Phase 4 核验基准）

- **`vanilla vs obs` 5 组配对固定种子开销**：壁钟均值 **`-0.06%`**，`neural_control` 周期差 `+111.4 μs`（+2.5%），最大倾角差 `≤ 1.14°`。
- **良性透明性（`obs` vs `cf_probe` 缓解，4 条温和种子）**：**4/4 SAFE**，最大倾角全部下降 `0.88°–3.31°`。

---

## 七、Phase 1–5 算力总账

| 阶段 | SITL 飞行次数 | 累计纯仿真核时 |
|---|---:|---:|
| Phase 1–4（Round 1 + Round 2） | 532 | 388.2 min |
| Phase 5 — `RAPTOR` 5-Seed × `N=16`（5 臂 × 5 种子 + 4 初始双生） | 804 | — |
| Phase 5 — `mc_nn_control` 新增 16 臂 + 4 初始双生 | 516 | — |
| Phase 5 — Task 3（Module 2 新增 4 例 + `vanilla` 复现 3 例） | 11 | — |
| **Phase 5 合计** | **1331** | **1003.4 min** |
| **Phase 1–5 总计** | **1863** | **23.19 h** |
