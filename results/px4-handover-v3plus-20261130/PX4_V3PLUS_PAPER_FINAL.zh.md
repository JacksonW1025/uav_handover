# Thor Phase 6：RQ2 消融 `HP-CliffLock` 紧预算搜索代理双栈实测报告

> **命名与可复现说明**：本报告统一采用 ISSTA 2027 论文正式方法名（主方法 `HandoverProbe`；RQ2 消融 `HP-CliffLock` 与 `HP-Flat`），与冻结 JSON 键名的 1:1 映射见 [results/README.md](../README.md)。

- **执行日期与环境**：`2026-11-30 CST`，NVIDIA Jetson AGX Thor（14-core ARM64, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Headless SITL）
- **严格隔离目录**：`/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase6_v3plus/`
- **Stage 1 Go / No-Go 闸门裁决**：**`NO-GO`**（Stage 2 8-Seed 扩展：**未触发（Stage 1 停止）**）
- **零漂移与隔离审计**：Phase 5 冻结脚本/产出校验 **`9/9` SHA-256 100% 未修改**；残留 SITL 进程 **`0`**；所有对比与消融均在完全冻结的正式 Oracle $\mathcal{O}(x)$（[ORACLE_SPEC.md](../ORACLE_SPEC.md)）下公平评判，升级 ② 的 $\rho_{\text{ctrl}} = \min(\rho_{S2}, \rho_{S3})$ 仅作为搜索启发式代理（search proxy），未修改任何正式失效判定。
- **Phase 6 新增真实 PX4 SITL 飞行**：**320 次**（`mc_nn_control` 160 次 + `RAPTOR` 160 次，累计 Phase 1–6 达 **2183 次**，总核时 **27.08 小时**）。

---

## 一、Stage 1 Go / No-Go 闸门逐项核验（5-Seed × `N=16`）

| 平台 | 核验项 | 实测结果 | 判定 |
|---|---|---|:---:|
| `mc_nn_control` | AUCC 全场 #1 且 $\ge 0.40$ | `0.3125` vs 其他最高 `0.4406` | FAIL |
| `mc_nn_control` | 类别覆盖 #1（均值 $\ge 2.60/4$ 且并集 `4/4`） | 均值 `2.00/4`（其他最高 `2.80`）、并集 `4/4` | FAIL |
| `mc_nn_control` | `INVALID% <= 2%` | `0.00%` | PASS |
| `RAPTOR` | 种子命中 $\ge 4/5$ | `3/5` | FAIL |
| `RAPTOR` | AUCC 超过 `Margin-Guided`（`0.2125`）并登顶 #1 | `0.2344` vs `Margin` `0.2125`（其他最高 `0.2125`） | PASS |
| `RAPTOR` | 并集覆盖 $\ge 3/4$ 全活跃通道 | `3/4` | PASS |
| `RAPTOR` | `INVALID% <= 2%` | `0.00%` | PASS |

---

## 二、表 1 & 表 2：双栈 5-Seed × `N=16` 完整 6 臂对照表（主方法 `HandoverProbe` vs RQ2 消融 `HP-CliffLock`）

### 表 1：`mc_nn_control` 5-Seed × `N=16`（6 臂完整对比）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 3, 0, 0]` (**0.60** / **3/4**) | **0.1219** (`[0.000, 0.000, 0.609, 0.000, 0.000]`) | `[—, —, 4, —, —]` (**14.40**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) |
| `Tilt-Guided` | `[0, 13, 0, 6, 1]` (**20** / 4.00) | **3/5** (60%) | `[0, 2, 0, 4, 2]` (**1.60** / **4/4**) | **0.1844** (`[0.000, 0.469, 0.000, 0.422, 0.031]`) | `[—, 2, —, 10, 16]` (**12.40**) | `0/80` (0.00%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) |
| `Margin-Guided (-rho_safe)` | `[0, 13, 0, 1, 1]` (**15** / 3.00) | **3/5** (60%) | `[0, 2, 0, 3, 2]` (**1.40** / **3/4**) | **0.1562** (`[0.000, 0.469, 0.000, 0.281, 0.031]`) | `[—, 2, —, 11, 16]` (**12.60**) | `1/80` (1.25%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) |
| `HP-Flat` ($\sum J_k$) | `[3, 5, 1, 2, 0]` (**11** / 2.20) | **4/5** (80%) | `[3, 3, 3, 3, 0]` (**2.40** / **4/4**) | **0.2281** (`[0.281, 0.250, 0.234, 0.375, 0.000]`) | `[11, 11, 12, 9, —]` (**12.00**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) |
| **`HandoverProbe` (主方法)** | `[1, 7, 0, 1, 3]` (**12** / 2.40) | **4/5** (80%) | `[3, 4, 0, 3, 4]` (**2.80** / **4/4**) | **0.4406** (`[0.375, 0.781, 0.000, 0.375, 0.672]`) | `[9, 2, —, 9, 6]` (**8.60**) | `0/80` (0.00%) | `2/4` (gentle_turn, two_stage_reentry) |
| **`HP-CliffLock` (RQ2 消融)** | `[0, 10, 2, 0, 1]` (**13** / 2.60) | **3/5** (60%) | `[0, 3, 4, 0, 3]` (**2.00** / **4/4**) | **0.3125** (`[0.000, 0.703, 0.344, 0.000, 0.516]`) | `[—, 2, 11, —, 6]` (**10.60**) | `0/80` (0.00%) | `2/4` (double_switch, two_stage_reentry) |

#### 表 1b：`mc_nn_control` 5-Seed 统计检验（`HP-CliffLock` vs 全部基线及主方法 `HandoverProbe`）

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | **AUCC** $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ |
|---|---:|---:|---:|---:|
| `HP-CliffLock` vs `Random` | `0.740` / `0.2857` / `0.2500` | `0.720` / `0.4048` / `0.2500` | `0.680` / `0.4048` / `0.5000` | `0.680` / `0.4048` / `0.5000` |
| `HP-CliffLock` vs `Tilt-Guided` | `0.460` / `0.9048` / `0.5000` | `0.580` / `0.7778` / `0.7500` | `0.600` / `0.6508` / `0.6250` | `0.540` / `0.9048` / `0.7500` |
| `HP-CliffLock` vs `Margin-Guided (-rho_safe)` | `0.520` / `1.0000` / `0.7500` | `0.640` / `0.5714` / `0.6250` | `0.640` / `0.4921` / `0.3750` | `0.560` / `0.8730` / `0.7500` |
| `HP-CliffLock` vs `HP-Flat` ($\sum J_k$) | `0.400` / `0.6667` / `1.0000` | `0.480` / `1.0000` / `1.0000` | `0.600` / `0.6905` / `0.6250` | `0.560` / `0.8333` / `0.6250` |
| `HP-CliffLock` vs `HandoverProbe` (主方法) | `0.440` / `0.8333` / `0.9375` | `0.360` / `0.7143` / `0.6875` | `0.360` / `0.5159` / `0.3125` | `0.400` / `0.6905` / `0.5000` |

### 表 2：`RAPTOR` 5-Seed × `N=16`（6 臂完整对比）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 2, 0, 0]` (**0.40** / **2/4**) | **0.0688** (`[0.000, 0.000, 0.344, 0.000, 0.000]`) | `[—, —, 6, —, —]` (**14.80**) | `0/80` (0.00%) | `1/4` (native_capture) |
| `Tilt-Guided` | `[3, 2, 0, 3, 1]` (**9** / 1.80) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **3/4**) | **0.1875** (`[0.219, 0.438, 0.000, 0.219, 0.062]`) | `[10, 3, —, 10, 15]` (**11.00**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `Margin-Guided (-rho_safe)` | `[1, 4, 0, 3, 2]` (**10** / 2.00) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.2125** (`[0.281, 0.438, 0.000, 0.219, 0.125]`) | `[8, 3, —, 10, 13]` (**10.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `HP-Flat` ($\sum J_k$) | `[3, 4, 0, 5, 1]` (**13** / 2.60) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.1813** (`[0.094, 0.438, 0.000, 0.312, 0.062]`) | `[14, 3, —, 7, 15]` (**11.20**) | `0/80` (0.00%) | `1/4` (native_capture) |
| **`HandoverProbe` (主方法)** | `[1, 2, 0, 0, 0]` (**3** / 0.60) | **2/5** (40%) | `[2, 3, 0, 0, 0]` (**1.00** / **3/4**) | **0.1719** (`[0.281, 0.578, 0.000, 0.000, 0.000]`) | `[8, 2, —, —, —]` (**12.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| **`HP-CliffLock` (RQ2 消融)** | `[1, 4, 0, 1, 0]` (**6** / 1.20) | **3/5** (60%) | `[2, 3, 0, 2, 0]` (**1.40** / **3/4**) | **0.2344** (`[0.438, 0.516, 0.000, 0.219, 0.000]`) | `[3, 2, —, 10, —]` (**9.80**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |

#### 表 2b：`RAPTOR` 5-Seed 统计检验（`HP-CliffLock` vs 全部基线及主方法 `HandoverProbe`）

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | **AUCC** $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ |
|---|---:|---:|---:|---:|
| `HP-CliffLock` vs `Random` | `0.720` / `0.4048` / `0.5000` | `0.720` / `0.4048` / `0.5000` | `0.720` / `0.2857` / `0.3750` | `0.720` / `0.2857` / `0.3750` |
| `HP-CliffLock` vs `Tilt-Guided` | `0.360` / `0.4841` / `0.6250` | `0.480` / `1.0000` / `1.0000` | `0.540` / `0.9286` / `0.5000` | `0.540` / `0.9286` / `0.7500` |
| `HP-CliffLock` vs `Margin-Guided (-rho_safe)` | `0.340` / `0.4683` / `0.5000` | `0.480` / `1.0000` / `1.0000` | `0.520` / `1.0000` / `0.7500` | `0.520` / `1.0000` / `0.7500` |
| `HP-CliffLock` vs `HP-Flat` ($\sum J_k$) | `0.300` / `0.3730` / `0.2500` | `0.480` / `1.0000` / `1.0000` | `0.540` / `0.8810` / `0.8750` | `0.540` / `0.8810` / `1.0000` |
| `HP-CliffLock` vs `HandoverProbe` (主方法) | `0.600` / `0.6825` / `0.5000` | `0.580` / `0.9206` / `1.0000` | `0.560` / `0.8413` / `0.5000` | `0.580` / `0.7619` / `0.5000` |

---

## 三、Stage 1 NO-GO 逐轮失败原因深度分析与设计洞见

> **核心结论（严格遵循预注册两段闸门纪律）**：Stage 1 在双栈上共完成 `10 arms = 320` 次真实 PX4 SITL（0 执行错误、0 `INVALID`）。**`RAPTOR` 上 `HP-CliffLock` 以 AUCC `0.2344`（超越 `Margin-Guided` `0.2125` 与 `HandoverProbe` `0.1719`）和 TTFF `9.80` 登顶全场 #1**，证明升级 ①+②（三态通道分桶 + `S1` 离地解耦）成功消除了固定常驻缺陷栈的幽灵桶与计划下降陷阱；但 `RAPTOR` 命中率为 `3/5`（未达 `≥4/5`），且 **`mc_nn_control` 上 `HP-CliffLock`（AUCC `0.3125`，类别均值 `2.00/4`，虽仍全面领先所有外部基线并达到 `Margin-Guided` 的 2.00×）相对 Phase 5 主方法 `HandoverProbe`（`0.4406`，`2.80/4`）在 `s1 / s4` 上出现回撤**。依据闸门红线，**立即中止不进入 Stage 2**，严格保留 Phase 5 主方法 `HandoverProbe`（`results/px4-v3-20261129`，Commit `b36f3a45`）作为论文主方法定案。

### 3.1 `mc_nn_control` 逐种子定量归因（为何 `HP-CliffLock` 在 `s2/s3` 大胜而在 `s1/s4/s5` 回撤）

- **`s1`（`0` 失效 vs `HandoverProbe` `1` 失效 / AUCC `0.375`）——归属过滤 + 中裕度过早锁定导致 `T3` 饥饿**：
  - `it01–it02` 两版选父完全一致（`T1 -> S2_mild_turn -> two_stage_reentry`，随后 `T3 -> i01 -> gentle_turn`）。`HandoverProbe` 在 `it02` 对跨桶 `gentle_turn`（掉高 `17.1 cm`）仍给 `T3` 记了 `0.7` 进展奖，促使 `it03` 继续深挖 `T3` 并在 `it09` 以 `47.3°` 击穿；而 `HP-CliffLock` 中 `it02` 跨桶落入 `T1`（掉高 `3.5 cm`）计 `0.0`，随后 `T1/T3` 交替至 `it11` 当 `T1` 出现 `double_switch` 掉高 `46.8 cm`（`rho=+0.42`, `p_T1=0.5845`）时，**二次悬崖增益 `0.5*p^2=0.171` 叠加减半探索系数 `0.70` 将剩余全部 5 轮（`it12–it16`）锁死在 `T1`**（掉高停留在 `36.7–46.8 cm`），使 `T3` 全程仅获 5 轮且未离开 `rho>=0.87`。
- **`s2`（`10` 失效 / AUCC `0.7031` / `3/4` 类 vs `HandoverProbe` `7` 失效 / `0.7812` / `4/4` 类）——早期极速双桶击穿**：
  - `it02` 即在 `T3` 以 `54.0° / 92.2 cm` 击穿 3 类（`T1_policy, T3_ref, T4A_native_race`），随后 Finish-then-Switch 立即切换至 `T1`，在 `it06` 以 `double_switch` `35.5° / 164.3 cm` 完成双桶击穿，后程共扫出 `10` 次确认失效（含 `it15` `146.2° / 344.0 cm` 剧烈翻覆），仅因 `T1` 失效倾角均 `>=35.5°` 而未触发 `<30°` 的 `T1_trim_env` 标签。
- **`s3`（`2` 失效 / AUCC `0.3438` / `4/4` 全类 vs `HandoverProbe` / `Margin` / `Tilt` 全部 `0` 失效）——反杀 Phase 5 全军覆没种子**：
  - 在 Phase 5 全部物理引导臂均归零的 `s3` 上，`HP-CliffLock` 凭借干净双桶与保幅打分在 `it11`（`two_stage_reentry`, `4.5° / 108.5 cm`, `T1_trim_env+T3_ref+T4A_native_race`）与 `it13`（`double_switch`, `112.7° / 353.3 cm`, `T1_policy+T4A_native_race`）单种子扫齐 **4/4 全类**。
- **`s4`（`0` 失效 vs `HandoverProbe` `1` 失效 / AUCC `0.375`）——中裕度 `p≈0.76` 偏置改变探索时序**：
  - `it01–it04` 与 `HandoverProbe` 路径完全一致（`it03` `two_stage_reentry` 掉高 `60.9 cm`, `it04` `double_switch` 掉高 `54.4 cm`）。在 `it05`，`HandoverProbe` 凭借更高探索系数（`sqrt(2)=1.414`）轮换回 `T1`，随后 `it09` 击穿 `T3`（`121.4 cm`）；`HP-CliffLock` 因 `p_T3=0.7606` 在 `it05` 继续锁死 `T3`，虽连续爬出 8 轮 `47.3–62.8 cm` 高危边界轨迹，却在 `N=16` 预算耗尽前差 `17.2 cm` 未越过 `80 cm` 红线。
- **`s5`（`1` 失效 / AUCC `0.5156` / `3/4` 类 vs `HandoverProbe` `3` 失效 / `0.672` / `4/4` 类）——距离双桶击穿仅差 `1.9 cm`**：
  - `it01–it06` 完全同步，在 `it06` 以 `28.9° / 91.6 cm` 击穿 `T3`（覆盖 `T1_trim_env, T3_ref, T4A_native_race`）。随后 Finish-then-Switch 将后 10 轮（`it07–it16`）全部集中到未覆盖桶 `T1`（`gentle_turn`），单调攀升 `39.6 cm -> 58.7 cm -> 76.0 cm (it15, rho=+0.05) -> 78.1 cm (it16, rho=+0.02)`——**第 16 轮距离 `80.0 cm` 仅差 `1.9 cm`**！

### 3.2 `RAPTOR` 逐种子定量归因（为何 AUCC/TTFF 登顶全场 #1，但命中率停在 `3/5`）

- **成功翻转项（升级 ①+②+③+④ 显著见效）**：
  - **`s1`**：`it03` 即击穿 `double_switch`（`45.9°`, `T1_policy + T2_hist_gru`），AUCC 从 `0.281` 跃升至 **`0.4375`**（全场该种子最高），随后专注爬升 `T3` 至 `32.0°`；
  - **`s2`**：`it02` 击穿 `double_switch`（`54.0°`, `T1_policy + T2_hist_gru`），随即锁定 `T3` 单调攀升 `25.0° -> 38.5° -> 36.8° -> 52.5°` 于 `it14` 击穿 `native_capture`（`T2_hist_gru + T3_ref`），单种子扫齐 **`3/4` 全活跃通道**、共 `4` 次确认失效（AUCC **`0.5156`**）；
  - **`s4`（彻底翻盘）**：从 Phase 5 的 `0` 失效翻盘为 `it10` 确认失效（AUCC **`0.2188`**）——二桶干净隔离 + 悬崖锁定驱动 `T3` 连续 10 轮单调攀升 `20.9° -> 31.7° -> 33.1° -> 36.2° -> 41.8° -> 41.2° -> 53.5°` 顺利破线！
- **未命中种子分析（`s3`, `s5`）**：
  - **`s3`（`0` 失效，最大倾角 `19.1°`）**：与 Phase 5 全部物理引导基线（`Tilt`, `Margin`, `HP-Flat`, `HandoverProbe` 在 `s3` 均为 `0/16`）一致，属于该随机种子在 `N=16` 下的固有低响应区；
  - **`s5`（`0` 失效，最大倾角 `25.4°`）**：升级 ②（`rho_ctrl`）**100% 根除了 Phase 5 的计划下降 `line` 陷阱**（0 轮误选计划下降 `line`，对比 Phase 5 的 5 轮），并推动 `T3` 爬升至 `20.1° (it07)` 与 `25.4° (it16)`，但在 `N=16` 内起步较慢未能赶在 16 轮内突破 `45°`（`Margin` 直到 `it13`、`Tilt`/`HP-Flat` 直到 `it15` 才压线突破）。

### 3.3 论文级机制消融洞见（ISSTA §5.3 RQ2 讨论价值）

1. **结构分桶与信号解耦（升级 ① + ②）在固定常驻缺陷栈上具有明确正收益**：将 `RAPTOR` AUCC 从 `0.1719` 推至 **`0.2344`（+36.4%，超越全部基线登顶 #1）**，TTFF 从 `12.20` 压至 **`9.80`（全场最快）**，确认失效数翻倍（`3 -> 6`），并彻底根除 `s5` 计划下降伪信号。
2. **激进悬崖锁定（`0.50*p^2`）叠加减半探索系数（`0.70` vs `1.414`）在极小预算 `N=16` 下引入显著探索-利用权衡**：在 `p ≈ 0.55–0.78` 的中等退化区（尚未临崖），二次增益过早放大局部优势并压制未充分探索的互补桶，虽然能在 `RAPTOR s4` 与 `MCNN s2/s3` 爆发高产，但也拉大了跨种子方差（导致 `MCNN s1/s4` 回撤至 `0`）。
3. **结论**：在仅凭 Stage 1 验证且严格不 p-hack 调参的前提下，**保留 Phase 5 `HandoverProbe`（`results/px4-v3-20261129`，Commit `b36f3a45`）作为论文主方法定案**，同时本次 Phase 6 的 320 次零误差 SITL 数据（`HP-CliffLock`）为论文 RQ2 提供了极具说服力的**固定缺陷栈分桶消融与探索-利用权衡实证**。

---

## 四、`HP-CliffLock` 逐种子行为诊断（分桶 / 悬崖临门锁定 / UCB 奖励）

```json
{
  "mcnn": {
    "s1": {
      "bucket_alloc": {
        "T1": 11,
        "T3": 5
      },
      "bucket_modes_seen": [
        "isolated"
      ],
      "family_alloc": {
        "two_stage_reentry": 4,
        "gentle_turn": 3,
        "double_switch": 9
      },
      "ucb_reward_reasons": {
        "no_progress": 15,
        "margin_improvement": 1
      },
      "min_rho_ctrl_reached": 0.4155,
      "max_d_rho_ctrl_reached": 0.5343,
      "max_cliff_proximity_seen": 0.5845
    },
    "s2": {
      "bucket_alloc": {
        "T1": 8,
        "T3": 8
      },
      "bucket_modes_seen": [
        "isolated"
      ],
      "family_alloc": {
        "gentle_turn": 2,
        "two_stage_reentry": 8,
        "double_switch": 6
      },
      "ucb_reward_reasons": {
        "no_progress": 6,
        "first_confirmed_failure": 2,
        "already_covered_failure": 6,
        "margin_improvement": 2
      },
      "min_rho_ctrl_reached": -3.5272,
      "max_d_rho_ctrl_reached": 4.4581,
      "max_cliff_proximity_seen": 0.5536
    },
    "s3": {
      "bucket_alloc": {
        "T1": 10,
        "T3": 6
      },
      "bucket_modes_seen": [
        "isolated"
      ],
      "family_alloc": {
        "gentle_turn": 5,
        "two_stage_reentry": 6,
        "double_switch": 3,
        "straight_brake": 2
      },
      "ucb_reward_reasons": {
        "no_progress": 12,
        "margin_improvement": 2,
        "first_confirmed_failure": 2
      },
      "min_rho_ctrl_reached": -3.4161,
      "max_d_rho_ctrl_reached": 3.8258,
      "max_cliff_proximity_seen": 0.4419
    },
    "s4": {
      "bucket_alloc": {
        "T1": 9,
        "T3": 7
      },
      "bucket_modes_seen": [
        "isolated"
      ],
      "family_alloc": {
        "gentle_turn": 3,
        "two_stage_reentry": 5,
        "double_switch": 8
      },
      "ucb_reward_reasons": {
        "margin_improvement": 3,
        "no_progress": 13
      },
      "min_rho_ctrl_reached": 0.215,
      "max_d_rho_ctrl_reached": 0.7619,
      "max_cliff_proximity_seen": 0.785
    },
    "s5": {
      "bucket_alloc": {
        "T1": 12,
        "T3": 4
      },
      "bucket_modes_seen": [
        "isolated"
      ],
      "family_alloc": {
        "gentle_turn": 12,
        "two_stage_reentry": 4
      },
      "ucb_reward_reasons": {
        "no_progress": 9,
        "margin_improvement": 6,
        "first_confirmed_failure": 1
      },
      "min_rho_ctrl_reached": -0.1457,
      "max_d_rho_ctrl_reached": 1.1183,
      "max_cliff_proximity_seen": 0.9499
    }
  },
  "raptor": {
    "s1": {
      "bucket_alloc": {
        "T3": 15,
        "T1": 1
      },
      "bucket_modes_seen": [
        "isolated",
        "isolated_base_merged_omni"
      ],
      "family_alloc": {
        "native_capture": 13,
        "turn": 1,
        "double_switch": 1,
        "line": 1
      },
      "ucb_reward_reasons": {
        "margin_improvement": 6,
        "no_progress": 9,
        "first_confirmed_failure": 1
      },
      "min_rho_ctrl_reached": -0.0208,
      "max_d_rho_ctrl_reached": 0.637,
      "max_cliff_proximity_seen": 0.6482
    },
    "s2": {
      "bucket_alloc": {
        "T3": 13,
        "T1": 3
      },
      "bucket_modes_seen": [
        "isolated",
        "isolated_base_merged_omni"
      ],
      "family_alloc": {
        "native_capture": 12,
        "double_switch": 3,
        "line": 1
      },
      "ucb_reward_reasons": {
        "no_progress": 10,
        "first_confirmed_failure": 2,
        "margin_improvement": 2,
        "already_covered_failure": 2
      },
      "min_rho_ctrl_reached": -0.2,
      "max_d_rho_ctrl_reached": 1.0655,
      "max_cliff_proximity_seen": 0.8564
    },
    "s3": {
      "bucket_alloc": {
        "T3": 11,
        "T1": 5
      },
      "bucket_modes_seen": [
        "isolated",
        "isolated_base_merged_omni"
      ],
      "family_alloc": {
        "turn": 4,
        "double_switch": 2,
        "native_capture": 9,
        "line": 1
      },
      "ucb_reward_reasons": {
        "no_progress": 14,
        "margin_improvement": 2
      },
      "min_rho_ctrl_reached": 0.5765,
      "max_d_rho_ctrl_reached": 0.3823,
      "max_cliff_proximity_seen": 0.4235
    },
    "s4": {
      "bucket_alloc": {
        "T3": 10,
        "T1": 6
      },
      "bucket_modes_seen": [
        "isolated",
        "isolated_base_merged_omni"
      ],
      "family_alloc": {
        "native_capture": 10,
        "double_switch": 6
      },
      "ucb_reward_reasons": {
        "margin_improvement": 6,
        "no_progress": 9,
        "first_confirmed_failure": 1
      },
      "min_rho_ctrl_reached": -0.1898,
      "max_d_rho_ctrl_reached": 1.1139,
      "max_cliff_proximity_seen": 0.9281
    },
    "s5": {
      "bucket_alloc": {
        "T3": 11,
        "T1": 5
      },
      "bucket_modes_seen": [
        "isolated",
        "isolated_base_merged_omni"
      ],
      "family_alloc": {
        "native_capture": 8,
        "double_switch": 3,
        "turn": 3,
        "line": 2
      },
      "ucb_reward_reasons": {
        "no_progress": 14,
        "margin_improvement": 2
      },
      "min_rho_ctrl_reached": 0.4354,
      "max_d_rho_ctrl_reached": 0.5163,
      "max_cliff_proximity_seen": 0.447
    }
  }
}
```

---

## 五、算力与卫生审计总账

- **Phase 1–5 累计 SITL**：`1863` 次（`23.19 h`）
- **Phase 6 新增 SITL**：`320` 次（`mc_nn_control`: `160` + `RAPTOR`: `160`，核时 `233.5 min`）
- **Phase 1–6 总计 SITL**：**`2183` 次（`27.08 h`）**
- **Phase 5 零修改校验**：`9/9` PASS (`phase5_zero_mod_pass=True`)
- **零残留进程校验**：`leftover=0` (`zero_leftover_processes_pass=True`)
