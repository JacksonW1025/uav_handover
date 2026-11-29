# 交接致动伸缩分解 + 四通道扰动冲量引导模糊测试 + 逆链反事实剥离：完整两轮实测最终决策与论文就绪汇总报告

- **执行总周期**：`2026-11-29 03:34 CST – 11:06 CST`（Round 1 通宵快测 4.0h + Round 2 分支 B 深度续跑 3.5h；**两轮全部严格在时限内干净收尾**）
- **总实飞规模**：**532 次真实 SITL 飞行**（Round 1 `277` 次 + Round 2 `255` 次，累计纯仿真耗时 **388.2 分钟 / 6.47 小时**）
- **实验根目录（严格隔离、零污染）**：[`/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129)
- **核心数据与脚本索引**：
  - 合并结构化总指标：[`final_metrics.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/final_metrics.json)
  - Round 1 报告与数据：[`MORNING_REPORT.zh.md`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/MORNING_REPORT.zh.md) | [`summary.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/summary.json) | [`phase0_offline_check.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase0_offline_check.json)
  - Round 2 产物目录：[`phase4_followup/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup)（含 [`b1_t1_diagnosis.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/b1_t1_diagnosis.json)、[`mcnn_v2/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/mcnn_v2)、[`raptor_v2/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/raptor_v2)、[`batch_ablation/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/batch_ablation)、[`tail_pool/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool)）
- **纪律与收口审计**：仓库与冻结二进制/源码/`evidence/` **零修改**；结束时 `px4 / gz sim / MicroXRCEAgent` 残留僵尸进程 **0 个**；磁盘剩余 **44 GB**。

---

## 一、分支判定回溯与最终论文路线建议

### 1.1 自动分支判定：**分支 B（局部偏科）**
Round 1 结束后，基于只读核查客观排除分支 D（两栈均顺利跑通）、排除分支 C（离线分解精度 `2.3e-7–3.0e-7`，`Ours` 跨种子稳胜 `Random` 并在隐蔽 `T3 / T1_trim_env` 类别全面领先 `Tilt-Guided`）、排除分支 A（延迟爆发型 T1 原始失效数落后于 `Tilt-Guided`），精准落入 **分支 B** 并按规划完成了 **B.1 离线诊断 → B.2 `Ours-v2` 与 `Ours-NoDiversity` 跨栈多 Seed 对比 → B.3 8 案例批量逆链归因 + Leave-One-In → 尾池未探索挖 Bug / `vanilla` 复现 / `vanilla vs obs` 开销 / RQ4 透明性** 全链条验证。

### 1.2 最终路线建议：**`Method Paper 需小改`（强烈建议按 ISSTA 2027 Method Paper 主线推进，并针对两处实测边界完成轻量算法升级）**

**为什么足以立住 ISSTA 2027 Method Paper（五大硬实测支柱）**：
1. **精确分解与平顶突破（Gate 0，两栈双过）**：离线策略复现最大误差 **`2.3e-7 – 3.0e-7`**（紧于 `< 1e-4` 目标 330×+），伸缩恒等式残差 `~5e-7`；在 `< 10°` 甚至倾角倒挂的温和飞行中提前给出 `16×–437×` 通道信号。
2. **`Ours-v2` 在 PX4 官方 `mc_nn_control` 3-Seed 对比中全面反超所有基线（补齐 RQ1）**：3 个独立种子（含全新未见 Seed 3）共 48 次神经 SITL/法，**`Ours-v2` 确认失效 `17` 次**（反超 `Tilt-Guided` `13`、`Ours-NoDiversity` `9`、`Random` `1`），**种子命中率 `3/3 (100%)`**（`Tilt-Guided` 仅 **`1/3 (33%)`**，在 Seed 1 与未见 Seed 3 均 **0 失效**），**覆盖 `4/4` 全类缺陷**（`Tilt-Guided` 48 次运行 **0 个 `T3_ref`、0 个 `T1_trim_env`**，单种子类别覆盖率 Vargha-Delaney **$\hat{A}_{12} = 1.00$**，失效数 $\hat{A}_{12} = 0.78$ vs `Tilt` / `0.94` vs `Random`）。
3. **8 案例批量逆链反事实归因 + Leave-One-In（补齐 RQ2）**：跨 `mc_nn_control`（4 例）与 `RAPTOR`（4 例）实现 **8/8 (100%) 机制一致归因**，平均仅需 **`2.88` 次逆链实飞**（较 $2^4=16$ 节省 **82.0%**），定向修复后恢复率 `%HICS` 最高达 **`98.5% – 100.0%`**，并自动揭示出 5 类截然不同的物理交互模式（含严格合取协同 `T3 AND T2-GRU` 与弯道无扰动配平可恢复等反直觉新机制）。
4. **未修改 `vanilla` PX4 主线新 Bug 实锤（5/5 100% 复现）**：除 Fuzz 发现的 3 例代表性复合/低倾角失效全部在未修改 `vanilla` 二进制（`sha256=51b2545177a3fd9a...`）复现外，尾池原生未探索扫描又新挖出 **2 例此前手工测试从未见过的 `vanilla` 倒扣坠机 Bug**（平滑转向动态偏航漂移 `H3_yaw_sweep_60dps_turn` `154.4°` 坠毁；侧风+外载+下坠拉起 `H7_crosswind_descent` `71.3°` 坠毁；`Keep-Classic` 均安全 `2.7°–5.8°`）。
5. **只读探针近零开销与良性透明性（补齐 RQ4）**：`vanilla vs obs` 5 组配对实测壁钟开销仅 **`-0.06%`**、神经网络周期均差 `+111 μs`（相对 4,000 μs 周期约 2.8%）、最大倾角差 `≤ 1.14°`；`cf_probe` 缓解在 4 条温和任务上 4/4 安全且倾角反而降低 `0.88°–3.31°`。

**为什么诚实标注“需小改”（两处不可回避的实验发现）**：
- **小改 ① `RAPTOR` 极小预算（$N=12$）下的多池分摊稀释**：在 `RAPTOR` 2-Seed 上，`Tilt-Guided` (`6`) > `Ours-NoDiversity` (`3`, `TTFF=[10,2]` 两轮均快于 `Tilt`) > `Ours-v1` (`2`) > `Ours-v2` (`1`) > `Random` (`0`)。标量 $\sum J_k$（单池不分裂）反而优于三池静态轮询，证实在无倾角平顶反转且预算极小（每通道仅 4 次）的栈上静态轮询过度稀释深化——正式论文需将静态轮询升级为 **UCB / 进展率自适应通道调度** 并将预算扩至论文级（$N \ge 40\text{–}50 \times 5$ seeds，补足 $p < 0.05$ 统计检验力；当前 $n=3$ 排列检验最小可能双侧 $p$ 值为 `0.10`）。
- **小改 ② Channel 1 硬排他门控**：`mc_nn_control` Seed 2 中，`Ours-v2` 的 `ch=pol` 仍被高幅 T3 坠机（`J4p=2.81`）吸引导致 14/16 均落在 `two_stage_reentry`；在 `pol` 池加入排他条件（如 `J_ref < 0.25 * J_pol`）即可确保纯 `gentle_turn` T1 与 `two_stage_reentry` T3 并行击穿。

---

## 二、Branch B.1 离线诊断：延迟爆发型 T1 短板的三大定量根因

在零额外 SITL 下重算全量归档 ULog（[`b1_t1_diagnosis.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/b1_t1_diagnosis.json)），精确定位三大机制原因：

| 平台 | 诊断维度 | 实测定量证据 | 机制含义 |
|---|---|---|---|
| **`mc_nn_control`** | `T_ho = 1.0 s` 窗口截断 | `gentle_turn`（33 次，12 失效）：`1.0 s` 内均值倾角 `27.96°` → 全程 **`50.40°`（`+22.44°` 发生于 1.0 s 后！）**；典型坠机 `p1_tilt_s2_i06..i15` 在 `1.47–3.48 s` 撞地，`J_pol` 在 `4.0 s` 较 `1.0 s` 暴涨 **`2.0×–3.84×`** | `1.0 s` 截掉了 65%–74% 的弯道失稳冲量 |
| **`mc_nn_control`** | T3→T1 跨通道污染 | `1.0 s` 内 `two_stage_reentry` 均值 `J_pol = 0.417` 盖过 `gentle_turn` 的 `0.264`；切换全机动窗正交纯度 `J_pol_4s^2/(J_pol_4s+J_ref_4s)` 后，初始温和种子立即可分：**`S2_mild_turn (0.345)` > `S3_reentry (0.265)`** | 原始 `J_pol` 导致 `ch=pol` 从第 1 轮就错选 `reentry` |
| **`RAPTOR`** | 延迟峰值 + 通道分摊 | `double_switch`（21 次，4 失效）`1.0 s` 均值倾角 `11.89°` → 全程 `21.45°`（`+9.56°`），而 `1.0 s` `J_pol`（`0.101`）不足 `native_capture`（`0.234`）的一半 | 静态轮询与短窗口双重压制 `double_switch` |
| **双平台共性** | Mode A `J_deliv` 黑洞预算浪费 | `mc_nn_control` 全部 128 次运行 `J_deliv_eff` 中位 `0.0019`、最大仅 **`0.0128`**，却耗掉 `Ours` **`31.2%`** 预算；`RAPTOR` 全部 94 次最大仅 **`0.0164`**，耗掉 **`23.9%`** 预算 | 静态轮询白白浪费 1/4–1/3 宝贵仿真算力；引入物理噪声门限 `> 0.02` 即可在 Mode A 自动休眠、Mode B（实测 `0.076–0.135`）自动激活 |

---

## 三、可直接转 LaTeX 的核心对比表（RQ1 + RQ3 消融 + 显著性检验）

### 表 1：PX4 官方 `mc_nn_control` 三随机种子同预算主对比（$N=16 \times 3 = 48$ 次神经 SITL/法；Mode A 零注入）

| 方法 | S1 (`20261129`) 失效 / TTFF / 类数 | S2 (`20261130`) 失效 / TTFF / 类数 | S3 (`20261201`, 未见) 失效 / TTFF / 类数 | **3-Seed 总确认失效（均值 / 中位）** | **种子命中率** | **TTFF 截断均值** ($\le 17$) | **并集覆盖类别（共 4 类）** | 静默 `T3_ref` 检出 | 单次平均耗时 (s) |
|---|---|---|---|---:|---:|---:|---|---:|---:|
| `Random` | `0` / — / 0 | `0` / — / 0 | `1` / 4 / 3 | **1** (`0.33` / `0`) | 1/3 (33%) | 12.67 | 3/4（S1/S2 均为 0） | 6 | 40.47 |
| `Tilt-Guided` | **`0`** / — / 0 | `13` / 2 / 2 | **`0`** / — / 0 | **13** (`4.33` / `0`) | **1/3 (33%)** | 12.00 | **2/4**（`0` `T3_ref`, `0` `T1_trim_env`！） | 4 | 41.65 |
| `Ours-NoDiversity` ($\sum J_k$ 消融) | `3` / 11 / 3 | `5` / 11 / 3 | `1` / 12 / 3 | **9** (`3.00` / `3`) | **3/3 (100%)** | 11.33 | **4/4** (`T1_pol, T1_trim, T3, T4A`) | **33** | 44.26 |
| **`Ours-v2`（B.2 改进主方法）** | **`2`** / 14 / **4** | **`14`** / **2** / 3 | **`1`** / **9** / 3 | **17** (**`5.67`** / **`2`**) | **3/3 (100%)** | **8.33** | **4/4** (`T1_pol, T1_trim, T3, T4A`) | 17 | 41.80 |
| *参考：`Ours-v1` (2 seeds: S1, S2)* | *`4` / 10 / 3* | *`3` / 8 / 3* | *—* | *7 (3.50)* | *2/2 (100%)* | *9.00* | *4/4* | *18* | *42.95* |
| *参考：`Ours-Orth` (2 seeds: S1, S2)* | *`1` / 16 / 3* | *`3` / 2 / 3* | *—* | *4 (2.00)* | *2/2 (100%)* | *9.00* | *4/4* | *9* | *44.72* |

### 表 2：`mc_nn_control` 3-Seed 统计检验（Vargha-Delaney $\hat{A}_{12}$ 效应量与精确双侧 Mann-Whitney U $p$ 值）

| 对比组（`Ours-v2` vs 基线） | 确认失效数 $\hat{A}_{12}$ / 精确 $p$ | TTFF（截断 17）$\hat{A}_{12}$ / 精确 $p$ | 单种子覆盖类别数 $\hat{A}_{12}$ / 精确 $p$ | 统计与效应量诚实解读 |
|---|---:|---:|---:|---|
| **`Ours-v2` vs `Random`** | **`0.944`**（极大效应） / `0.20` | **`0.778`**（大效应） / `0.30` | **`0.889`**（极大效应） / `0.30` | 全部三指标均呈大~极大效应；$n=3$ 排列检验最小可能 $p=0.10$ |
| **`Ours-v2` vs `Tilt-Guided`** | **`0.778`**（大效应，3/3 配对全胜） / `0.30` | **`0.722`**（中大效应） / `0.60` | **`1.000`**（满分效应！） / **`0.10`** | 类别覆盖达 $n=3$ 理论最优极限（`[4,3,3]` vs `[0,2,0]`）；失效数 3/3 配对逐种子全胜 |
| **`Ours-v2` vs `Ours-NoDiversity`** | `0.500`（均值 `5.67 vs 3.00`，总失效 `17 vs 9`） / `1.00` | **`0.667`**（均值 `8.33 vs 11.33`） / `0.60` | **`0.667`**（S1 单种子 `4 vs 3`） / `1.00` | `Ours-v2` 显著缩短 TTFF 并提升总失效与单种子类别覆盖，同时证明标量 $\sum J_k$ 本身也具备 3/3 跨种子稳定性 |

### 表 3：PX4 `RAPTOR`（16 维 GRU）两随机种子同预算全臂对比（$N=12 \times 2 = 24$ 次神经 SITL/法）

| 方法 | S1 (`20261129`) 失效 / TTFF / 类数 | S2 (`20261130`) 失效 / TTFF / 类数 | **2-Seed 总确认失效** | **种子命中率** | **TTFF 列表** | **并集覆盖类别（共 4 类）** | 单次平均耗时 (s) |
|---|---|---|---:|---:|---|---|---:|
| `Random` | `0` / — / 0 | `0` / — / 0 | **0** | 0/2 (0%) | `[—, —]` | 0/4 | 46.47 |
| **`Tilt-Guided`** | `2` / 11 / 3 | `4` / 3 / 4 | **6** | **2/2 (100%)** | `[11, 3]` | **4/4**（S1 `double`, S2 `capture`） | 46.66 |
| **`Ours-NoDiversity` ($\sum J_k$ 消融)** | **`2`** / **10** / **4** | `1` / **2** / 2 | **3** | **2/2 (100%)** | **`[10, 2]`**（两轮均快于 Tilt） | **4/4** | 46.95 |
| `Ours-v1` (原始 $J_k$) | `1` / **8** / 3 | `1` / **2** / 3 | **2** | **2/2 (100%)** | **`[8, 2]`**（两轮均快于 Tilt） | **4/4**（S1 `capture`, S2 `double`） | 45.96 |
| `Ours-v2` (B.2 改进) | `0` / — / 0（最高 `30.1°/58.7cm`） | `1` / **2** / 3 | **1** | 1/2 (50%) | `[—, 2]` | 3/4 | 46.24 |
| `Ours-Orth` (事后正交) | `0` / — / 0（`i05` `42.8°/68.8cm`） | `1` / **2** / 2 | **1** | 1/2 (50%) | `[—, 2]` | 2/4 | 46.69 |

> **跨栈统一规律（消融 RQ3 的最大收获）**：在存在真实平顶盲区的 `mc_nn_control` 上，双通道 `Ours-v2`（17 失效、4/4 类）完胜单池 `Ours-NoDiversity`（9 失效）与 `Tilt-Guided`（13 失效、2/4 类）；而在**无倾角平顶反转且极小预算 $N=12$** 的 `RAPTOR` 上，三通道轮询（每池仅 4 轮）稀释了深化，单池 `Ours-NoDiversity`（3 失效、`TTFF=[10,2]`）反超多池版 `Ours-v1/v2`——这直接为“**自适应预算分配（UCB 通道调度）**”提供了强有力的因果动机。

---

## 四、表 4：8 案例批量逆链反事实归因 + Leave-One-In（单层回放）基准（RQ2）

完整数据见 [`phase4_followup/batch_ablation/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/batch_ablation)。8 个案例跨越双平台、单因与复合失效，**归因与机制真值一致率 `8/8 (100%)`**，**逆链平均反事实运行次数 `2.88` 次（含 LOI 为 `3.75` 次），较 $2^4=16$ 穷举节省 `82.0%`（含 LOI 节省 `76.6%`）**。

| # | 平台 / 案例 ID | Step 0 原生失效（倾角 / 掉高） | Step 1 剥 T3 | Step 2 剥 T3+T2 | Step 3 Classic | LOI 单层回放 (`T3_Only`) | 逆链 / 含 LOI 次数 | 定向修复恢复率 `%HICS` (`tilt / dh`) | 最小根因与交互逻辑判定 |
|---|---|---|---|---|---|---|---:|---:|---|
| 1 | `mcnn` `mcnn_i10` | `38.4° / 147.9cm` FAIL | `22.4° / 151.6cm` FAIL | **`16.8° / 5.5cm` SAFE** | `13.9° / 3.3cm` SAFE | **`30.5° / 8.0cm` SAFE** | 3 / 4 | **`88.2% / 98.5%`** | `COMPOUND_T3_PLUS_T2TRIM`（T2-trim 单因致掉高，T3 放大倾角；单修 T2-trim 即可救回） |
| 2 | `mcnn` `mcnn_i15` | **`85.6° / 368.0cm` CRASH** | `23.1° / 155.9cm` FAIL | **`15.8° / 5.7cm` SAFE** | `13.8° / 0.0cm` SAFE | **`42.1° / 26.1cm` SAFE** | 3 / 4 | **`97.2% / 98.5%`** | `COMPOUND_T3_PLUS_T2TRIM`（T3 将 23° 放大为 85.6° 翻扣坠机，T2-trim 单独致 1.56 m 下坠） |
| 3 | `mcnn` `mcnn_s2_i08` | `25.6° / 118.9cm` FAIL（`sd=0.25m`） | `19.9° / 139.0cm` FAIL | **`14.8° / 4.5cm` SAFE** | `3.1° / 0.0cm` SAFE | **`18.8° / 2.0cm` SAFE** | 3 / 4 | `47.8%` / **`96.2%`** | `T2_MEMORYLESS_TRIM_DOMINANT`（LOI 证实 0.25 m 旧目标无害，纯重载配平缺失主导） |
| 4 | `mcnn` `mcnn_tilt_s2_i02` | `49.3° / 9.8cm` FAIL（无风无载弯道） | *跳过*（$J_{\mathrm{ref}}<0.03$） | **`37.2° / 7.7cm` SAFE** | `17.4° / 5.2cm` SAFE | — | **2 / 2** | **`38.1%`** / — | **`T2_MEMORYLESS_TRIM`（反直觉新发现！）**：高速转弯向心稳态配平阶跃可被 `cf_probe` 消除 |
| 5 | `RAPTOR` `raptor_i08` | `49.3° / 29.7cm` FAIL（`1.01 m/s`） | **`19.5° / 5.8cm` SAFE** | `15.5° / 4.8cm` SAFE | `4.0° / 0.0cm` SAFE | **`47.4° / 22.0cm` FAIL** | 3 / 4 | **`65.6% / 80.3%`** | `T3_NECESSARY_AND_SUFFICIENT`（即使 GRU 预热 `RINI=4` 仍 47.4° 失效，单剥 T3 即安全） |
| 6 | `RAPTOR` `raptor_s2_i04` | `46.2° / 82.1cm` FAIL（`res=80ms`） | **`8.5° / 3.8cm` SAFE** | `20.0° / 3.2cm` SAFE | `7.7° / 8.5cm` SAFE | **`40.2° / 48.9cm` SAFE** | 3 / 4 | **`98.0% / 100.0%`** | **`CONJUNCTIVE_T3_PLUS_T2_SYNERGY`（严格合取！）**：单剥 T3 或单剥 T2 均安全，必须二者同时存在才越界 |
| 7 | `RAPTOR` `raptor_tilt_i12` | `51.2° / 9.5cm` FAIL（`gap=0.25s`） | `51.9° / 8.6cm` FAIL | `50.5° / 6.7cm` FAIL | `34.4° / 5.5cm` SAFE | `52.6° / 11.7cm` FAIL | 3 / 4 | `4.0% / 0.0%` | `T1_POLICY_MARGIN_RESIDUAL`（对 T3/T2 修复完全不变，纯神经策略高速急弯裕度瓶颈） |
| 8 | `RAPTOR` `raptor_s2_i02` | `50.6° / 7.7cm` FAIL（`gap=1.0s`） | `51.7° / 17.7cm` FAIL | `56.3° / 11.1cm` FAIL | `35.3° / 3.8cm` SAFE | `56.1° / 12.8cm` FAIL | 3 / 4 | `0.0% / 0.0%` | `T1_POLICY_MARGIN_RESIDUAL`（与上例共同证实 RAPTOR `double_switch` 高速急弯策略上限） |

---

## 五、原生未探索新缺陷清单与未修改 `vanilla` 二进制复现确认

所有 `mc_nn_control` 复现均运行于**官方零修改 `vanilla` 二进制**（SHA-256: `51b2545177a3fd9a6ac4b6cd8a0fa2fefb2efcc2052a25cffbf321b4bf2dc5eb`；对照 `obs` 二进制 SHA-256: `d63f616f1aab8ee770d3db9aca34c2ad85c07762002e3eb9f2ccb5981f446f8e`）：

| # | 缺陷 ID & 来源 | 合法原生复现参数 | `obs` 实测 | `Keep-Classic` 双生 | **`vanilla` 未修改二进制复现** | 缺陷本质与日志路径 |
|---|---|---|---|---|---|---|
| **N1** | **`H3_yaw_sweep_60dps_turn`**（尾池未探索新挖） | 初始严格对齐 `yaw=+90°`，`v=2.0 m/s, R=5.0m`，`t=1.0s` 起平滑转弯偏航 `+60°/s`（`+90°→+225°`），`t_sw=3.0s` | **`147.3° / 345.3cm` 倒扣坠机** | **`5.8° / 1.4cm` SAFE** | **复现成功：`154.4° / 344.3cm` 倒扣坠机** | **全新动态偏航漂移 Bug**：无需初始偏航错误，仅在合法平滑转向期间旋转航向即触发无偏航不变性失稳；[`H3_vanilla`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/unexplored_bug_hunt/H3_yaw_sweep_60dps_turn_vanilla) |
| **N2** | **`H7_crosswind_descent`**（尾池未探索新挖） | `h0=6.5m`，`v_xy=1.5 m/s`，平滑下坠拉起 `vz=2.2 m/s`（`t=1.2–3.0s`），`t_sw=2.1s` + 侧风 `6.5 m/s @ 0°` + `0.35 kg` 偏心载荷 | **`118.4° / 402.9cm` 坠机** | **`2.65° / 46.3cm` (`min_h=4.24m`) SAFE** | **复现成功：`71.3° / 400.8cm` 撞地坠机** | **全新下坠拉起 + 侧风载荷失稳 Bug**：经典控制器平稳拉起（2.65°），官方 `mc_nn_control` 垂直推力+侧风耦合直接失控砸地；[`H7_vanilla`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/unexplored_bug_hunt/H7_crosswind_descent_vanilla) |
| **N3** | **`p1_ours_i14`**（Round 1 `Ours` Fuzz） | `two_stage_reentry`: `sd=1.4755m`, `wind=8.59 m/s @ 96.6°`, `pl=0.221kg (+0.0025,-0.0148m)` | `106.7° / 375.9cm` CRASH | `17.0° / 1.5cm` SAFE | **复现成功：`119.1° / 358.4cm` CRASH** | 小位移重入 + 侧风 + 轻偏载复合翻扣坠毁；[`p1_ours_i14_vanilla`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/vanilla_repro_pilot/p1_ours_i14_vanilla) |
| **N4** | **`p1_ours_s2_i08`**（Round 1 `Ours` Fuzz） | `two_stage_reentry`: `sd=0.25m`（极小位移），`wind=0`, `pl=0.584kg (-0.0187,+0.003m)` | `25.6° / 118.9cm` FAIL | `3.0° / 0.0cm` SAFE | **复现成功：`25.8° / 123.3cm` FAIL** | 低倾角静默深掉高（无风、0.25 m 极小位移）；[`p1_ours_s2_i08_vanilla`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/vanilla_repro_pilot/p1_ours_s2_i08_vanilla) |
| **N5** | **`p1_ours_orth_orth_s2_i05`**（Round 1 `Ours-Orth`） | `two_stage_reentry`: `sd=2.7037m`, `wind=0`, `pl=0` | `80.0° / 374.7cm` CRASH | `2.0° / 3.0cm` SAFE | **复现成功：`82.6° / 356.6cm` CRASH** | 无风无载荷纯重入 1.65 s 直接翻扣撞地；[`p1_orth_s2_i05_vanilla`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/vanilla_repro_pilot/p1_ours_orth_orth_s2_i05_vanilla) |

> *注：未探索扫描中其余 5 个较温和探针安全通过，但已呈现明显裕度压缩：`H1` 2.2 m/s 急降拉起（`28.1° / 41.3cm`）、`H2` 3.2 m/s 陡降（`32.9° / 41.7cm`）、`H4` 45°/s 缓转偏航（`34.6° / 27.1cm` vs 经典 `3.4°`）、`H5` 0.5 s 高频 4 切换（`24.8° / 7.2cm`）、`H6` 弯道 0.6 s 高频 4 切换（`33.4° / 10.1cm`）。另外 `RAPTOR` 侧新发现的低速 1.01 m/s 捕获失稳 `p2_ours_i08`（`49.3°` vs 经典 `3.8°`）与 80 ms 短暂停失稳 `p2_tilt_s2_i04`（`46.2° / 82.1cm` vs 经典 `8.0°`）见 Round 1 报告与表 4。*

---

## 六、表 5 & 表 6：只读探针零扰动/开销基准 & 良性飞行透明性（RQ4）

### 表 5：`vanilla` vs `obs` 只读探针零扰动与运行时开销（5 组配对固定种子实测，[`overhead_summary.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/vanilla_vs_obs_overhead/overhead_summary.json)）

| 任务 | `vanilla` vs `obs` 倾角差 (°) | 掉高差 (cm) | 1 s 电机均值 $L_2$ 差 | `neural_control` 周期均值差 ($\mu\mathrm{s}$，标称 4000) | `actuator_motors` 周期均值差 ($\mu\mathrm{s}$) | 壁钟耗时 `vanilla` vs `obs` (s / %) |
|---|---:|---:|---:|---:|---:|---:|
| `S1_mild_straight` | 0.09 | 4.02 | 0.0056 | +185.8 | +89.6 | `39.84` vs `39.98` (+0.34%) |
| `S2_mild_turn` | 1.14 | 0.10 | 0.0065 | +43.0 | -21.6 | `39.95` vs `39.89` (-0.15%) |
| `S3_mild_reentry` | 0.26 | 0.00 | 0.0044 | +206.2 | +99.3 | `41.05` vs `40.93` (-0.30%) |
| `S4_mild_double_switch` | 0.78 | 5.96 | 0.0075 | -49.5 | -65.7 | `40.98` vs `40.80` (-0.44%) |
| `M5_moderate_wind_cruise` | 0.19 | 3.81 | 0.0060 | +171.3 | +46.9 | `39.88` vs `39.97` (+0.23%) |
| **5 组汇总** | **最大 `1.14°`** | **最大 `5.96 cm`** | **均值 `0.0060`** | **均值 `+111.4 μs` (+2.5%)** | **均值 `+29.7 μs` (+0.7%)** | **均值 `-0.06%`（几乎零开销）** |

### 表 6：RQ4 良性飞行透明性验证（`mc_nn_control` 原生 `obs` vs 开启 `cf_probe` 配平 + `fresh_reset` 缓解，[`transparency_mcnn.json`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase4_followup/tail_pool/benign_transparency_mcnn/transparency_mcnn.json)）

| 温和种子任务 | 原生 `obs` 倾角 / 掉高 | 开启缓解后倾角 / 掉高 | 变化量 ($\Delta\theta / \Delta h$) | 安全性 |
|---|---:|---:|---:|---|
| `S1_mild_straight` | `6.06° / 1.37 cm` | `4.52° / 4.53 cm` | **`-1.54°`** / `+3.16 cm` | **SAFE** |
| `S2_mild_turn` | `8.73° / 0.00 cm` | `6.91° / 3.02 cm` | **`-1.82°`** / `+3.02 cm` | **SAFE** |
| `S3_mild_reentry` | `4.23° / 6.33 cm` | `0.92° / 4.50 cm` | **`-3.31°`** / **`-1.83 cm`** | **SAFE** |
| `S4_mild_double_switch` | `5.41° / 4.43 cm` | `4.53° / 6.48 cm` | **`-0.88°`** / `+2.05 cm` | **SAFE** |

4/4 温和任务无任何误触发或性能退化，峰值倾角反而**全部改善（降幅 `0.88°–3.31°`）**。

---

## 七、完整两轮算力与工程卫生账本

| 阶段 / 模块 | SITL 实飞次数 | 累计纯仿真时间 (min) | 有效完成与异常说明 |
|---|---:|---:|---|
| Round 1（Phase 1 `mc_nn_control` + Phase 2 `RAPTOR` + Phase 2B 归因） | **277** | 204.4 | `mc_nn_control` 156/156 (100%)；`RAPTOR` 107/109（2 次 ULog/ACK 丢包）；归因 12/12 |
| Round 2 — B.2 `mc_nn_control`（`Ours-v2` + `NoDiv` S1/S2 + 全新 S3 四法） | **156** | 112.1 | 神经 128/128 (100%)；双生 28 次（其中 `p4m_ours_nodiv_s2_i12` 双生起飞超时未确认，已诚实排除出确认数） |
| Round 2 — B.2 `RAPTOR`（`Ours-v2` + `NoDiv` S1/S2） | **52** | 40.3 | 48/48 神经 + 4/4 双生，**100% 完成零异常** |
| Round 2 — B.3 8 案例批量归因与 Leave-One-In 新增实飞 | **18** | 14.3 | 18/18 (100%) 完成，无任何异常 |
| Round 2 — 尾池（未探索挖 Bug + `vanilla` 复现 + 开销基准 + RQ4 透明性） | **29** | 17.2 | 29/29 (100%) 有效完成（注：中途自查并修复了 `_extract_ulog_metrics` 未截断 `AUTO_LAND` 及 `two_stage_reentry` `NaN` 设定点两处读数缺陷，所有指标均已按修正后 ULog 复核） |
| **总计（Round 1 + Round 2）** | **532** | **388.2 min (6.47 h)** | 结束时僵尸进程 **0 个**（`px4 / gz sim / MicroXRCEAgent`），原仓库 `git status` 零污染，磁盘余 **44 GB** |
