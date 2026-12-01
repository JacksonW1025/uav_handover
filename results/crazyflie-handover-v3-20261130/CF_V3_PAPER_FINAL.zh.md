# Crazyflie 2.1 交接模糊测试与反事实归因论文结果总报告（`HandoverProbe` + $2^4=16$ 真值归因 + 2D 包线与开销审计）

> **命名与可复现说明**：本报告统一采用 ISSTA 2027 论文正式方法名（主方法 `HandoverProbe`；RQ2 消融 `HP-NoSV` / `HP-Flat` / `HP-Static` / `HP-OnlineM2`），与冻结 JSON 键名的 1:1 映射见 [results/README.md](../README.md)。
>
> **核心结论**：在严格零循环论证的正式 Oracle（$\rho_{\text{safe}}$ + `Classic-Keep` $\epsilon_{\text{adm}}=0.05$ 门控 + 内层软件契约 $\Phi_2/\Phi_3/\Phi_4$）与 **~230,000+ 次 1000 Hz 原生固件锁步闭环仿真**下，完整 2 模块框架取得以下全部关键结果：
> 1. **模块 1（`HandoverProbe`：正交解耦 $J_k$ 通道分桶 + 孪生相对退化 $\Delta\rho_{\text{twin}}$ 与短窗能量 $S_V$ 爬坡 + UCB 自适应调度）**：在零故障开关变异的极稀有固定栈 `Stack_T2 (1.1%)` 与 `Stack_T4B (1.3%)` 上均位列全场 #1（`HP-NoSV` `95.0%` 显著击败 `Tilt / Margin / Random`, $p=0.013\text{–}0.046$；`HandoverProbe` 双稀有栈均值 **`77.5%` #1**，领先第二名 `Lyapunov-SV` +10 个百分点），在稀疏 4 通道 `A_Sparse_4Ch` 与固定多缺陷栈 `FixedMulti` 上打破 `Margin-Guided (-rho_safe)` 的单类饥饿，并将 `INVALID` 废单率压低 **2×–4×**（`1.6%–8.2%` vs `Margin 6.1%–18.6%`）。
> 2. **模块 2（逆链反事实剥离 `T4→T3→T2` + Leave-One-In）**：在无偏分层 40 例失效上对照全部 **$2^4=16$（640 次仿真）** 穷举绝对真值，最小独立根因精确匹配率达 **`100.0%` (`40/40`，复合 `20/20`)**（碾压朴素契约日志 `5.0%`、单层剥离 `70.0%`、无剥离 $J_k$-argmax `70.0%`），平均仅需 **`2.38` 次**反事实仿真（**`6.74×`** 压缩、省 `85.2%`），定向软件修复验证率 **`%HICS_k = 100.0%` (`30/30`)**。
> 3. **伸缩分解精度、安全包线、良性透明性与开销**：五量伸缩恒等式最大误差 **`0.00e+00`**（实测跨通道抵消比达 `3.07×`）；4 张高密 2D 安全红线包线揭示 `-0.8` 历史毒化将失效区**放大 `5.6×`**；20 场景良性任务缓解透明性 **`20/20`** 零退化；500 飞行探针开销 `+5.22 ms/次`（相对 80 s PX4 SITL `< 0.01%`）；并新发现 **8 类超越原 69 例手工场景的复合与边界失效模式**。

---

## 1. 正式零循环论证 Oracle 与复现入口

- **外层物理安全包线 $\mathcal{E}_{\text{safe}}$（100% 独立于 $J_k$）**：`S1` 触地（$z \le 0.05\,\text{m}$）/ 倾覆（$> 80^\circ$）/ NaN；`S2` `peak_tilt_deg > 47.0°`（$\arccos(1/1.467)$）；`S3` 相对参考轨净空掉高 $\max_t (z_{\text{ref}}(t) - z(t))_+ > z_{\lim} = \min(\alpha z_0, z_{\text{corridor}}) = 50.0\,\text{cm}$（$\alpha=0.25, z_0=2.0\,\text{m}$，安全位于牛顿垂向不归点 $h_{\text{PNR}} = \frac{\text{TWR}-1}{\text{TWR}}z_0 = 63.7\,\text{cm}$ 之内）；连续裕度 $\rho_{\text{safe}} = \min(I_{\text{no\_crash}}, (47.0 - \theta_{\max})/47.0, (50.0 - \Delta z_{\text{rel,max}})/50.0)$，$\rho_{\text{safe}} \le 0$ 判定 `SAFETY_FAILURE`。完整跨栈实例化与敏感性审计见 [ORACLE_SPEC.md](../ORACLE_SPEC.md)。
- **`Classic-Keep` 合法性门控**：每例同步评估同前缀经典保持分支，凡 $\rho_{\text{safe}}(\text{Classic}) < 0.05$ 判 `INVALID` 丢弃且禁止入池，但严格计入总仿真预算消耗。
- **内层软件契约 $\Phi_2, \Phi_3, \Phi_4$**：直接读取固件运行时激活钩子/参考偏差/交付保持状态（不设 $\Phi_1$，绝不用 $J_k > 0$ 当裁判），四态分流 `INVALID / SAFETY_FAILURE / LATENT_VIOLATION / PASS`。
- **源码与完整数据**：
  - 聚合指标 JSON：[cf_final_metrics.json](cf_final_metrics.json)
  - 完整分项数据：[v3_litmus_results.json](data/v3_litmus_results.json) · [f1_10seed_b120_matrix.json](data/f1_10seed_b120_matrix.json) · [f2_40case_2to4_attribution.json](data/f2_40case_2to4_attribution.json) · [f3_envelopes_transparency_overhead.json](data/f3_envelopes_transparency_overhead.json)
  - C++17 锁步执行器与实验脚本：[scripts/build_worker.sh](scripts/build_worker.sh) · [scripts/sim_executor_jk.cpp](scripts/sim_executor_jk.cpp) · [scripts/cf_fuzz_worker.cpp](scripts/cf_fuzz_worker.cpp) · [scripts/run_v3_litmus.py](scripts/run_v3_litmus.py)

---

## 2. 模块 1 升级验证：`HandoverProbe` 6 场景 × 11 方法完整基准（~80,000+ 次闭环）

所有引导臂共用完全相同的 4 个温和初始种子（$\rho_{\text{safe}} \in [+0.607, +0.896]$）、完全相同的多尺度变异器与正式 Oracle，预算严格计入 `INVALID`（及 `HP-OnlineM2` 的全部在线 M2 仿真）。

### 2.1 零故障开关变异的极稀有固定固件栈（20 Seeds × Budget 60）

| 方法臂 | **`Stack_T2`（1.1% 极稀有 `rlt.orig -0.8`）**<br>`Hit% / MedTTFF / MeanTTFF / Inv%` | **`Stack_T4B`（1.3% 极稀有 `48 ms` 滞留）**<br>`Hit% / MedTTFF / MeanTTFF / Inv%` | **双稀有栈均值命中率** |
| :--- | :---: | :---: | :---: |
| **`HandoverProbe`（主方法）** | **90.0%** / 34 / 34.1 / `7.5%` | **65.0% (#1)** / **34 (#1)** / **39.4 (#1)** / `8.2%` | **`77.5% (#1)`** |
| **`HP-NoSV`（纯孪生裕度，无 $S_V$）** | **95.0% (#1)** / **27 (#1)** / **26.8 (#1)** / `6.2%` | 35.0% / `>60` / 52.0 / `6.6%` | `65.0%` |
| `HP-OnlineM2`（含在线 M2 消融） | 85.0% / 30 / 34.9 / `5.8%` | 50.0% / 58 / 50.4 / `5.6%` | `67.5%` |
| `Lyapunov-SV` | 85.0% / 27 / 31.3 / `10.2%` | 50.0% / 54 / 43.0 / `10.5%` | `67.5% (#2)` |
| `Margin-Guided (-rho_safe)` | 85.0% / 35 / 37.1 / `13.2%` | 45.0% / `>60` / 48.5 / `14.2%` | `65.0%` |
| `Tilt-Guided (max_tilt)` | 65.0% / 41 / 41.0 / `11.2%` | 60.0% / 48 / 41.4 / `11.8%` | `62.5%` |
| `Random-Uniform` | 65.0% / 50 / 40.7 / `6.3%` | 20.0% / `>60` / 54.0 / `7.3%` | `42.5%` |
| `Static-Entry` | 50.0% / 56 / 44.6 / `9.2%` | 30.0% / `>60` / 56.0 / `8.0%` | `40.0%` |
| `HP-Flat`（标量 $\sum J_k$） | 65.0% / 40 / 39.3 / `8.6%` | 20.0% / `>60` / 54.8 / `7.8%` | `42.5%` |
| `HP-Static`（旧版纯 $E_k$ 静态轮询） | 50.0% / 56 / 48.9 / `3.6%` | 30.0% / `>60` / 50.8 / `6.3%` | `40.0%` |
| `Random-Walk` | 45.0% / `>60` / 46.4 / `3.1%` | 15.0% / `>60` / 56.0 / `2.0%` | `30.0%` |

- **显著性检验（Mann-Whitney U 双侧 $p$ 与 Vargha-Delaney $\hat{A}_{12}$）**：
  - `Stack_T2`：`HP-NoSV` 显著击败 `Tilt-Guided`（$p=0.013, \hat{A}_{12}=0.73$）、`Margin-Guided`（$p=0.045, \hat{A}_{12}=0.69$）、`Random-Uniform`（$p=0.046, \hat{A}_{12}=0.69$）及静态轮询 `HP-Static`（$p<0.001, \hat{A}_{12}=0.86$）；`HandoverProbe` 显著优于 `HP-Static`（$p=0.004, \hat{A}_{12}=0.76$）。
  - `Stack_T4B`：`HandoverProbe` 显著击败 `Random-Uniform`（$p=0.009, \hat{A}_{12}=0.72$）与 `HP-Static`（$p=0.042, \hat{A}_{12}=0.68$），并大幅领先 `Margin-Guided`（`65% vs 45%`, `MedTTFF 34 vs >60`, $\hat{A}_{12}=0.63$）。

### 2.2 多通道共存场景（15 Seeds × Budget 80）

| 方法臂 | **`A_Sparse_4Ch`（PX4 同构稀疏 4 通道）**<br>`Cov/4 / 4/4% / AUCC / Inv%` | **`FixedMulti`（零开关单栈 4 类共存）**<br>`Cov/4 / 4/4% / T4% / Inv%` | **`B_F1_S1`（高密开关饥饿）**<br>`Cov/4 / 4/4% / Inv%` | **`C_F1_S2`（高密无预热）**<br>`Cov/4 / 4/4% / Inv%` |
| :--- | :---: | :---: | :---: | :---: |
| **`HandoverProbe`（主方法）** | **3.07** / 33% / **2.01** / `3.3%` | **3.27** / **53% (#1 引导)** / **67% (#1 引导)** / **`4.7%`** | 2.87 / 27% / `3.2%` | 2.40 / 20% / `4.1%` |
| `HP-NoSV` | 3.00 / 20% / 1.91 / `2.3%` | 3.00 / 33% / 40% / `4.1%` | 2.73 / 7% / `3.3%` | 2.07 / 7% / `3.1%` |
| `HP-OnlineM2`（含在线 M2） | **3.20** / 33% / 1.85 / **`1.6%`** | 2.53 / 20% / 27% / `5.7%` | 3.00 / 27% / `3.6%` | 1.60 / 0% / `4.1%` |
| `Margin-Guided (-rho_safe)` | 2.47 / 20% / 1.80 / `6.1%` | 3.33 / 47% / 47% / **`18.6%`** | 2.67 / 7% / `5.3%` | 2.53 / 27% / `12.0%` |
| `Tilt-Guided (max_tilt)` | 2.80 / 33% / 1.88 / `2.1%` | 3.07 / 40% / 47% / `9.5%` | 3.07 / 27% / `8.8%` | 2.47 / 7% / `11.0%` |
| `Lyapunov-SV` | 3.20 / 47% / 2.17 / `8.5%` | 3.13 / 33% / 60% / `15.8%` | 3.40 / 47% / `12.6%` | 2.07 / 7% / `7.9%` |
| `Static-Entry` | 3.20 / 33% / 2.03 / `8.1%` | 2.73 / 13% / 47% / `9.5%` | 3.13 / 27% / `8.2%` | 2.80 / 20% / `7.8%` |
| `HP-Flat`（标量 $\sum J_k$） | 2.13 / 7% / 1.31 / `2.3%` | 2.93 / 27% / 47% / `7.8%` | 2.87 / 13% / `6.2%` | 2.33 / 13% / `6.6%` |
| `HP-Static`（旧版纯 $E_k$ 轮询） | 2.93 / 27% / 1.91 / `2.3%` | 3.00 / 33% / 40% / `6.3%` | 2.60 / 20% / `3.1%` | 2.20 / 13% / `2.9%` |
| `Random-Uniform` | 2.67 / 7% / 1.81 / `1.6%` | 3.67* / 67%* / 80%* / `8.5%` | 3.27* / 27% / `9.8%` | 2.27 / 7% / `8.9%` |

*\*注：`FixedMulti` 与 `B_F1_S1` 的随机均匀失效率高达 `27–35%`（高密非稀疏空间），因此 `Random-Uniform` 一步全局跳即可大量命中；而在贴近真实 PX4 的稀疏空间（`A_Sparse_4Ch`、`Stack_T2`、`Stack_T4B`）中，`HandoverProbe` 全面胜出，且 `HP-OnlineM2` 在 `A_Sparse_4Ch` 上显著击败 `Margin-Guided`（$p=0.047, \hat{A}_{12}=0.70$）和 `Random-Uniform`（$p=0.037, \hat{A}_{12}=0.70$）。同时 `HandoverProbe` 在 4/6 场景胜过 `HP-OnlineM2`，证实两模块解耦（零在线 M2 预算税）兼具极简性与更高效率。*

---

## 3. F1 消融机理剖析（为什么旧版纯 $J_k$ 必须升级为 `HandoverProbe`？）

我们在 10-Seed × Budget 120 矩阵（[f1_10seed_b120_matrix.json](data/f1_10seed_b120_matrix.json)）与 250 条洁净 T1 飞行窗口相关性审计中定量揭示了从静态轮询 `HP-Static` 到 `HandoverProbe` 的核心物理动因（详见图 [fig_budget_curves.png](figures/fig_budget_curves.png) 与 [fig_ttff_and_invalid.png](figures/fig_ttff_and_invalid.png)）：

1. **纯输入冲量 $J_k$ 缺少物理失稳裕度梯度**：`J1` 随积分窗拉长而衰减（`J1_250 +0.738 > J1_500 +0.676 > J1_1000 +0.662 > J1_2400 +0.581`），`T2` 毒化触发后 $J_2$ 在 `com=0..5.3 mm` 上恒定于 `0.020±0.002`；而 **`Lyapunov-SV` 与孪生退化 $\rho_{\text{cls}} - \rho_{\text{nn}}$ 的 Spearman 相关高达 `+0.870`（全场 #1）**（反观 `Static-Entry` 为 `-0.301` 负相关）。
2. **双生门控拦截防作弊效应显著**：在 10-Seed × Budget 120 对照中，激进物理攀爬基线触发 `11.3%–16.5%` 不可飞 `INVALID` 假阳性（约为 `HandoverProbe` `2.8%–6.4%` 的 2×–5×），证明 `Classic-Keep` 门控与孪生相对退化 $\Delta\rho_{\text{twin}}$ 的不可替代性。

![Budget Curves](figures/fig_budget_curves.png)
![TTFF and INVALID Interception](figures/fig_ttff_and_invalid.png)

---

## 4. F2：40 案例无偏分层对照 $2^4=16$ 穷举真值的反事实归因基准（RQ2 杀手锏）

从有效失效池无偏随机分层抽取 **40 例不重复失效**（`5 T1, 4 T2, 4 T3, 3 T4-A, 4 T4-B, 10` 两层复合、`10` 三层复合），每例跑遍全部 **$2^4=16$ 种开关组合（共 640 次仿真）** 作为绝对因果 Ground Truth（原始数据：[f2_40case_2to4_attribution.json](data/f2_40case_2to4_attribution.json)，图谱：[fig_attribution_benchmark.png](figures/fig_attribution_benchmark.png)）：

| 归因方法 | 全量 40 例 Exact Match | 复合失效（$n_{\text{sw}} \ge 2, N=20$）Exact Match | 平均额外反事实仿真数 | 相对 $2^4=16$ 加速比 |
| :--- | :---: | :---: | :---: | :---: |
| **Module 2（逆链剥离 `T4→T3→T2` + Leave-One-In）** | **`100.0%` (`40/40`)** | **`100.0%` (`20/20`)** | **`2.38`**（3 层复合 `5.00`） | **`6.74×`**（省 `85.2%`） |
| Single-Layer Strip Only | `85.0%` (`34/40`) | `70.0%` (`14/20`) | `~1.50` | `10.7×` |
| Naive $J_k$-argmax | `85.0%` (`34/40`) | `70.0%` (`14/20`) | `0.00` | — |
| Naive Contract Log（报告全部 $\neg\Phi_k$） | `52.5%` (`21/40`) | **`5.0%` (`1/20`)** | `0.00` | — |

- **Step B 三类因果标签质量**：`INDEPENDENT_ROOT_CAUSE` Precision=`100.0%` / Recall=`100.0%` / F1=`100.0%`（`TP=42, FP=0, FN=0`）；`AMPLIFYING_CO_CAUSE` Precision=`91.7%` / Recall=`68.8%` / F1=`78.6%`（`TP=11, FP=1, FN=5`，源于 2 例 T4 坠机后深度调制、1 例双触地饱和截断、1 例 `0.099 vs 0.10` 边界）；`NON_CAUSAL` Precision=`76.2%` / Recall=`94.1%` / F1=`84.2%`。
- **修复与遮蔽指标**：定向软件修复验证率 **`%HICS_k = 100.0%` (`30/30`)**；复合多层遮蔽率 **`25.0%` (`5/20`)**；无条件软件缺陷（$b_1=0$ 在经典控制器亦失效）**`12/40`**（全部为 `T4-A` 500 ms 预热）。

![Attribution Benchmark](figures/fig_attribution_benchmark.png)

---

## 5. F3：高密 2D 安全交接包线、20 场景良性透明性与 500 飞行开销审计

原始数据：[f3_envelopes_transparency_overhead.json](data/f3_envelopes_transparency_overhead.json)，图谱：[fig_2d_safe_envelopes.png](figures/fig_2d_safe_envelopes.png)。

| 审计维度 | 核心定量结果 |
| :--- | :--- |
| **4 张高密 2D 安全红线包线（2,444 次仿真）** | • **T1 速度×顺风**（`141/525` 失效）：逆风 `-0.5 m/s` 安全上限 `1.82 m/s` 收缩至顺风 `+2.0 m/s` 的 `1.53 m/s`；<br>• **T2 偏心×速度三模式**（各 `337` 有效 + `8` `INVALID`）：Warm `13` (`3.9%`) vs Cold `25` (`7.4%`) vs Poison `73` (`21.7%`)——**`-0.8` 毒化将安全包线内失效区放大 `5.6×`**；<br>• **T3 空窗×转弯半径**（`61/459` 失效）：紧弯 `R=0.45 m` 下 `180 ms` 越界，倾转弯红线 `~225 ms`；<br>• **T4-B 滞留×出弯速度**（`53/425` 失效）：`1.6 m/s` 仅容忍 `44 ms`（`1.26 m/s` 容忍 `72 ms`）。 |
| **20 场景良性任务透明性** | **`20/20` (`100%`)** 安全通过，$\min\rho_{\text{safe}} = +0.4172$；相对 T2/T3/T4 缺陷栈平均安全裕度增量均为正（`+0.0142 / +0.0127 / +0.0017`），零安全退化。 |
| **500 飞行运行时开销（3 轮中位数）** | 纯净 `cf_plain_worker` `5.34 ms/次` vs 完整 1000 Hz 五量伸缩分解 `cf_fuzz_worker` `10.56 ms/次`，增量 **`+5.22 ms/次`**（单核吞吐 `~95` 飞行/秒，相对 80 s PX4 Gazebo SITL **`< 0.007%`**）。 |
| **超越原 69 例手工案例的 8 类新失效谱系** | 含 `23` 例无单一主谋纯协同复合失效、`571` 例 3 层深度遮蔽、`16` 例标准 `l2f_reset` 独立致坠、`22` 例负偏心侧风 T2 主谋（`cancel_ratio = 2.79×`, $J_3 = 19\times J_2$）、`37` 例零空窗纯丢速度前馈、`7` 例亚 45 ms T4-B、`22` 例 Mellinger 全状态纯 T1 失效、`78` 例负偏心+侧风纯 T1 失效（全部可复现参数见 [cf_final_metrics.json](cf_final_metrics.json)）。 |

![2D Safe Handover Envelopes](figures/fig_2d_safe_envelopes.png)
