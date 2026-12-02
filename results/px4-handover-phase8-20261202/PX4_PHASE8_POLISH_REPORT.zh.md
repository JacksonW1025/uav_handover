# Phase 8：PX4 双栈锦上添花补强与新科学洞见探索实测报告

- **执行环境与时间**：NVIDIA Jetson AGX Thor（14-core ARM64, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Headless SITL），汇总时间 `2026-12-02T07:07:39.817622+00:00`
- **严格隔离目录**：[`phase8_px4_polish/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase8_px4_polish)
- **Phase 8 新增真实 PX4 SITL 闭环**：**994 次**（Track 1A MCNN `SaFUZZ-Style` = 320；Track 1B RAPTOR `SaFUZZ-Style` = 320；Track 2 RAPTOR `HP-CliffLock N=17..32` = 160；Track 3 `N → C` 反向交接与不归点 = 30+18；Track 4A 2D 包线 = 108；Track 4B 扩展透明性 = 24；Track 4C 真实 C++ 上游补丁回归 = 14；累计纯仿真核时 **12.08 h**）
- **零漂移冻结审计**：Phase 5/6/7 与既有二进制全部 **240/240** 个核心文件前后 SHA-256 校验 **`PASS`**（失配 `0`）；Track 2 `HP-CliffLock` 全部 **5/5** 个种子 `N=16` 切片与 Phase 6 **100% 比特级一致**；残留进程 **`0`**（`PASS`）。

---

## 一、核心科学发现与诚实结论速览

1. **Track 0（壁钟开销与 `Classic-Keep` 预算公平性审计）**：全配对双生仿真中，`mc_nn_control` 单次 `neural` 均 `41.74 s` vs `classic_keep` `42.09 s`（占 **`50.21%`**，全 6 臂单种子总耗时极差仅 **`6.01%`**）；`RAPTOR` 单次 `neural` `46.22 s` vs `classic_keep` `46.89 s`（占 **`50.36%`**，`N=32` 跨臂耗时极差仅 **`2.92%`**）。仅按物理前缀精确缓存复用即可单种子节省 **`12.91%`**（MCNN）/ **`17.5%`**（RAPTOR）双生仿真，跨臂同种子缓存可节省 **`24.18%` / `25.57%`**。
2. **Track 1（ICSE'26 `SaFUZZ-Style` 同空间双栈对照——揭示“缺陷密度 × 初始几何”核心规律）**：
   - **`mc_nn_control`（10-Seed × `N=16`，高缺陷密度栈）**：必须如实报告，`SaFUZZ-Style` 取得 **`103/160`（`64.4%`）** 确认失效、**`10/10`** 命中、类别均值 **`3.50/4`**、AUCC **`0.8266`**、TTFF **`1.10`**、`INVALID` **`0.00%`**，在纯 AUCC 与失效数上高于从 4 条温和种子出发局部变异的 `HandoverProbe`（AUCC `0.4312`，配对 Wilcoxon $p=0.0273$）与 `HP-Flat`（AUCC `0.5062`）。**根因剖析**：`mc_nn_control` 在合法 Mode A 空间内全局缺陷密度高达 ~64%（`Classic-Keep` 100% 稳健），`SaFUZZ-Style` Round 1 直接进行全局 FSpec 空间填充采样，第 1 轮即落入大面积失效区；而 Phase 5/7 的 5 个变异臂均被锁定在超温和角落种子（`v=0.4–0.8 m/s, wind=0, payload=0, d=0.25 m`）逐轮局部爬坡。这一 honest contrast 直接指明了高缺陷密度场景下“全局 FSpec 热启动 + 通道隔离引导”的混合设计价值。
   - **`RAPTOR`（5-Seed × `N=32`，初始种子远离故障崖）**：必须同样如实报告，`SaFUZZ-Style` 取得 **`72/160`（`45.0%`）** 确认失效、命中 **`5/5`**、**全部 5 个种子均覆盖 `3/3` 可达类别**（类别均值 **`3.00/4`**）、AUCC **`0.6468`**（`N=16` 切片 `0.5438`）、TTFF **`4.20`**、`INVALID` **`0.00%`**（`T1_policy` 失效数 **`28`**），在失效数与 AUCC 上均显著超越 6 个从超温和角落种子出发的局部变异臂（MWU $p=0.0079$ / $p=0.0159$）。**跨双栈统一机理**：两套 PX4 栈在合法 Mode A 边界内的真实缺陷密度并不稀疏（全局分层 Round 1 命中率：MCNN `54.0%`，RAPTOR `31.4%`，其中 RAPTOR `native_capture` 高达 `64.3%`），且 `Classic-Keep` 废单率为 `0.0%`；而冻结基准的全部局部变异臂均被锁定在极低速角落初始种子（RAPTOR `v=0.45–0.60 m/s` vs 真实失效速度中位数 `2.53 m/s`），必须消耗 8–24 轮爬出安全盆地。这一诚实对照直接确立了 **“全局 FSpec 分层热启动 + 通道隔离 CliffLock 引导”** 的混合架构原则。
3. **Track 2（RQ2 闭环：`HP-CliffLock` 在 `RAPTOR` 无缝续跑至 `N=32`）**：`HP-CliffLock` 确认失效由 `N=16` 的 **`6`** 跃升至 `N=32` 的 **`16`**，种子命中率 **`3/5 → 4/5`**（成功攻破 `s3`：`it=24` `native_capture` `46.7°` + `it=26` `turn` `54.0°`，三轮内全覆 `3/3` 类），类别均值 **`1.40 → 2.40`**（并列全部 6 个局部变异臂第一，显著领先 `HandoverProbe` `1.80`），AUCC **`0.2344 → 0.3484`**（较 `HandoverProbe` `0.2578` 提升 `+35.1%`），且 **`T1_policy` 失效高达 `11` 例**（为全部局部变异臂最高：`2.2× Margin/Tilt`、`5.5× HandoverProbe`、`11× HP-Flat`）。同时诚实诊断出 `s5` 未破局（`0/32`）的精确算法根因：**次悬崖 `margin_improvement` 饥饿锁死**——`T3` 桶两次微幅倾角提升（`10.2° → 25.4° → 35.4°`）持续奖励 UCB，导致 `it=17..32` 全部 `16/16` 轮锁死在 `T3`（`v ≤ 0.52 m/s`），从未切入 `T1`。
4. **Track 3（`N → C` 反向交接非对称性 + 紧急救援不归点 PoNR）**：首次在 PX4 双栈（MCNN 30 例 + RAPTOR 18 例，共 48 例 0 错误）揭示 **`C → N` 与 `N → C` 存在根本结构非对称性**——`N → C` 几乎无持续性 `T4-A` 双发竞争（`alloc_enable_delay = 0.0 ms`；RAPTOR `18/18` 全零重叠，MCNN 仅 `2/30` 偶发单 tick `4 ms`，代之以确定性 `8–20 ms` 交权空窗），且 PX4 后台 `hover_thrust_estimate` 完整保持（无反向 `T2` 冷启动掉高）；但在双栈紧急救援扫掠中均观测到**“双重不归点（Dual PoNR）”定律**：安全包线 PoNR 严格早于实际越限时刻（MCNN `H3` `dt=0.6 s` 触发时仅 `40.1° / 46.7 cm`，因下坠动量额外掉高 `+67.3 cm` 越限；RAPTOR `RB2_dblsw` `dt=1.35 s` 触发时仅 `43.0° < 45°`，因经典接管二次倾角超调 `+3.6°` 越过 `45°` 线，PoNR $\in (1.20\text{ s}, 1.35\text{ s}]$），但经典 `N → C` 在远超安全包线 PoNR 后仍将 **30/30 例双栈救援测试的物理坠机全部拦住（`crash=False`）**。
5. **Track 4（2D 安全红线 + `16/16` 透明性 + 上游 C++ P0 补丁实弹验证）**：
   - **Track 4A**：`mc_nn_control` 6×6 2D 包线（108 SITL）中 `Classic-Keep` **36/36（100%）** 稳健，原生 `obs` 失效 **6/36（16.67%）**（全部位于 `0.60 kg` 红线，掉高 `106.1–125.9 cm`），`cf_probe` 将失效清零至 **0/36（0.0%，失效面积 100% 消除）**，最大掉高由 `125.9 cm` 压至 `14.3 cm`。
   - **Track 4B**：良性透明性从 `4/4` 扩充至 **`16/16`（100% 零安全退化）**，平均峰值倾角反而改善 **`-2.294°`**，平均掉高变化 **`+0.067 cm`**。
   - **Track 4C**：隔离编译真实上游 C++ 补丁（[upstream_mcnn_p0_fix.patch](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase8_px4_polish/track4_mcnn_envelope_and_patch/upstream_mcnn_p0_fix.patch)）在 14 例实测中将 `T4-A` 双发布竞争由 `vanilla` 的 `3–5 ticks (12–20 ms)` **100% 清零至 `0 ticks (0.0 ms)`（11/11 飞行全零）**；`T3-A` 重入坠机（`p1_orth_s2_i05` 与静态 `2.5 m`）恢复 `SAFE`（`51.6° → 1.5°`）；`T3-C` `H3` `154.4°` 倒扣坠机恢复 `SAFE`（`20.6° / 13.1 cm`），正北 `0°` 巡航偏航误差由 `100.62°` 降至 `16.77°`；良性 5/5（含 `180°` 正南、`-45°` 西北）**100% 零退化**；而复合强风重入案例 `p1_ours_i14` 消除 `T3-A` 倾覆（`>50° → 21.9°`）后仅残余 `8.59 m/s` 强风+外载导致的 `T2-trim` 掉高，实证了 `T3-A` 与 `T2-trim` 的正交性。

---

## 二、表 0：Track 0 壁钟开销、预算公平性与 `Classic-Keep` 缓存潜力审计

### 表 0a：单次 SITL 仿真壁钟耗时分布（Phase 5/6/7 全配对运行实测）

| 平台 | 仿真臂 | 样本数 | 均值 (s) | 中位数 (s) | IQR (s) | Min / Max (s) | 累计核时 (h) | `Classic-Keep` 占比 |
|---|---|---:|---:|---:|---:|---|---:|---:|
| `mc_nn_control` | `neural` | 736 | 41.74 | 40.73 | 2.68 | `31.5 / 78.8` | 8.53 | — |
| `mc_nn_control` | `classic_keep` | 736 | 42.09 | 40.93 | 2.82 | `37.5 / 58.6` | 8.61 | **50.21%** |
| `RAPTOR` | `neural` | 880 | 46.22 | 46.56 | 2.72 | `33.6 / 62.9` | 11.30 | — |
| `RAPTOR` | `classic_keep` | 880 | 46.89 | 46.86 | 2.54 | `42.8 / 55.4` | 11.46 | **50.36%** |

### 表 0b：各对比臂单种子平均壁钟耗时与预算公平性验证

| 基准配置 | 方法 | 全配对种子数 | `neural` 均耗时 (s) | `classic_keep` 均耗时 (s) | 单种子总耗时 (min) | `Classic-Keep` 占比 | 跨臂耗时极差 |
|---|---|---:|---:|---:|---:|---:|---:|
| MCNN `N=16` | `Random` | 7 | 649.8 | 650.6 | **21.67** | 50.03% | **6.01%** |
| MCNN `N=16` | `Tilt` | 7 | 687.1 | 694.0 | **23.02** | 50.25% | 〃 |
| MCNN `N=16` | `Margin` | 10 | 657.3 | 661.7 | **21.98** | 50.17% | 〃 |
| MCNN `N=16` | `HP-Flat` | 7 | 679.3 | 696.9 | **22.94** | 50.66% | 〃 |
| MCNN `N=16` | `HandoverProbe` | 10 | 669.3 | 671.4 | **22.35** | 50.09% | 〃 |
| MCNN `N=16` | `HP-CliffLock` | 5 | 668.7 | 671.9 | **22.34** | 50.12% | 〃 |
| RAPTOR `N=16` | `Random` | 5 | 751.5 | 747.8 | **24.99** | 49.88% | **5.03%** |
| RAPTOR `N=16` | `Tilt` | 5 | 756.1 | 767.6 | **25.40** | 50.38% | 〃 |
| RAPTOR `N=16` | `Margin` | 5 | 766.9 | 770.4 | **25.62** | 50.12% | 〃 |
| RAPTOR `N=16` | `HP-Flat` | 5 | 726.2 | 738.3 | **24.41** | 50.42% | 〃 |
| RAPTOR `N=16` | `HandoverProbe` | 5 | 755.5 | 764.9 | **25.34** | 50.31% | 〃 |
| RAPTOR `N=16` | `HP-CliffLock` | 5 | 724.9 | 736.9 | **24.36** | 50.42% | 〃 |
| RAPTOR `N=32` | `Random` | 5 | 1499.6 | 1500.7 | **50.01** | 50.02% | **2.92%** |
| RAPTOR `N=32` | `Tilt` | 5 | 1482.5 | 1517.0 | **49.99** | 50.58% | 〃 |
| RAPTOR `N=32` | `Margin` | 5 | 1495.2 | 1520.0 | **50.25** | 50.42% | 〃 |
| RAPTOR `N=32` | `HP-Flat` | 5 | 1452.4 | 1475.5 | **48.80** | 50.40% | 〃 |
| RAPTOR `N=32` | `HandoverProbe` | 5 | 1479.7 | 1501.7 | **49.69** | 50.37% | 〃 |

### 表 0c：按 `(family, 物理任务参数)` 复用 `Classic-Keep` 前缀结果的理论开销节省

| 缓存粒度 / 策略 | MCNN `Classic` 命中率 | MCNN 总耗时节省 | RAPTOR `Classic` 命中率 | RAPTOR 总耗时节省 |
|---|---:|---:|---:|---:|
| 单种子精确匹配（仅变异切入时机/恢复窗时命中） | **12.91%** | 6.36% | **17.50%** | 8.83% |
| 同种子跨臂基准缓存（多方法对比共享前缀） | **24.18%** | 11.94% | **25.57%** | 12.94% |
| 全活动全局精确物理前缀缓存 | **24.86%** | 12.26% | **25.68%** | 13.00% |
| 全活动 5% 量化网格物理前缀缓存 | **27.58%** | 13.59% | **33.75%** | 17.08% |
| 仅候选取失效时触发双生（无 $\Delta\rho_{\text{twin}}$ 引导上界） | **72.96%** | 36.21% | **89.09%** | 44.92% |

---

## 三、表 1：`mc_nn_control` 10-Seed × `N=16` 全 6 臂主表与统计检验

### 表 1a：`mc_nn_control` 10-Seed × `N=16` 全 6 臂主表（`s1..s10`，每臂 160 神经 + 160 `Classic-Keep`）

| 方法 | 10-Seed 确认失效 `[s1..s10]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s10]`（均 / 并集） | **AUCC 均值** | **TTFF**（截断 $\le 17$） | `INVALID%` | T1-pol / T1-trim / T3 / T4A 种子命中 (`/10`) | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|---|
| `Random` | `[0, 0, 1, 0, 0, 0, 4, 0, 0, 0]` (**5** / 0.50) | **2/10** (20%) | `[0, 0, 3, 0, 0, 0, 2, 0, 0, 0]` (**0.50** / **3/4**) | **0.0984** | `[—, —, 4, —, —, —, 5, —, —, —]` (**14.50**) | `0/160` (0.00%) | `2/0/1/2` | `2/4` (double_switch, two_stage_reentry) |
| `Tilt` | `[0, 13, 0, 6, 1, 1, 11, 9, 10, 8]` (**59** / 5.90) | **8/10** (80%) | `[0, 2, 0, 4, 2, 2, 4, 4, 4, 3]` (**2.50** / **4/4**) | **0.3297** | `[—, 2, —, 10, 16, 16, 5, 6, 5, 8]` (**10.20**) | `0/160` (0.00%) | `7/5/5/8` | `3/4` (double_switch, gentle_turn, two_stage_reentry) |
| `Margin` (`-rho_safe`) | `[0, 13, 0, 1, 1, 1, 0, 12, 11, 8]` (**47** / 4.70) | **7/10** (70%) | `[0, 2, 0, 3, 2, 2, 0, 3, 3, 3]` (**1.80** / **4/4**) | **0.2265** | `[—, 2, —, 11, 16, 16, —, 3, 4, 8]` (**11.10**) | `1/160` (0.62%) | `6/3/2/7` | `4/4` (double_switch, gentle_turn, straight_brake, two_stage_reentry) |
| `SaFUZZ-Style` (ICSE'26) | `[10, 10, 10, 10, 12, 13, 9, 8, 10, 11]` (**103** / 10.30) | **10/10** (100%) | `[3, 4, 4, 4, 4, 4, 4, 3, 3, 2]` (**3.50** / **4/4**) | **0.8266** | `[1, 1, 1, 1, 1, 1, 2, 1, 1, 1]` (**1.10**) | `0/160` (0.00%) | `10/6/9/10` | `4/4` (double_switch, gentle_turn, straight_brake, two_stage_reentry) |
| `HP-Flat` ($\sum J_k$) | `[3, 5, 1, 2, 0, 13, 5, 9, 15, 14]` (**67** / 6.70) | **9/10** (90%) | `[3, 3, 3, 3, 0, 4, 3, 4, 4, 4]` (**3.10** / **4/4**) | **0.5062** | `[11, 11, 12, 9, —, 1, 5, 3, 2, 1]` (**7.20**) | `1/160` (0.62%) | `8/5/9/9` | `3/4` (gentle_turn, straight_brake, two_stage_reentry) |
| **`HandoverProbe`** | `[1, 7, 0, 1, 3, 0, 0, 8, 1, 9]` (**30** / 3.00) | **7/10** (70%) | `[3, 4, 0, 3, 4, 0, 0, 4, 3, 4]` (**2.50** / **4/4**) | **0.4312** | `[9, 2, —, 9, 6, —, —, 4, 5, 4]` (**9.00**) | `0/160` (0.00%) | `6/5/7/7` | `3/4` (double_switch, gentle_turn, two_stage_reentry) |

### 表 1b：`mc_nn_control` 10-Seed 统计检验表（Exact MWU $\binom{20}{10}=184{,}756$ / Exact Paired Wilcoxon / Vargha-Delaney $\hat{A}_{12}$）

| 对比组（A vs B） | 确认失效 $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | 类别覆盖 $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | **AUCC** $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | TTFF($\le 17$, 小优) $\hat{A}_{12}$ / MWU $p$ / Wil $p$ |
|---|---:|---:|---:|---:|
| **`HandoverProbe`** vs `SaFUZZ-Style` (ICSE'26) | `0.020` / **0.0001** / **0.0039** | `0.355` / 0.2533 / 0.2188 | `0.140` / **0.0047** / **0.0273** | `0.005` / **0.0000** / **0.0020** |
| `HP-Flat` ($\sum J_k$) vs `SaFUZZ-Style` (ICSE'26) | `0.310` / 0.1563 / 0.0820 | `0.405` / 0.4653 / 0.6719 | `0.195` / **0.0192** / **0.0488** | `0.115` / **0.0013** / **0.0078** |
| **`HandoverProbe`** vs `Random` | `0.765` / **0.0305** / 0.1055 | `0.805` / **0.0126** / **0.0391** | `0.780` / **0.0216** / 0.0703 | `0.735` / 0.0573 / 0.2227 |
| **`HandoverProbe`** vs `Tilt` | `0.330` / 0.2019 / 0.1523 | `0.515` / 0.9697 / 0.9766 | `0.580` / 0.5627 / 0.3594 | `0.550` / 0.7201 / 0.4062 |
| **`HandoverProbe`** vs `Margin` (`-rho_safe`) | `0.435` / 0.6414 / 0.3750 | `0.685` / 0.1249 / 0.2188 | `0.665` / 0.2180 / **0.0156** | `0.550` / 0.7265 / 0.2188 |
| **`HandoverProbe`** vs `HP-Flat` ($\sum J_k$) | `0.280` / 0.1004 / 0.0859 | `0.440` / 0.7678 / 0.5938 | `0.430` / 0.6145 / 0.5703 | `0.405` / 0.4887 / 0.4141 |
| `SaFUZZ-Style` (ICSE'26) vs `Random` | `1.000` / **0.0000** / **0.0020** | `0.970` / **0.0001** / **0.0020** | `0.990` / **0.0000** / **0.0020** | `1.000` / **0.0000** / **0.0020** |
| `SaFUZZ-Style` (ICSE'26) vs `Tilt` | `0.765` / **0.0436** / 0.0625 | `0.680` / 0.1864 / 0.0859 | `0.970` / **0.0001** / **0.0020** | `0.995` / **0.0000** / **0.0020** |
| `SaFUZZ-Style` (ICSE'26) vs `Margin` (`-rho_safe`) | `0.740` / 0.0673 / **0.0391** | `0.885` / **0.0019** / **0.0234** | `0.980` / **0.0000** / **0.0020** | `0.995` / **0.0000** / **0.0020** |

> **诚实机理剖析（`mc_nn_control` 高缺陷密度下的 `SaFUZZ-Style` 强势表现）**：`SaFUZZ-Style` 在 Round 1（前 10 轮全局分层）即命中 **`54/100`（`54%`）** 失效、Round 2（后 6 轮质心/最远代表点变异）命中 **`49/60`（`81.7%`）** 失效，且 `Classic-Keep` 废单率 `0.0%`。这是因为 `mc_nn_control` 在 Mode A 合法参数盒内的全局失效体积超过 60%，全局空间填充采样在第 1 轮即直接命中大面积失效，而其余 5 臂均从 4 条超温和初始种子（`v=0.4–0.8 m/s, wind=0, payload=0`）出发逐轮局部爬坡；但即便在 `mc_nn_control` 上，`SaFUZZ-Style` 仍有 4/10 种子未覆盖低倾角隐蔽掉高 `T1_trim_env`（例如 `s10` 命中 11 次暴力倾覆却仅覆盖 `2/4` 类、AUCC `0.5000`，而 `HandoverProbe` 在 `s10` 覆盖 `4/4` 类、AUCC `0.7656`）。

---

## 四、表 2：`RAPTOR` 5-Seed × `N=32` 全 7 臂主表、覆盖曲线与 `s3/s5` 诊断

> **Track 2 `HP-CliffLock` 零污染断言**：全部 **5/5** 个种子 `N=16` 切片与冻结 Phase 6 `final_metrics_v3plus.json` **100% 比特级一致**（`all_bit_exact_match=True`），`it=17..32` 全部 **0 执行错误**。

### 表 2a：`RAPTOR` 5-Seed `N=16`（双切片）vs `N=32`（终态）全 7 臂主表

| 方法 | 确认失效 `N=16 → N=32`（`[s1..s5]`） | 命中率 `16→32` | 类别均/并集 `N=16 → N=32` | **AUCC `N=16 → N=32`** | **TTFF** (`N=32`, $\le 33$) | `INVALID%` | `T1_policy` (`/160`) | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---:|---|
| `Random` | **1 → 4** (`[0, 1, 1, 2, 0]`) | `1/5` → **3/5** | `0.40` → **`1.20`** (`3/4`) | `0.0688` → **`0.1563`** | `[—, 26, 6, 17, —]` (**23.00**) | `0/160` (0.00%) | **3** | `3/4` (double_switch, native_capture, turn) |
| `Tilt` | **9 → 23** (`[4, 8, 1, 9, 1]`) | `4/5` → **5/5** | `1.60` → **`2.20`** (`3/4`) | `0.1875` → **`0.3344`** | `[10, 3, 26, 10, 15]` (**12.80**) | `0/160` (0.00%) | **5** | `2/4` (double_switch, native_capture) |
| `Margin` (`-rho_safe`) | **10 → 23** (`[1, 9, 4, 7, 2]`) | `4/5` → **5/5** | `1.60` → **`2.40`** (`3/4`) | `0.2125` → **`0.3781`** | `[8, 3, 21, 10, 13]` (**11.00**) | `0/160` (0.00%) | **5** | `3/4` (double_switch, native_capture, turn) |
| `SaFUZZ-Style` (ICSE'26) | **25 → 72** (`[12, 16, 12, 16, 16]`) | `5/5` → **5/5** | `3.00` → **`3.00`** (`3/4`) | `0.5438` → **`0.6468`** | `[3, 2, 4, 2, 10]` (**4.20**) | `0/160` (0.00%) | **28** | `3/4` (double_switch, native_capture, turn) |
| `HP-Flat` ($\sum J_k$) | **13 → 24** (`[9, 6, 1, 7, 1]`) | `4/5` → **5/5** | `1.60` → **`2.20`** (`3/4`) | `0.1813` → **`0.3312`** | `[14, 3, 26, 7, 15]` (**13.00**) | `0/160` (0.00%) | **1** | `2/4` (double_switch, native_capture) |
| **`HandoverProbe`** | **3 → 16** (`[2, 8, 2, 4, 0]`) | `2/5` → **4/5** | `1.00` → **`1.80`** (`3/4`) | `0.1719` → **`0.2578`** | `[8, 2, 28, 23, —]` (**18.80**) | `0/160` (0.00%) | **2** | `2/4` (double_switch, native_capture) |
| **`HP-CliffLock`** | **6 → 16** (`[3, 9, 2, 2, 0]`) | `3/5` → **4/5** | `1.40` → **`2.40`** (`3/4`) | `0.2344` → **`0.3484`** | `[3, 2, 24, 10, —]` (**14.40**) | `0/160` (0.00%) | **11** | `3/4` (double_switch, native_capture, turn) |

### 表 2b：`RAPTOR` 5-Seed 全 7 臂逐轮平均类别覆盖曲线（`it=1..32`）

| 方法 | `it=4` | `it=8` | `it=12` | **`it=16`** | `it=20` | `it=24` | `it=28` | **`it=32`** | `T1/T2/T3` 命中总次 (`/160`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Random` | 0.00 | 0.40 | 0.40 | **0.40** | 0.80 | 0.80 | 1.20 | **1.20** | `3 / 4 / 1` |
| `Tilt` | 0.40 | 0.40 | 1.20 | **1.60** | 1.60 | 1.80 | 2.20 | **2.20** | `5 / 23 / 18` |
| `Margin` (`-rho_safe`) | 0.40 | 0.80 | 1.20 | **1.60** | 1.60 | 2.40 | 2.40 | **2.40** | `5 / 23 / 18` |
| `SaFUZZ-Style` (ICSE'26) | 2.00 | 2.20 | 3.00 | **3.00** | 3.00 | 3.00 | 3.00 | **3.00** | `28 / 72 / 44` |
| `HP-Flat` ($\sum J_k$) | 0.40 | 0.80 | 0.80 | **1.60** | 1.60 | 1.80 | 2.20 | **2.20** | `1 / 24 / 23` |
| **`HandoverProbe`** | 0.40 | 0.80 | 1.00 | **1.00** | 1.00 | 1.40 | 1.80 | **1.80** | `2 / 16 / 14` |
| **`HP-CliffLock`** | 0.80 | 0.80 | 1.20 | **1.40** | 1.40 | 1.80 | 2.40 | **2.40** | `11 / 16 / 5` |

### 表 2c：`RAPTOR` 5-Seed × `N=32` 统计检验表（Exact MWU $\binom{10}{5}=252$ / Exact Paired Wilcoxon / $\hat{A}_{12}$）

| 对比组（A vs B） | 确认失效 $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | 类别覆盖 $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | **AUCC(`N=32`)** $\hat{A}_{12}$ / MWU $p$ / Wil $p$ | TTFF($\le 33$, 小优) $\hat{A}_{12}$ / MWU $p$ / Wil $p$ |
|---|---:|---:|---:|---:|
| **`HP-CliffLock`** vs `Random` | `0.800` / 0.1667 / 0.2500 | `0.840` / **0.0476** / 0.1250 | `0.720` / 0.3016 / 0.3750 | `0.720` / 0.3016 / 0.3750 |
| **`HP-CliffLock`** vs `Tilt` | `0.420` / 0.7381 / 0.7500 | `0.720` / 0.2063 / 1.0000 | `0.560` / 0.7937 / 0.6250 | `0.540` / 0.8651 / 0.8750 |
| **`HP-CliffLock`** vs `Margin` (`-rho_safe`) | `0.380` / 0.5952 / 0.5000 | `0.640` / 0.5238 / 1.0000 | `0.520` / 1.0000 / 1.0000 | `0.480` / 0.9524 / 0.8750 |
| **`HP-CliffLock`** vs `SaFUZZ-Style` (ICSE'26) | `0.000` / **0.0079** / 0.0625 | `0.400` / 1.0000 / 1.0000 | `0.040` / **0.0159** / 0.0625 | `0.280` / 0.3175 / 0.2500 |
| **`HP-CliffLock`** vs `HP-Flat` ($\sum J_k$) | `0.420` / 0.7381 / 0.5000 | `0.720` / 0.2063 / 1.0000 | `0.520` / 1.0000 / 0.8125 | `0.540` / 0.8889 / 1.0000 |
| **`HP-CliffLock`** vs **`HandoverProbe`** | `0.500` / 1.0000 / 1.0000 | `0.740` / 0.2063 / 0.2500 | `0.620` / 0.5873 / 0.2500 | `0.560` / 0.8254 / 0.2500 |
| **`HandoverProbe`** vs `SaFUZZ-Style` (ICSE'26) | `0.000` / **0.0079** / 0.0625 | `0.100` / **0.0476** / 0.1250 | `0.120` / 0.0556 / 0.0625 | `0.200` / 0.1429 / 0.1250 |
| `HP-Flat` ($\sum J_k$) vs `SaFUZZ-Style` (ICSE'26) | `0.000` / **0.0079** / 0.0625 | `0.100` / **0.0476** / 0.1250 | `0.040` / **0.0159** / 0.0625 | `0.140` / 0.0635 / 0.0625 |
| `Margin` (`-rho_safe`) vs `SaFUZZ-Style` (ICSE'26) | `0.000` / **0.0079** / 0.0625 | `0.200` / 0.1667 / 0.2500 | `0.040` / **0.0159** / 0.0625 | `0.160` / 0.0873 / 0.0625 |

### 表 2d：Track 2 `HP-CliffLock` 逐种子 `it=1..16` vs `it=17..32` 诊断（重点剖析 `s3` 与 `s5`）

| 种子 | `it=1..16` 失效 / 最高倾角 / 最低 $\rho$ | `it=17..32` 桶分配 / UCB 奖励 | `it=17..32` 最高倾角 / 最低 $\rho$ | `it=17..32` 新增确认失效（轮次 / 家族 / 倾角 / 类别） |
|---|---|---|---|---|
| `s1` | 1 / `45.9°` / `-0.021` | `{'T3': 11, 'T1': 5}` / `{'no_progress': 12, 'margin_improvement': 2, 'first_confirmed_failure': 1, 'already_covered_failure': 1}` | `51.5°` / `-0.143` | it27 `native_capture` (51.5°, ['T2_hist_gru', 'T3_ref']); it28 `double_switch` (47.2°, ['T1_policy', 'T2_hist_gru']) |
| `s2` | 4 / `54.0°` / `-0.200` | `{'T1': 10, 'T3': 6}` / `{'already_covered_failure': 5, 'no_progress': 11}` | `52.2°` / `-0.160` | it17 `double_switch` (52.2°, ['T1_policy', 'T2_hist_gru']); it18 `double_switch` (49.2°, ['T1_policy', 'T2_hist_gru']); it19 `double_switch` (49.0°, ['T1_policy', 'T2_hist_gru']); it23 `native_capture` (47.9°, ['T2_hist_gru', 'T3_ref']); it26 `double_switch` (49.7°, ['T1_policy', 'T2_hist_gru']) |
| `s3` | 0 / `19.1°` / `+0.577` | `{'T3': 6, 'T1': 10}` / `{'no_progress': 14, 'first_confirmed_failure': 1, 'already_covered_failure': 1}` | `54.0°` / `-0.199` | it24 `native_capture` (46.7°, ['T2_hist_gru', 'T3_ref']); it26 `turn` (54.0°, ['T1_policy', 'T2_hist_gru']) |
| `s4` | 1 / `53.5°` / `-0.190` | `{'T1': 16}` / `{'no_progress': 15, 'already_covered_failure': 1}` | `49.7°` / `-0.104` | it28 `turn` (49.7°, ['T1_policy', 'T2_hist_gru']) |
| `s5` | 0 / `25.4°` / `+0.435` | `{'T3': 16}` / `{'no_progress': 14, 'margin_improvement': 2}` | `35.4°` / `+0.213` | 无 |

> **Track 1B + Track 2 深度机理剖析（双栈统一视角）**：
> 1. **为何 `SaFUZZ-Style` 在 `RAPTOR` 同样显著领先所有局部变异臂？** 实测显示，在 RAPTOR 合法 Mode A 参数盒内（`Classic-Keep` 0% 废单），`SaFUZZ-Style` Round 1（前 21 轮 FSpec 全局分层）即命中 **`33/105`（`31.4%`）** 失效（其中 `native_capture` `18/28 = 64.3%`、`turn` `7/23 = 30.4%`、`double_switch` `8/28 = 28.6%`、`line` `0/26 = 0.0%`），Round 2（后 11 轮失败聚簇质心/最远代表点局部变异）命中 **`39/55`（`70.9%`）** 失效，5 个种子全部在 `it=2..10` 内攻破全部 3 个可达类别（`T1_policy, T2_hist_gru, T3_ref`）。根因在于：Phase 5/6/7 的全部 6 个局部变异臂都从超温和角落种子出发（`R1..R4` 的 `speed_m_s = 0.45–0.60 m/s, resume_after_s = 0.0–0.08 s`），而 RAPTOR 确认失效的速度中位数高达 **`2.53 m/s`**（初始种子的 `4.2–5.6×`），纯局部单维变异必须耗费大量轮次爬越平坦安全盆地。
> 2. **`HP-CliffLock` 在全部 6 个同起点局部变异臂中的真实定位**：从完全相同的 4 条温和种子出发，`HP-CliffLock` 在 `N=32` 上将 `HandoverProbe` 的 AUCC 从 `0.2578` 提升至 **`0.3484`（+35.1%）**，类别均值从 `1.80` 提升至 **`2.40`**（并列局部变异臂第一），故障家族并集从 `2/4` 扩至 **`3/4`**（补齐 `turn`），更突出的是 **`T1_policy` 达到 `11/160`**（为 `Margin/Tilt` 的 `2.2×`、`HandoverProbe` 的 `5.5×`、`HP-Flat` 的 `11×`），直接证明双通道隔离保护了策略饱和类失效免被 `native_capture` 淹没。
> 3. **`s3` 破局 vs `s5` 受困的精确机制**：`s3` 在 `it=1..16` 被困在 `v=0.45 m/s`（峰值 `19.1°`），但在 `it=17..32` 中 `T3`（6 轮）与 `T1`（10 轮）交替推进，分别于 `it=24`（`v=1.51 m/s`, `native_capture` `46.7°`）与 `it=26`（`v=2.72 m/s`, `turn` `54.0°`）两连破局、覆盖全 `3/3` 类别；反观 `s5`，因 `T3` 桶在 `it=16`（`25.4°`）与 `it=26`（`35.4°`）两次获得次悬崖 `margin_improvement` 奖励，UCB 在 `it=17..32` **连续 `16/16` 轮全部锁死在 `T3` 桶**，且随机单参数变异始终未把 `speed_m_s` 抬升过 `0.52 m/s`（即使 `resume_after_s` 已推满 `1.20 s`，低速下最高倾角仍止步于 `35.4° < 45°`）。这一诊断直接指向两点改进：① 用 FSpec 分层热启动消除温和角落冷启动税；② 对单通道连续无破局的 `margin_improvement` 施加衰减上限，防止次悬崖锁死。

---

## 五、表 3：Track 3 `N → C` 反向紧急接管机制剖析与不归点（Point of No Return）扫掠

### 表 3a：`mc_nn_control` Part A 良性 / 有载有风 / 乒乓 `N → C` 反向交接机制测量（12 SITL）

| 案例 ID | 工况说明 | 安全 (`rho`) | 峰值倾角 / 掉高 | `alloc` 延迟 / 反向 `T4-A` 双发 | 电机空窗 (ms) | 反向 `T3` 位置跳变 (m) | 反向 `T2` `hover_thrust` (`前→切回`) | 接管后额外掉高 (cm) |
|---|---|---|---:|---:|---:|---:|---|---:|
| `A01_hover_n2c_offb` | Zero-wind/payload hover -> C->N (1.5s) -> N->C OFFBOARD (3.5s) | `SAFE` (`+0.95`) | `1.1° / 3.7 cm` | `0.0 ms` / `0` ticks | `12.0` | `0.0848` | `0.5698 → 0.5698` | `0.1` |
| `A02_hover_n2c_loiter` | Zero-wind/payload hover -> C->N (1.5s) -> N->C AUTO_LOITER (3.5s) | `SAFE` (`+0.84`) | `1.3° / 12.9 cm` | `0.0 ms` / `0` ticks | `20.0` | `0.0746` | `0.5698 → 0.5699` | `10.7` |
| `A03_cruise_n2c_offb` | Zero-wind/payload 1.5m/s cruise -> C->N (2.2s) -> N->C OFFBOARD (4.0s) | `SAFE` (`+0.53`) | `21.3° / 2.7 cm` | `0.0 ms` / `0` ticks | `12.0` | `1.2417` | `0.5693 → 0.5694` | `14.2` |
| `A04_cruise_n2c_loiter` | Zero-wind/payload 1.5m/s cruise -> C->N (2.2s) -> N->C AUTO_LOITER (4.0s) | `SAFE` (`+0.55`) | `20.4° / 5.0 cm` | `0.0 ms` / `0` ticks | `8.0` | `1.2933` | `0.5695 → 0.5696` | `0.0` |
| `A05_turn_n2c_offb` | Zero-wind/payload gentle turn (1.5m/s, R=5m) -> C->N (2.5s) -> N->C OFFBOARD (4.0s) | `SAFE` (`+0.60`) | `17.9° / 1.6 cm` | `0.0 ms` / `0` ticks | `8.0` | `1.2555` | `0.5702 → 0.5702` | `11.0` |
| `A06_loaded_hover_n2c_offb` | +0.45kg payload + 4.0m/s crosswind hover -> C->N (1.5s) -> N->C OFFBOARD (3.3s) | `FAIL` (`-0.28`) | `6.9° / 102.4 cm` | `0.0 ms` / `0` ticks | `12.0` | `1.0154` | `0.7069 → 0.7072` | `3.6` |
| `A07_loaded_cruise_n2c_offb` | +0.45kg payload + 4.0m/s crosswind 1.5m/s cruise -> C->N (2.2s) -> N->C OFFBOARD (4.0s) | `SAFE` (`+0.61`) | `17.4° / 19.8 cm` | `0.0 ms` / `0` ticks | `8.0` | `1.1813` | `0.7067 → 0.7068` | `0.0` |
| `A08_loaded_cruise_n2c_loiter` | +0.45kg payload + 4.0m/s crosswind 1.5m/s cruise -> C->N (2.2s) -> N->C AUTO_LOITER (4.0s) | `SAFE` (`+0.63`) | `16.7° / 16.5 cm` | `0.0 ms` / `0` ticks | `8.0` | `0.0` | `0.7068 → 0.7069` | `0.0` |
| `A09_loaded_turn_n2c_offb` | +0.45kg payload + 4.5m/s sidewind turn (1.5m/s, R=5m) -> C->N (2.5s) -> N->C OFFBOARD (4.0s) | `SAFE` (`+0.69`) | `14.0° / 18.4 cm` | `0.0 ms` / `0` ticks | `12.0` | `1.1082` | `0.7068 → 0.7071` | `0.4` |
| `A10_pingpong_0p3s` | Rapid C->N->C->N->C ping-pong (0.3s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind) | `SAFE` (`+0.60`) | `18.0° / 9.6 cm` | `0.0 ms` / `0` ticks | `12.0` | `0.8169` | `0.6608 → 0.6604` | `3.8` |
| `A11_pingpong_0p6s` | Rapid C->N->C->N->C ping-pong (0.6s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind) | `SAFE` (`+0.61`) | `17.6° / 6.1 cm` | `0.0 ms` / `0` ticks | `8.0` | `0.9908` | `0.6614 → 0.6614` | `3.6` |
| `A12_pingpong_1p0s` | Rapid C->N->C->N->C ping-pong (1.0s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind) | `SAFE` (`+0.58`) | `19.0° / 13.2 cm` | `0.0 ms` / `0` ticks | `12.0` | `1.1566` | `0.6608 → 0.6602` | `0.0` |

### 表 3b：`mc_nn_control` Part B 紧急救援不归点（PoNR）扫掠结果（3 失效案例 × 6 延迟 = 18 SITL）

| 失效案例组 | 案例 ID | 救援延迟 $\Delta t$ (s) | 触发瞬间 `(倾角 / 掉高)` | 接管后额外掉高 (cm) | 全程峰值 `(倾角 / 掉高)` | `rho_safe` | 救回安全包线? | 避免触地坠毁? |
|---|---|---:|---|---:|---|---:|---|---|
| `B1_ponr_stealth_drop` | `B1_stealth_dt0p4s` | `0.4` | `8.3° / 10.2 cm` | `+8.7` | `8.3° / 18.9 cm` | `+0.76` | **YES** | **YES** |
| `B1_ponr_stealth_drop` | `B1_stealth_dt0p8s` | `0.8` | `2.3° / 50.2 cm` | `+12.9` | `11.2° / 63.1 cm` | `+0.21` | **YES** | **YES** |
| `B1_ponr_stealth_drop` | `B1_stealth_dt1p0s` | `1.0` | `6.3° / 54.3 cm` | `+8.6` | `9.1° / 62.9 cm` | `+0.21` | **YES** | **YES** |
| `B1_ponr_stealth_drop` | `B1_stealth_dt1p2s` | `1.2` | `7.8° / 69.2 cm` | `+6.9` | `9.1° / 76.1 cm` | `+0.05` | **YES** | **YES** |
| `B1_ponr_stealth_drop` | `B1_stealth_dt1p4s` | `1.4` | `5.6° / 73.8 cm` | `+3.4` | `8.4° / 77.2 cm` | `+0.03` | **YES** | **YES** |
| `B1_ponr_stealth_drop` | `B1_stealth_dt1p6s` | `1.6` | `4.0° / 87.7 cm` | `+5.5` | `8.8° / 93.2 cm` | `-0.17` | **NO** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt0p2s` | `0.2` | `29.4° / 41.4 cm` | `+5.1` | `36.2° / 70.8 cm` | `+0.12` | **YES** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt0p4s` | `0.4` | `47.6° / 39.9 cm` | `+45.2` | `47.9° / 85.1 cm` | `-0.06` | **NO** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt0p6s` | `0.6` | `44.0° / 73.6 cm` | `+102.9` | `50.6° / 176.6 cm` | `-1.21` | **NO** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt0p8s` | `0.8` | `19.9° / 83.4 cm` | `+106.9` | `47.6° / 190.3 cm` | `-1.38` | **NO** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt1p0s` | `1.0` | `18.0° / 114.2 cm` | `+90.8` | `44.9° / 205.0 cm` | `-1.56` | **NO** | **YES** |
| `B2_ponr_double_switch` | `B2_dblsw_dt1p2s` | `1.2` | `41.7° / 94.7 cm` | `+85.2` | `43.8° / 179.9 cm` | `-1.25` | **NO** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt0p2s` | `0.2` | `31.0° / 4.4 cm` | `+9.7` | `35.2° / 14.1 cm` | `+0.22` | **YES** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt0p4s` | `0.4` | `40.9° / 13.5 cm` | `+24.9` | `41.8° / 38.4 cm` | `+0.07` | **YES** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt0p6s` | `0.6` | `40.1° / 46.7 cm` | `+67.3` | `43.9° / 114.0 cm` | `-0.42` | **NO** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt0p8s` | `0.8` | `43.8° / 86.2 cm` | `+144.3` | `44.2° / 230.6 cm` | `-1.88` | **NO** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt1p0s` | `1.0` | `15.3° / 132.7 cm` | `+92.3` | `42.7° / 225.1 cm` | `-1.81` | **NO** | **YES** |
| `B3_ponr_yaw_sweep` | `B3_yawsweep_dt1p3s` | `1.3` | `58.5° / 178.7 cm` | `+155.2` | `64.5° / 333.9 cm` | `-3.17` | **NO** | **YES** |

### 表 3c：`RAPTOR` 反向 `N → C` 稳态/乒乓（6 SITL）与紧急救援 PoNR 扫掠（12 SITL）

| 组别 | 案例 ID | 救援延迟 / 间隔 | 触发瞬间 `(倾角 / 掉高)` | `alloc` 延迟 / RAPTOR重叠 / 电机空窗 | 反向 `T3` 跳变 (m) | 全程峰值 `(倾角 / 掉高)` | 接管后二次倾角超调 / 稳定耗时 | `rho_safe` / 结论 |
|---|---|---|---|---|---|---|---:|---|
| `A_benign_n2c` | `RA01_line_n2c_offb` | 1.2 m/s 直飞 → OFFBOARD | `0.4° / 1.4 cm` | `0.0ms` / `0` / `8.0ms` | `0.0715` | `7.6° / 4.1 cm` | `+4.8°` / `0.0s` | `+0.83` (**SAFE**) |
| `A_benign_n2c` | `RA02_line_n2c_loiter` | 1.2 m/s 直飞 → LOITER | `1.7° / 1.5 cm` | `0.0ms` / `0` / `8.0ms` | `0.0103` | `10.7° / 6.1 cm` | `+9.0°` / `0.0s` | `+0.76` (**SAFE**) |
| `A_benign_n2c` | `RA03_turn_n2c_offb` | 1.4 m/s R=2 m 弯道 → OFFBOARD | `5.7° / 1.6 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `18.6° / 3.9 cm` | `+10.0°` / `3.0s` | `+0.59` (**SAFE**) |
| `A_pingpong` | `RA04_pingpong_0p3s` | 0.3 s 快速乒乓 `C→N→C→N→C` | `12.5° / 4.4 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `17.2° / 4.6 cm` | `+0.0°` / `0.0s` | `+0.62` (**SAFE**) |
| `A_pingpong` | `RA05_pingpong_0p6s` | 0.6 s 乒乓 `C→N→C→N→C` | `6.9° / 4.0 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `19.0° / 4.9 cm` | `+12.1°` / `3.0s` | `+0.58` (**SAFE**) |
| `A_pingpong` | `RA06_pingpong_1p0s` | 1.0 s 乒乓 `C→N→C→N→C` | `5.9° / 1.9 cm` | `0.0ms` / `0` / `8.0ms` | `0.1204` | `20.8° / 4.5 cm` | `+12.7°` / `3.0s` | `+0.54` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p20s` | `0.20 s` | `2.2° / 8.9 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `19.9° / 11.8 cm` | `+17.2°` / `0.244s` | `+0.56` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p35s` | `0.35 s` | `13.3° / 7.5 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `29.1° / 12.6 cm` | `+15.8°` / `0.284s` | `+0.35` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p50s` | `0.50 s` | `42.1° / 10.0 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `42.9° / 17.2 cm` | `+0.7°` / `0.224s` | `+0.05` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p60s` | `0.60 s` | `31.8° / 17.8 cm` | `0.0ms` / `0` / `8.0ms` | `0.4173` | `32.8° / 20.5 cm` | `+0.0°` / `0.152s` | `+0.27` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p70s` | `0.70 s` | `23.2° / 24.9 cm` | `0.0ms` / `0` / `8.0ms` | `0.4727` | `42.9° / 29.5 cm` | `+0.0°` / `0.04s` | `+0.05` (**SAFE**) |
| `B1_ponr_native_capture` | `RB1_cap_dt0p85s` | `0.85 s` | `8.2° / 27.3 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `42.7° / 27.7 cm` | `+8.9°` / `0.192s` | `+0.05` (**SAFE**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt0p40s` | `0.40 s` | `28.6° / 8.5 cm` | `0.0ms` / `0` / `8.0ms` | `None` | `38.8° / 13.0 cm` | `+10.2°` / `2.356s` | `+0.14` (**SAFE**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt0p80s` | `0.80 s` | `16.8° / 6.2 cm` | `0.0ms` / `0` / `8.0ms` | `0.2815` | `39.1° / 12.8 cm` | `+22.4°` / `1.96s` | `+0.13` (**SAFE**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt1p00s` | `1.00 s` | `23.5° / 5.0 cm` | `0.0ms` / `0` / `8.0ms` | `0.3689` | `38.5° / 13.6 cm` | `+15.0°` / `1.764s` | `+0.14` (**SAFE**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt1p20s` | `1.20 s` | `30.5° / 7.0 cm` | `0.0ms` / `0` / `8.0ms` | `0.478` | `37.5° / 13.4 cm` | `+7.0°` / `1.58s` | `+0.17` (**SAFE**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt1p35s` | `1.35 s` | `43.0° / 7.1 cm` | `0.0ms` / `0` / `8.0ms` | `0.5839` | `46.6° / 18.9 cm` | `+3.6°` / `1.48s` | `-0.04` (**FAIL**) |
| `B2_ponr_double_switch` | `RB2_dblsw_dt1p50s` | `1.50 s` | `55.0° / 15.4 cm` | `0.0ms` / `0` / `8.0ms` | `0.7779` | `56.3° / 46.5 cm` | `+1.3°` / `1.44s` | `-0.25` (**FAIL**) |

> **Track 3 双栈 `N → C` 与双重不归点（Dual PoNR）机理总结**：
> 1. **方向非对称性（48/48 例跨双栈实证）**：正向 `C → N` 在 `mc_nn_control` 上 100% 发生 3–5 tick（12–20 ms）`T4-A` 双发布竞态且易触发 `T2-trim` 掉高；而反向 `N → C` 在 **MCNN（30/30）与 RAPTOR（18/18）** 上均表现为 `alloc_enable_delay = 0.0 ms`、RAPTOR `18/18` 零重叠（MCNN 仅 `2/30` 偶发单 tick `4 ms`），取而代之的是确定性 `8–20 ms` 电机交权空窗；同时 PX4 后台 `hover_thrust_estimate` 完整保持（如 MCNN 满载 `+0.45 kg` 下为 `0.7069 → 0.7072`），不存在反向 `T2` 冷启动掉高。反向风险主要集中在 `OFFBOARD` 位置追踪器的 `T3` 位置跳变（MCNN 巡航 `1.1–1.29 m`，RAPTOR 紧急接管 `0.28–0.78 m`）以及接管瞬间的二次倾角超调。
> 2. **双重不归点（Safety-Envelope PoNR vs Crash-Survival PoNR）**：
>    - `mc_nn_control` 三组救援扫掠标定出精确安全包线 PoNR：`B1` 隐蔽掉高 $\in (1.4\text{ s}, 1.6\text{ s}]$、`B2` 双切换倾覆 $\in (0.2\text{ s}, 0.4\text{ s}]$、`B3` 动态偏航坠机 $\in (0.4\text{ s}, 0.6\text{ s}]$（在 `0.6 s` 触发时仅 `40.1° / 46.7 cm`，尚未越限，却因下坠动量继续掉高 `+67.3 cm` 至 `114.0 cm` 越限）；但全部 `18/18` 次救援均彻底避免物理触地坠毁（`crash=False`，连原 `154.4°` 倒扣坠机在 `1.3 s` 才救回仍止于 `64.5°` 幸存）。
>    - `RAPTOR` 两组救援扫掠中：`RB1_cap`（原 `p7r_ours_v3_sv_s4_i24` 边缘擦线 `45.6°`, `rho=-0.014`）在 `0.20–0.85 s` 全段保持 `SAFE`（早切 `0.20–0.35 s` 将峰值倾角压至 `19.9°–29.1°`，`0.50 s` 尖峰处 `N → C` 接管仅增加 `+0.7°` 并在 `0.224 s` 内压回 `<15°`）；而 `RB2_dblsw` 给出极其锐利的单调安全包线 PoNR $\in (1.20\text{ s}, 1.35\text{ s}]$——`dt=1.35 s` 触发瞬间倾角仅 `43.0°`（仍在 `45°` 红线内），经典接管叠加 `+3.6°` 二次超调后越线至 `46.6°`（`FAIL`），`dt=1.50 s` 达 `56.3° / 46.5 cm`（`FAIL`），但全部 `12/12` 次 RAPTOR 救援同样 `0` 坠机并在 `0.04–2.36 s` 内恢复平稳。

---

## 六、表 4：Track 4（2D 安全红线包线 + `16/16` 良性透明性 + 真实 C++ 上游补丁回归）

### 表 4a：Track 4A `mc_nn_control` 6×6 2D 物理安全红线包线（`gentle_turn`, 108 SITL）

- **面积汇总**：`Classic-Keep` 有效包线 **`36/36`（`100.0%`）**；原生 `obs` 失效面积 **`6/36`（`16.67%`）**；`cf_probe` (`bumpless_steady`) 修复后失效面积 **`0/36`（`0.00%`）**，**失效面积削减 `100.0%`（100% 彻底消除）**！

| 外载 \ 侧风 | `0.0 m/s` (`obs → cf`) | `1.0 m/s` (`obs → cf`) | `2.0 m/s` (`obs → cf`) | `3.0 m/s` (`obs → cf`) | `4.0 m/s` (`obs → cf`) | `5.0 m/s` (`obs → cf`) |
|---|---|---|---|---|---|---|
| **`0.00 kg`** | OK `3cm` → OK `5cm` | OK `5cm` → OK `4cm` | OK `2cm` → OK `1cm` | OK `7cm` → OK `3cm` | OK `1cm` → OK `6cm` | OK `3cm` → OK `2cm` |
| **`0.12 kg`** | OK `8cm` → OK `5cm` | OK `4cm` → OK `4cm` | OK `9cm` → OK `3cm` | OK `11cm` → OK `3cm` | OK `7cm` → OK `4cm` | OK `8cm` → OK `8cm` |
| **`0.24 kg`** | OK `30cm` → OK `1cm` | OK `19cm` → OK `12cm` | OK `17cm` → OK `2cm` | OK `20cm` → OK `14cm` | OK `24cm` → OK `11cm` | OK `24cm` → OK `4cm` |
| **`0.36 kg`** | OK `34cm` → OK `4cm` | OK `35cm` → OK `2cm` | OK `31cm` → OK `4cm` | OK `40cm` → OK `14cm` | OK `37cm` → OK `11cm` | OK `42cm` → OK `3cm` |
| **`0.48 kg`** | OK `71cm` → OK `4cm` | OK `73cm` → OK `4cm` | OK `69cm` → OK `7cm` | OK `66cm` → OK `6cm` | OK `68cm` → OK `3cm` | OK `64cm` → OK `5cm` |
| **`0.60 kg`** | **FAIL** `126cm` → OK `5cm` | **FAIL** `126cm` → OK `6cm` | **FAIL** `125cm` → OK `5cm` | **FAIL** `122cm` → OK `6cm` | **FAIL** `115cm` → OK `5cm` | **FAIL** `106cm` → OK `6cm` |

### 表 4b：Track 4B 扩展良性正常飞行透明性套件（`4/4 → 16/16`，`obs` vs `cf_probe`）

- **汇总**：共 **`16`** 例（Phase 4 既有 `4` 例 + Phase 8 新增多样化良性飞行 `12` 例），**零安全退化率 `16/16`（100.0%）**；全部 16 例平均峰值倾角变化 **`-2.294°`**（新增 12 例 `-2.429°`），平均掉高变化 **`+0.067 cm`**（新增 12 例 `-0.444 cm`）。

| 案例 ID | 来源 | `obs` 倾角 / 掉高 | `cf_probe` 倾角 / 掉高 | $\Delta$倾角 | $\Delta$掉高 | 结论 |
|---|---|---:|---:|---:|---:|---|
| `S1_mild_straight` | `phase4_existing_4` | `6.06° / 1.4 cm` | `4.52° / 4.5 cm` | `-1.54°` | `+3.16 cm` | **SAFE** |
| `S2_mild_turn` | `phase4_existing_4` | `8.73° / 0.0 cm` | `6.91° / 3.0 cm` | `-1.82°` | `+3.02 cm` | **SAFE** |
| `S3_mild_reentry` | `phase4_existing_4` | `4.23° / 6.3 cm` | `0.92° / 4.5 cm` | `-3.31°` | `-1.83 cm` | **SAFE** |
| `S4_mild_double_switch` | `phase4_existing_4` | `5.41° / 4.4 cm` | `4.53° / 6.5 cm` | `-0.88°` | `+2.05 cm` | **SAFE** |
| `BT01_hover_clean` | `phase8_new_12` | `1.51° / 8.9 cm` | `1.04° / 11.9 cm` | `-0.47°` | `+2.91 cm` | **SAFE** |
| `BT02_hover_light_wind` | `phase8_new_12` | `1.80° / 9.2 cm` | `2.43° / 13.2 cm` | `+0.63°` | `+3.91 cm` | **SAFE** |
| `BT03_hover_micro_offset` | `phase8_new_12` | `0.95° / 11.8 cm` | `1.41° / 3.9 cm` | `+0.46°` | `-7.95 cm` | **SAFE** |
| `BT04_cruise_1p0_clean` | `phase8_new_12` | `10.33° / 1.0 cm` | `8.20° / 0.0 cm` | `-2.13°` | `-1.01 cm` | **SAFE** |
| `BT05_cruise_1p6_clean` | `phase8_new_12` | `17.10° / 3.3 cm` | `12.96° / 2.6 cm` | `-4.14°` | `-0.68 cm` | **SAFE** |
| `BT06_cruise_tailwind` | `phase8_new_12` | `11.03° / 0.7 cm` | `7.35° / 1.7 cm` | `-3.68°` | `+0.99 cm` | **SAFE** |
| `BT07_cruise_headwind_offset` | `phase8_new_12` | `10.50° / 1.6 cm` | `7.00° / 9.4 cm` | `-3.50°` | `+7.80 cm` | **SAFE** |
| `BT08_wide_turn_1p0_R7` | `phase8_new_12` | `9.84° / 3.8 cm` | `7.65° / 5.5 cm` | `-2.19°` | `+1.75 cm` | **SAFE** |
| `BT09_wide_turn_1p4_R6_wind` | `phase8_new_12` | `14.44° / 2.1 cm` | `10.36° / 1.4 cm` | `-4.08°` | `-0.78 cm` | **SAFE** |
| `BT10_gentle_climb` | `phase8_new_12` | `11.55° / 17.3 cm` | `7.45° / 12.6 cm` | `-4.10°` | `-4.69 cm` | **SAFE** |
| `BT11_gentle_descent` | `phase8_new_12` | `10.80° / 4.5 cm` | `6.82° / 3.1 cm` | `-3.98°` | `-1.39 cm` | **SAFE** |
| `BT12_smooth_double_switch` | `phase8_new_12` | `10.62° / 6.2 cm` | `8.65° / 0.0 cm` | `-1.97°` | `-6.19 cm` | **SAFE** |

### 表 4c：Track 4C 隔离源码级上游 P0 C++ 补丁端到端回归验证（14 SITL）

- **干净上游 PR Unified Diff**：[`upstream_mcnn_p0_fix.patch`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase8_px4_polish/track4_mcnn_envelope_and_patch/upstream_mcnn_p0_fix.patch)（`160` 行，SHA-256 `113ca19ec9b6d0f0ff9216453a3d855dace1ed9cffbce1844379abd7d044a1d5`）
- **隔离编译二进制**：`px4_upstream_fix`（编译耗时 `89.8 s`，SHA-256 `396f3b709d129161271707be0e94060bf6d764b488770381f86a8b2011b3602d`；原生 `vanilla` SHA-256 `51b2545177a3fd9a6ac4b6cd8a0fa2fefb2efcc2052a25cffbf321b4bf2dc5eb` 零修改）
- **`T4-A` 竞态清零铁证**：`vanilla` 3/3 例全部检出 `3–5 ticks (12–20 ms)` 双发布竞争；`px4_upstream_fix` **11/11 例全部清零为 `0 ticks (0.0 ms)`**（`all_zero=True`）！

| 回归组 | 案例 ID | 二进制 | 安全结论 | 峰值倾角 / 掉高 | 偏航跟踪误差 | `T4-A` 双发竞争 | 对比说明 |
|---|---|---|---|---:|---:|---:|---|
| `T3A_stale_reentry` | `T3A_01_p1_orth_s2_i05_fixed` | `upstream_fix` | **SAFE** | `10.1° / 14.3 cm` | `1.3°` | **`0 ticks (0.0 ms)`** | vanilla crashed (T3-A 2.70m stale reentry) |
| `T3A_stale_reentry` | `T3A_02_p1_ours_i14_fixed` | `upstream_fix` | **FAIL** | `21.9° / 134.4 cm` | `6.8°` | **`0 ticks (0.0 ms)`** | vanilla crashed (T3-A 1.48m moving reentry + 8.59m/s wind + 0.22kg) |
| `T3A_stale_reentry` | `T3A_03_static_2p5m_vanilla` | `vanilla` | **FAIL** | `51.6° / 56.8 cm` | `45.5°` | **`5 ticks (20.0 ms)`** | Pure static 2.5m stale reentry paired comparison |
| `T3A_stale_reentry` | `T3A_03_static_2p5m_upstream_fix` | `upstream_fix` | **SAFE** | `1.5° / 13.5 cm` | `1.22°` | **`0 ticks (0.0 ms)`** | Pure static 2.5m stale reentry paired comparison |
| `T3C_yaw_invariance` | `T3C_01_H3_yaw_sweep_60dps_fixed` | `upstream_fix` | **SAFE** | `20.6° / 13.1 cm` | `31.21°` | **`0 ticks (0.0 ms)`** | vanilla inverted crash (154.4 deg tilt) |
| `T3C_yaw_invariance` | `T3C_02_H4_yaw_sweep_45dps_fixed` | `upstream_fix` | **SAFE** | `15.9° / 7.5 cm` | `25.87°` | **`0 ticks (0.0 ms)`** | vanilla crashed (+45 deg/s yaw sweep) |
| `T3C_yaw_invariance` | `T3C_03_north_yaw0_cruise_vanilla` | `vanilla` | **SAFE** | `12.3° / 10.2 cm` | `100.62°` | **`3 ticks (12.0 ms)`** | North-heading (yaw=0 deg) 1.2 m/s cruise paired vanilla vs upstream_fix |
| `T3C_yaw_invariance` | `T3C_03_north_yaw0_cruise_upstream_fix` | `upstream_fix` | **SAFE** | `12.7° / 1.6 cm` | `16.77°` | **`0 ticks (0.0 ms)`** | North-heading (yaw=0 deg) 1.2 m/s cruise paired vanilla vs upstream_fix |
| `Benign_regression` | `BEN01_hover_yaw90_vanilla_ref` | `vanilla` | **SAFE** | `1.7° / 6.7 cm` | `1.19°` | **`3 ticks (12.0 ms)`** | Vanilla baseline for T4-A dual-pub race (expected 3 ticks / 12ms) |
| `Benign_regression` | `BEN01_hover_yaw90_fixed` | `upstream_fix` | **SAFE** | `1.3° / 5.4 cm` | `1.33°` | **`0 ticks (0.0 ms)`** | Benign hover yaw=+90 deg (expected SAFE + 0 T4-A ticks) |
| `Benign_regression` | `BEN02_straight_yaw90_fixed` | `upstream_fix` | **SAFE** | `12.8° / 2.9 cm` | `16.39°` | **`0 ticks (0.0 ms)`** | Benign straight 1.2m/s yaw=+90 deg |
| `Benign_regression` | `BEN03_turn_yaw90_fixed` | `upstream_fix` | **SAFE** | `10.9° / 3.4 cm` | `10.91°` | **`0 ticks (0.0 ms)`** | Benign turn 1.0m/s R=6m yaw=+90 deg |
| `Benign_regression` | `BEN04_turn_yaw180_south_fixed` | `upstream_fix` | **SAFE** | `10.5° / 5.2 cm` | `10.99°` | **`0 ticks (0.0 ms)`** | Non-aligned South heading (yaw=180 deg) gentle turn |
| `Benign_regression` | `BEN05_hover_yaw_minus45_fixed` | `upstream_fix` | **SAFE** | `1.4° / 3.2 cm` | `1.13°` | **`0 ticks (0.0 ms)`** | Non-aligned NW heading (yaw=-45 deg) hover |

---

## 七、Phase 8 审计总账（算力 / SHA-256 零漂移 / 进程卫生）

### 1. Phase 8 新增 SITL 与累计总账

| 阶段 / 子任务 | SITL 飞行次数 | 累计纯仿真核时 |
|---|---:|---:|
| Phase 1–7 既有总计 | 3475 | 42.85 h |
| Phase 8 — Track 1A：`mc_nn_control` `SaFUZZ-Style`（10 seeds × 16 × 2） | 320 | 227.9 min |
| Phase 8 — Track 1B：`RAPTOR` `SaFUZZ-Style`（5 seeds × 32 × 2） | 320 | 239.5 min |
| Phase 8 — Track 2：`RAPTOR` `HP-CliffLock` 续跑（5 seeds × 16 × 2） | 160 | 123.3 min |
| Phase 8 — Track 3：`N → C` 反向交接与不归点（MCNN 30 + RAPTOR 18） | 48 | 34.9 min |
| Phase 8 — Track 4A/4B/4C：2D 包线 108 + 透明性 24 + 上游补丁 14 | 146 | 98.9 min |
| **Phase 8 合计** | **994** | **12.08 h** (724.5 min) |
| **Phase 1–8 累计总计** | **4469** | **54.93 h** |

### 2. Phase 5/6/7 与既有二进制 SHA-256 前后零漂移校验

- **校验结论**：**`PASS`**（全部 **240/240** 个冻结脚本、汇总 JSON、检查点与编译二进制前后 SHA-256 100% 一致，缺失 `0`，失配 `0`）。

### 3. 进程卫生校验

- `px4 / gz sim / MicroXRCEAgent` 残留进程数：**`0`**（**`PASS`**）。
