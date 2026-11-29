# Thor Phase 6：`Ours-v3+` 通用算法升级双栈实测报告

- **执行日期与环境**：`2026-11-30 CST`，NVIDIA Jetson AGX Thor（14-core ARM64, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Headless SITL）
- **严格隔离目录**：[`/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase6_v3plus/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase6_v3plus)
- **Stage 1 Go / No-Go 闸门裁决**：**`NO-GO`**（Stage 2 8-Seed 扩展：**未触发（Stage 1 停止）**）
- **零漂移与隔离审计**：Phase 5 冻结脚本/产出校验 **`9/9` SHA-256 100% 未修改**；残留 SITL 进程 **`0`**。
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

## 二、表 1 & 表 2：双栈 5-Seed × `N=16` 完整 6 臂对照表（含 `Ours-v3-SV` 保守版消融）

### 表 1：`mc_nn_control` 5-Seed × `N=16`（6 臂完整对比）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 3, 0, 0]` (**0.60** / **3/4**) | **0.1219** (`[0.000, 0.000, 0.609, 0.000, 0.000]`) | `[—, —, 4, —, —]` (**14.40**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) |
| `Tilt-Guided` | `[0, 13, 0, 6, 1]` (**20** / 4.00) | **3/5** (60%) | `[0, 2, 0, 4, 2]` (**1.60** / **4/4**) | **0.1844** (`[0.000, 0.469, 0.000, 0.422, 0.031]`) | `[—, 2, —, 10, 16]` (**12.40**) | `0/80` (0.00%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) |
| `Margin-Guided (-rho_safe)` | `[0, 13, 0, 1, 1]` (**15** / 3.00) | **3/5** (60%) | `[0, 2, 0, 3, 2]` (**1.40** / **3/4**) | **0.1562** (`[0.000, 0.469, 0.000, 0.281, 0.031]`) | `[—, 2, —, 11, 16]` (**12.60**) | `1/80` (1.25%) | `3/4` (double_switch, gentle_turn, two_stage_reentry) |
| `Ours-NoDiversity` ($\sum J_k$) | `[3, 5, 1, 2, 0]` (**11** / 2.20) | **4/5** (80%) | `[3, 3, 3, 3, 0]` (**2.40** / **4/4**) | **0.2281** (`[0.281, 0.250, 0.234, 0.375, 0.000]`) | `[11, 11, 12, 9, —]` (**12.00**) | `0/80` (0.00%) | `1/4` (two_stage_reentry) |
| `Ours-v3-SV` (Phase 5 保守版消融) | `[1, 7, 0, 1, 3]` (**12** / 2.40) | **4/5** (80%) | `[3, 4, 0, 3, 4]` (**2.80** / **4/4**) | **0.4406** (`[0.375, 0.781, 0.000, 0.375, 0.672]`) | `[9, 2, —, 9, 6]` (**8.60**) | `0/80` (0.00%) | `2/4` (gentle_turn, two_stage_reentry) |
| **`Ours-v3+` (Phase 6 升级)** | `[0, 10, 2, 0, 1]` (**13** / 2.60) | **3/5** (60%) | `[0, 3, 4, 0, 3]` (**2.00** / **4/4**) | **0.3125** (`[0.000, 0.703, 0.344, 0.000, 0.516]`) | `[—, 2, 11, —, 6]` (**10.60**) | `0/80` (0.00%) | `2/4` (double_switch, two_stage_reentry) |

#### 表 1b：`mc_nn_control` 5-Seed 统计检验（`Ours-v3+` vs 全部基线及 `Ours-v3-SV` 消融）

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | **AUCC** $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ |
|---|---:|---:|---:|---:|
| `Ours-v3+` vs `Random` | `0.740` / `0.2857` / `0.2500` | `0.720` / `0.4048` / `0.2500` | `0.680` / `0.4048` / `0.5000` | `0.680` / `0.4048` / `0.5000` |
| `Ours-v3+` vs `Tilt-Guided` | `0.460` / `0.9048` / `0.5000` | `0.580` / `0.7778` / `0.7500` | `0.600` / `0.6508` / `0.6250` | `0.540` / `0.9048` / `0.7500` |
| `Ours-v3+` vs `Margin-Guided (-rho_safe)` | `0.520` / `1.0000` / `0.7500` | `0.640` / `0.5714` / `0.6250` | `0.640` / `0.4921` / `0.3750` | `0.560` / `0.8730` / `0.7500` |
| `Ours-v3+` vs `Ours-NoDiversity` ($\sum J_k$) | `0.400` / `0.6667` / `1.0000` | `0.480` / `1.0000` / `1.0000` | `0.600` / `0.6905` / `0.6250` | `0.560` / `0.8333` / `0.6250` |
| `Ours-v3+` vs `Ours-v3-SV` (保守消融) | `0.440` / `0.8333` / `0.9375` | `0.360` / `0.7143` / `0.6875` | `0.360` / `0.5159` / `0.3125` | `0.400` / `0.6905` / `0.5000` |

### 表 2：`RAPTOR` 5-Seed × `N=16`（6 臂完整对比）

| 方法 | 5-Seed 确认失效 `[s1..s5]`（总 / 均） | 种子命中率 | 单种子类别 `[s1..s5]`（均 / 并集） | **AUCC 均值**（`[s1..s5]`） | **TTFF**（截断均值 $\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |
|---|---|---:|---|---:|---|---:|---|
| `Random` | `[0, 0, 1, 0, 0]` (**1** / 0.20) | **1/5** (20%) | `[0, 0, 2, 0, 0]` (**0.40** / **2/4**) | **0.0688** (`[0.000, 0.000, 0.344, 0.000, 0.000]`) | `[—, —, 6, —, —]` (**14.80**) | `0/80` (0.00%) | `1/4` (native_capture) |
| `Tilt-Guided` | `[3, 2, 0, 3, 1]` (**9** / 1.80) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **3/4**) | **0.1875** (`[0.219, 0.438, 0.000, 0.219, 0.062]`) | `[10, 3, —, 10, 15]` (**11.00**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `Margin-Guided (-rho_safe)` | `[1, 4, 0, 3, 2]` (**10** / 2.00) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.2125** (`[0.281, 0.438, 0.000, 0.219, 0.125]`) | `[8, 3, —, 10, 13]` (**10.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| `Ours-NoDiversity` ($\sum J_k$) | `[3, 4, 0, 5, 1]` (**13** / 2.60) | **4/5** (80%) | `[2, 2, 0, 2, 2]` (**1.60** / **2/4**) | **0.1813** (`[0.094, 0.438, 0.000, 0.312, 0.062]`) | `[14, 3, —, 7, 15]` (**11.20**) | `0/80` (0.00%) | `1/4` (native_capture) |
| `Ours-v3-SV` (Phase 5 保守版消融) | `[1, 2, 0, 0, 0]` (**3** / 0.60) | **2/5** (40%) | `[2, 3, 0, 0, 0]` (**1.00** / **3/4**) | **0.1719** (`[0.281, 0.578, 0.000, 0.000, 0.000]`) | `[8, 2, —, —, —]` (**12.20**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |
| **`Ours-v3+` (Phase 6 升级)** | `[1, 4, 0, 1, 0]` (**6** / 1.20) | **3/5** (60%) | `[2, 3, 0, 2, 0]` (**1.40** / **3/4**) | **0.2344** (`[0.438, 0.516, 0.000, 0.219, 0.000]`) | `[3, 2, —, 10, —]` (**9.80**) | `0/80` (0.00%) | `2/4` (double_switch, native_capture) |

#### 表 2b：`RAPTOR` 5-Seed 统计检验（`Ours-v3+` vs 全部基线及 `Ours-v3-SV` 消融）

| 对比组 | 确认失效数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | 类别覆盖数 $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | **AUCC** $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | TTFF (越小越优) $\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ |
|---|---:|---:|---:|---:|
| `Ours-v3+` vs `Random` | `0.720` / `0.4048` / `0.5000` | `0.720` / `0.4048` / `0.5000` | `0.720` / `0.2857` / `0.3750` | `0.720` / `0.2857` / `0.3750` |
| `Ours-v3+` vs `Tilt-Guided` | `0.360` / `0.4841` / `0.6250` | `0.480` / `1.0000` / `1.0000` | `0.540` / `0.9286` / `0.5000` | `0.540` / `0.9286` / `0.7500` |
| `Ours-v3+` vs `Margin-Guided (-rho_safe)` | `0.340` / `0.4683` / `0.5000` | `0.480` / `1.0000` / `1.0000` | `0.520` / `1.0000` / `0.7500` | `0.520` / `1.0000` / `0.7500` |
| `Ours-v3+` vs `Ours-NoDiversity` ($\sum J_k$) | `0.300` / `0.3730` / `0.2500` | `0.480` / `1.0000` / `1.0000` | `0.540` / `0.8810` / `0.8750` | `0.540` / `0.8810` / `1.0000` |
| `Ours-v3+` vs `Ours-v3-SV` (保守消融) | `0.600` / `0.6825` / `0.5000` | `0.580` / `0.9206` / `1.0000` | `0.560` / `0.8413` / `0.5000` | `0.580` / `0.7619` / `0.5000` |

---

## 四、`Ours-v3+` 逐种子行为诊断（分桶 / 悬崖临门锁定 / UCB 奖励）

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
