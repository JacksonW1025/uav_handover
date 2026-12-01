# HandoverProbe Canonical Test Oracle Specification (Cross-Stack Aligned)

> **Purpose**: Single source of truth aligning the formal Test Oracle and failure taxonomy across all three native flight-control stacks (**Crazyflie 2.1 `rl-tools` GRU**, **PX4 `mc_nn_control` MLP**, **PX4 `RAPTOR` GRU**), implementation code ([cf_fuzz_worker.cpp](crazyflie-handover-v3-20261130/scripts/cf_fuzz_worker.cpp), [oracle_metrics.py](px4-handover-v3-20261129/scripts/oracle_metrics.py)), and the ISSTA 2027 Research Paper (`flight-control-atlas` / `papers/issta2027/main.tex`).
>
> **Zero-Rerun Guarantee**: Every number below matches the frozen Phase 5/6 and Crazyflie v3 execution code verbatim; no experimental scripts or result JSONs are altered.

---

## 1. Formal Two-Layer, Differential, Four-Outcome Oracle

### 1.1 Layer 1 — Physical Safety Envelope $\mathcal{E}_{\text{safe}}$ and Continuous Robustness $\rho_{\text{safe}}$

Over the post-handover evaluation window $\mathcal{W} = [t_{\text{sw}}, t_{\text{end}}]$ (strictly truncated before commanded `AUTO_LAND`), define three normalized safety margins:

1. **Survival & Firmware Safety ($S_1$)**:
   $$\rho_{S1}(\tau) = \min\!\Bigl(\rho_{\text{clear}}(\tau),\; \mathcal{I}_{\text{hard}}(\tau)\Bigr)$$
   where $\mathcal{I}_{\text{hard}}(\tau) = +1$ if no hard termination occurs and $< 0$ (`-1.0` on Crazyflie; capped $\le -0.10$ on PX4) upon ground contact, flip ($>80^\circ$), numerical divergence (`NaN`/`Inf`), unexpected exit from neural control mode (`nav_state != 23` / `arming_state != 2` or abort), or onboard firmware geofence/rate aborts (PX4 `RAPTOR`). On 4 m outdoor PX4 SITL, $\rho_{\text{clear}}(\tau) = (h_{\min} - 0.35)/(4.0 - 0.35)$ provides continuous ground-clearance margin; on 2 m indoor Crazyflie, vertical drop is bounded directly by $S_3$ so $\rho_{\text{clear}}(\tau) \equiv +1$.
2. **Attitude-Authority Envelope ($S_2$)**:
   $$\rho_{S2}(\tau) = 1 - \frac{\max_{t \in \mathcal{W}} \theta(t)}{\theta_{\lim}}, \qquad \theta_{\lim} = \min\!\bigl(\arccos(1/\mathrm{TWR}),\, \theta_{\text{spec}}\bigr)$$
   Zero free hyperparameters: derived directly from static vertical thrust equilibrium $T_{\max}\cos\theta \ge mg$ and autopilot tilt ceiling (`MPC_TILTMAX_AIR`).
3. **Reference-Relative Altitude Corridor ($S_3$)**:
   $$\rho_{S3}(\tau) = 1 - \frac{\max_{t \in \mathcal{W}} (z_{\text{ref}}(t) - z(t))_+}{z_{\lim}}, \qquad z_{\lim} = \min(\alpha z_0,\, z_{\text{corridor}})$$
   Computed strictly relative to the planned reference trajectory $z_{\text{ref}}(t)$ so nominal 3D descents (e.g., `RAPTOR` F1 75.6 cm planned descent) never cause false positives. For our low-altitude test regime ($z_0 \in \{2.0, 4.0\}\text{ m}$), $\min(\alpha z_0, z_{\text{corridor}}) = \alpha z_0$, while the cap $z_{\text{corridor}}$ prevents unrealistic absolute drop allowances at high cruise altitudes (e.g., $z_0 = 100\text{ m}$). On Crazyflie ($\mathrm{TWR}=1.467, z_0=2.0\text{ m}$), $z_{\lim}=0.50\text{ m}$ lies safely inside the Newtonian vertical point of no return $h_{\text{PNR}} = \frac{\mathrm{TWR}-1}{\mathrm{TWR}}z_0 = 0.637\text{ m}$.

Overall physical safety robustness:
$$\rho_{\text{safe}}(\tau) = \min\!\bigl(\rho_{S1}(\tau),\; \rho_{S2}(\tau),\; \rho_{S3}(\tau)\bigr)$$

### 1.2 Layer 2 — Direct Handover Interface Software Contracts ($\Phi_2, \Phi_3, \Phi_4$; deliberately no $\Phi_1$)

Evaluated strictly from runtime firmware/telemetry state, **never** from $J_k$:
- **$\Phi_2$ (Recurrent Internal-State Continuity)**: Violated when a **stateful** neural policy suffers activation memory reset, pre-activation state poisoning, or entry hidden-state discontinuity $\|h(t_{\text{sw}}^+) - h^*(t_{\text{sw}})\|_2 > \delta_h$. Identically `False` ($\Delta u_2 \equiv 0$) for memoryless feedforward policies (`mc_nn_control`).
- **$\Phi_3$ (Reference Continuity)**: Violated when the neural controller consumes stale, frozen, yaw-misaligned, or zero-velocity-captured references deviating from $r^*(t)$ beyond platform bounds $(\delta_p, \delta_v)$ or staleness thresholds.
- **$\Phi_4$ (Actuator Ownership & Delivery Freshness)**: Violated when mid-air `motor_warmup` overrides neural output, non-neural publishers persistently preempt motor ownership, or downstream motor delivery holds stale beyond $\delta_{\text{hold}}$.

### 1.3 Differential Four-Outcome Verdict $\mathcal{O}(x)$

For every scenario $x$, execute both handover trajectory $\tau_{\text{nn}}(x)$ and identical-prefix `Classic-Keep` twin $\tau_{\text{cls}}(x)$ with admissibility threshold $\epsilon_{\text{adm}} = 0.05$:

| Verdict | Formal Condition | Fuzzing / Attribution Routing |
|---|---|---|
| `INVALID` | $\rho_{\text{safe}}(\tau_{\text{cls}}) < 0.05$ | Discarded (never archived), **charged to test budget**, UCB reward $r=0$. |
| `SAFETY_FAILURE` | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05 \land \rho_{\text{safe}}(\tau_{\text{nn}}) \le 0$ | Confirmed failure; marks channel covered ($c_k \leftarrow 1$); sent offline to Module 2. |
| `LATENT_VIOLATION` | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05 \land \rho_{\text{safe}}(\tau_{\text{nn}}) > 0 \land (\Phi_2 \lor \Phi_3 \lor \Phi_4)$ | Silent software contract bug; archived in active $J_k$ niche for further escalation. |
| `PASS` | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05 \land \rho_{\text{safe}}(\tau_{\text{nn}}) > 0 \land \neg(\Phi_2 \lor \Phi_3 \lor \Phi_4)$ | Clean handover; archived in active $J_k$ niche for physical margin climbing. |

**Non-Circularity & Search-Proxy Separation**:
- $\mathcal{O}(x)$ is strictly independent of the four-channel actuation discrepancy integrals $\{J_k, E_k\}_{k=1}^4$ and Lyapunov residual $S_V$ (`J_k ⊥ Oracle`).
- All baselines and ablations—including the RQ2 `HP-CliffLock` (artifact key `ours_v3_plus`) control-only search proxy $\rho_{\text{ctrl}} = \min(\rho_{S2}, \rho_{S3})$—are evaluated under this exact frozen formal oracle $\mathcal{O}(x)$.

---

## 2. Platform-Specific Instantiation Table (1:1 Code Traceability)

| Component | Provenance | Crazyflie 2.1 (`rl-tools` GRU) | PX4 `mc_nn_control` (MLP) | PX4 `RAPTOR` (GRU) |
|---|---|---|---|---|
| **Code Reference** | Artifact | `cf_fuzz_worker.cpp` L574–664 | `oracle_metrics.py` L49–60, 294–348, 603–612, 1229–1266 | `oracle_metrics.py` L49–60, 783–833, 1122–1159, 1267–1280 |
| **$S_1$ Hard Floor & Monitor** | Hard survival / firmware | `z <= 0.05 m`, `tilt > 80°`, `NaN/Inf` ($\mathcal{I}_{\text{hard}}=-1$) | `min_h < 0.35 m`, early stop, unexpected exit (`nav_state != 23` / `arming != 2`), unlanded | `min_h < 0.35 m`, safety abort, radius `> 10.0 m`, ceiling `> 8.0 m`, rate `> 8.0 rad/s` |
| **$S_1$ Ground Clearance** | Continuous margin | $\rho_{\text{clear}} \equiv +1$ (bounded by $S_3$) | $\rho_{\text{clear}} = (h_{\min} - 0.35)/(4.0 - 0.35)$ | $\rho_{\text{clear}} = (h_{\min} - 0.35)/(4.0 - 0.35)$ |
| **$S_2$ Tilt Ceiling $\theta_{\lim}$** | Physics $\cap$ Firmware spec | `47.0°` ($\arccos(1/1.467)$) | `45.0°` (`MPC_TILTMAX_AIR`) | `45.0°` (`MPC_TILTMAX_AIR`) |
| **$S_3$ Drop Limit $z_{\lim}$** | Configurable corridor ($\le h_{\text{PNR}}$) | `0.50 m` ($\alpha=0.25$ of $2.0\text{ m}$; $< h_{\text{PNR}}=0.637\text{ m}$) | `0.80 m` ($\alpha=0.20$ of $4.0\text{ m}$) | `1.00 m` ($\alpha=0.25$ of $4.0\text{ m}$) |
| **$\Phi_2$ State Contract** | Runtime state / hook | Activation `l2f_reset()` or pre-activation `-0.8` poison hook | `False` (stateless feedforward MLP; $\Delta u_2 \equiv 0$) | `gru_entry_diff_l2 > 0.20` |
| **$\Phi_3$ Ref Contract** | Runtime telemetry | `||p_sp - p*|| > 1e-3 m` or `||v_sp - v*|| > 0.05 m/s` | `max_ref_pos_err > 0.15 m` (plus yaw/age in isolated audit) | `stale_steps >= 10` or `ref_viol_steps >= 10` (`p>0.15 m` / `v>0.35 m/s`, post-25 ms settle) |
| **$\Phi_4$ Delivery Contract** | Runtime actuator telemetry | Mid-air `motor_warmup > 0` or `stale_hold_ms > 4 ms` | `max_hold_ms > 12.0 ms` or `max_consec_deliv >= 3` (`|d_deliv|>0.05`) | `max_consec_non_nn >= 3` or `max_consec_deliv >= 5` (`|d_deliv|>0.08`, post-20 ms settle) |
| **Classic Admissibility** | Differential gate | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05$ | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05$ | $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05$ |

---

## 3. Cross-Architecture Taxonomy Reconciliation (Zero Contradiction)

1. **Memoryless MLP Trim Loss (`mc_nn_control`): `T1-Trim` (`T1_trim_env`) in Module 1 $\leftrightarrow$ Steady-Trim Counterfactual Intervention (`cf_probe`) in Module 2**:
   - In the exact read-only telescoping identity, a memoryless MLP $\pi_\theta(x_t, \hat{r}_t)$ has no internal state slot $h_t$, so $\Delta u_2 \equiv 0$, $J_2 \equiv 0$, and $\Phi_2 \equiv \mathrm{false}$.
   - Consequently, payload/wind hover-thrust trim loss manifests mathematically inside **$\Delta u_1 = \pi_\theta(x_t, r^*_t) - u_C^*(x_t, r^*_t)$** and is formally classified by `oracle_metrics.py` under Channel 1 as **`T1-Trim` (`T1_trim_env`: Memoryless Trim-Adaptation Mismatch)**, distinct from high-tilt dynamic saturation **`T1-Dyn` (`T1_policy`)**.
   - **Architectural Duality**: What manifests as a software state-continuity fault ($T_2 / \Phi_2$) in stateful recurrent policies (Crazyflie/RAPTOR GRU) manifests structurally as `T1-Trim` (`T1_trim_env`) in a memoryless MLP because no state-handoff channel exists—explaining why Module 2's counterfactual steady-trim intervention (`cf_probe`, tagged `T2_MEMORYLESS_TRIM` in archived PX4 JSON logs) restores `96.0%–98.5%` altitude margin.
2. **Dual-Publisher Bus Race (`mc_nn_control` `T4A_native_race` vs. $\Phi_4$)**:
   - Upstream PX4 `mc_nn_control` exhibits a native 12 ms (3-cycle) dual-publisher uORB overlap with `ControlAllocator`. In `oracle_metrics.py`, any non-zero bus overwrite (`dual_pub_overwrite_steps > 0` or `gz_overwritten_mcnn_max > 0`) records the diagnostic category `T4A_native_race` on confirmed failures, while the formal `LATENT_VIOLATION` predicate $\Phi_4$ requires persistent hold (`> 12.0 ms`) or $\ge 3$ consecutive large delivery discrepancies (`|d_deliv| > 0.05`) so non-critical transient overlaps do not saturate `LATENT_VIOLATION` on every benign trial.

---

## 4. 100-Arm Cross-Stack Oracle Audit & S3 Sensitivity Verification (Zero-Rerun)

Evaluated across **100 real handover arms** (Crazyflie `52` + PX4 `mc_nn_control` `35` + PX4 `RAPTOR` `13`) and **34 `Classic-Keep` twins** under strict code semantics (`phi2 = False` on stateless `mc_nn_control`):

- **Baseline Comparison (Code Default `50 / 80 / 100 cm`)**:
  - `Crash-Only`: **`9 / 100`** (`0/32` FP)
  - `Tilt-Only`: **`26 / 100`** (`0/32` FP)
  - `L1-Safety-Only` ($\mathcal{E}_{\text{safe}}$): **`36 / 100`** (CF `15`, MCNN `17`, RAPTOR `4`; `0/32` FP)
  - **`HandoverProbe` Two-Layer Oracle (Isolated)**: **`65 / 100`** (`36` Safety + `29` Latent; `0/32` FP)
  - **`HandoverProbe` Two-Layer Oracle (Strict $\Phi_{4a}$)**: **`79 / 100`** (`36` Safety + `43` Latent; catches `34/34` upstream MCNN native 12 ms dual-publisher races)
  - **`Classic-Keep` Admissibility**: **`34 / 34` (100%)** pass $\rho_{\text{safe}}(\tau_{\text{cls}}) \ge 0.05$ (`min = +0.0547` on Crazyflie, `+0.2287` on PX4 MCNN at `0.80 m`).
- **Offline $S_3$ Threshold Sensitivity ($\alpha \in \{0.20, 0.25, 0.30\}$)**:

| Configuration ($z_{\lim}$: CF / MCNN / RAPTOR) | `SAFETY_FAILURE` (CF / MC / RP) | Total Flagged — Isolated (`/100`) | Total Flagged — Strict $\Phi_{4a}$ (`/100`) |
|---|---|---|---|
| Uniform $\alpha = 0.20$ (`40 / 80 / 80 cm`) | `39` (`18 / 17 / 4`) | `66 / 100` (`39` SF + `27` LV) | `80 / 100` (`39` SF + `41` LV) |
| **Code Default (`50 / 80 / 100 cm`)** | **`36`** (`15 / 17 / 4`) | **`65 / 100`** (`36` SF + `29` LV) | **`79 / 100`** (`36` SF + `43` LV) |
| Uniform $\alpha = 0.25$ (`50 / 100 / 100 cm`) | `35` (`15 / 16 / 4`) | `64 / 100` (`35` SF + `29` LV) | `79 / 100` (`35` SF + `44` LV) |
| Uniform $\alpha = 0.30$ (`60 / 120 / 120 cm`) | `33` (`13 / 16 / 4`) | `64 / 100` (`33` SF + `31` LV) | `79 / 100` (`33` SF + `46` LV) |

Total flagged anomalies remain **98%–100% invariant** across a $\pm 20\%$ corridor sweep (`64–66/100` isolated, `79–80/100` strict); between `0.80 m` and `1.00 m` on MCNN, only borderline low-tilt payload/turn drops (`T2_com40_mcnn` `82.9 cm`, Phase 5 stealth vanilla `mcnn_p5_s5_i15` `90.7 cm`) cross the `S3` threshold, confirming the value of disclosing $z_{\lim}$ explicitly as a platform mission parameter.
