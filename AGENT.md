# AGENT.md — Engineering Guide for `PBL5_Remake` (Tricopter Control Project)

This document defines the architecture, non-negotiable physics/control invariants, and verification workflow for AI coding agents and contributors working on `PBL5_Remake`.

---

## 1. Environment & MATLAB Execution Rules

- **MATLAB Release:** Always use **MATLAB R2026b** explicitly (never bare `matlab`, which resolves to R2022a on system `PATH`):
  - Executable: `C:\Program Files\MATLAB\R2026b\bin\matlab.exe`
- **Windows PowerShell 5.1:** Do not use `&&` or `||`; use `;` and check `$LASTEXITCODE`.
- **Standard Batch Invocation:**
  ```powershell
  & "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; run_lqi_sim('nominal', false);"
  ```

---

## 2. Repository Structure & Module Contract

```text
PBL5_Remake/
├── main.m                           # Clean RUN_MODE entry point for desktop users
├── setup_project.m                  # Adds active modules to path (NEVER adds legacy/)
├── docs/
│   └── THESIS_GUIDELINES.md         # Rules for Fuzzy PD design, grouping & thesis plots
├── plant/
│   ├── tricopter_params.m           # Single source of truth for physical/rotor/actuator/noise params
│   ├── tricopter_linear_model.m     # 12-state continuous & ZOH discrete hover models (for synthesis)
│   ├── add_mission_manager.m        # Closed-loop FSM for round-trip Task 1/Task 2 + Stop Simulation
│   ├── generate_reference_trajectory.m # Step reference builder for legacy Suite A/B scenarios
│   └── add_tricopter_6dof_plant.m   # Shared 16-state 6-DOF Nonlinear + Y-frame Mixer + BLDC/Servo lag
├── controllers/
│   ├── lqi/                         # design_lqi.m, build_tricopter_lqi_model.m, run_lqi_sim.m
│   ├── lqg/                         # design_lqg.m, build_tricopter_lqg_model.m, run_lqg_sim.m
│   ├── fuzzy/                       # build_fuzzy_fis.m, design_fuzzy.m, build_tricopter_fuzzy_model.m, run_fuzzy_sim.m
│   └── mpc/                         # design_mpc.m, build_tricopter_mpc_model.m, run_mpc_sim.m
├── models/                          # Programmatically generated .slx models (R2026b, ert.tlc)
│   ├── Tricopter_LQI.slx
│   ├── Tricopter_LQG.slx
│   ├── Tricopter_Fuzzy_PD.slx       # Model-free 49-rule Sugeno Cascaded Fuzzy PD + PT1 LPF (no Kalman)
│   └── Tricopter_MPC.slx            # Offset-free move-blocked Constrained Linear MPC + 16-state observer
├── utils/
│   ├── ensure_fresh_models.m        # Auto-closes stale in-memory .slx models updated on disk
│   ├── evaluate_metrics.m           # Table 1.3 step & 3D trajectory metrics
│   ├── compute_energy.m             # Mechanical & electrical power/energy consumption
│   ├── apply_thesis_style.m         # A4 light publication theme & 300-DPI PNG exporter
│   ├── plot_tricopter_results.m     # Smart English thesis plots ('thesis') & full ('diagnostic')
│   └── animate_tricopter_3d.m       # Minimalist 3D wireframe Y-frame visualizer (1x3 / 2x2)
├── benchmark/
│   ├── compare_controllers.m        # Unified 4-controller benchmark (LQG, LQI, Fuzzy PD + LPF, MPC)
│   └── export_thesis_figures.m      # Exports 24 English 300-DPI PNGs to figures/
├── legacy/                          # Archived PBL4/PBL5 originals (NEVER add to MATLAB path)
└── Thuyết minh/main_report.docx     # Thesis/report document (DO NOT modify programmatically)
```

### Controller Module Contract
Every controller `<name>` under `controllers/<name>/` MUST follow the 3-file contract:
1. `design_<name>(...)` — returns `ctrl` struct (`K_x/K_i`, observer matrices if model-based, gains). Model-free controllers (e.g., Fuzzy PD) MUST NOT depend on `(Ad, Bd)`.
2. `build_tricopter_<name>_model()` — programmatically builds `models/Tricopter_<NAME>.slx` (`ode4`, `FixedStep = 'ts/5'`, `ert.tlc`, `ARM Compatible->ARM Cortex-M`) and saves it cleanly.
3. `run_<name>_sim(...)` — runs via `Simulink.SimulationInput` (never polluting base workspace), normalizes timeseries against `out.x_true.Time(:)`, sets `has_kalman` explicitly, evaluates `evaluate_metrics(...)`, and optionally calls `plot_tricopter_results(...)`.

---

## 3. Non-Negotiable Physics & Control Invariants

1. **Single Source of Truth:** All parameters MUST come from `tricopter_params()` (`m = 1.5 kg`, `L = 0.29 m`, `Ix = Iy = 0.018137`, `Iz = 0.036274`, `kF = 1.3e-5`, `kM = 1.56e-7`, `w_min = 100`, `w_max = 880`, `tau_motor = 0.025`, `tau_servo = 0.030`, `ts = 0.01 s`, `u_min/u_max`, `sig_meas`, `p.nl_vec`). Never hardcode stale `m = 0.85` or `m = 1.2`.
2. **Physical Tail Rotor Yaw Sign & 6-DOF Mixer:** Tail rotor at $r_x = -L$ producing lateral thrust $+F_{\text{tail}}\sin\alpha$ along $+y$ creates negative yaw torque $\tau_z = -L F_{\text{tail}}\sin\alpha$:
   - Linear `B` matrix: `B(8,4) = +F_hover_tail / m` and **`B(12,4) = -(F_hover_tail * L) / Iz`** (opposite signs).
   - Decentralized SISO controllers (e.g., Fuzzy Yaw channel `C0(4)`) MUST use negative gain (`C0(4) < 0`) to match `-B(12,4)`.
   - All `MATLAB Function` blocks in feedback loops (`add_tricopter_6dof_plant.m`, `LPF_Error` in `Tricopter_Fuzzy_PD.slx`) MUST declare fixed port dimensions via `Stateflow.Data.Props.Array.Size` to avoid circular dimension inference at `Integrator` / `Unit Delay` loops.
3. **Fuzzy Module Rules (`docs/THESIS_GUIDELINES.md`):**
   - Fuzzy stays **100% model-free** (`Tricopter_Fuzzy_PD.slx` contains zero Kalman blocks, `has_kalman = false`), with discrete 1st-order **PT1 LPF** blocks (`LPF_Error` with `tau_f_lpf = [0.08; 0.03; 0.03; 0.05] s` and `LPF_XY` with `tau_f_xy_lpf = [0.12; 0.12] s`; pass `tau_f = 0` via `'fuzzy_pd'` mode for unfiltered diagnostic checks).
   - Four active controllers are integrated (`LQG`, `LQI`, `Fuzzy PD + LPF`, `MPC`) on the identical 16-state 6-DOF plant and `Mission_Manager`.
4. **MPC Module Architecture (`controllers/mpc/`):**
   - Offset-free **closed-loop paradigm** constrained linear MPC (`T_mpc = 0.02 s` [50 Hz], `Np = 35` [0.70 s], 6 move blocks `[1 1 2 3 4 5]` spanning 16 steps = `0.32 s`, `n_z = 27`, `n_ineq = 143`) solved via warm-started `mpcActiveSetSolver` (`UseHessianAsInput = false`, `MaxIterations = 120`, `ert.tlc`-compatible).
   - Hard amplitude limits `u_min <= u_{k_b} <= u_max` (block starts `[0 1 2 4 7 11]`, strictly feasible for all `dx0`), plus 3 decoupled non-negative slacks for slew-rate (`du_max = [6.0; 0.55; 0.55; 7 deg]`), Roll/Pitch envelope (`att_max = 20 deg`), and yaw-rate (`r_max = 3.2 rad/s`).
   - 16-state disturbance-augmented discrete Kalman predictor at `ts = 0.01 s` (`[x(12); d_a(4)]`, `d_a = [d_ax; d_ay; d_az; d_rdot]`, driven by `u_sat` with thrust-scaled Yaw tilt compensation `g_eff = g + dT/m`).
   - Explicit `Stateflow.Data.DataType` (`boolean` on `iA_prev`/`iA_out`, `double` on `u_sat`/`u_raw`/`z_hat`/`z_next`) breaks circular type inference at `Delay_iA`/`Delay_uprev`/`Delay_zhat`.
5. **Yaw-Frame $R_z(\psi)^T$ Rotation:** XY position/velocity states and integrals in `LQI_Controller`, `LQG_Controller`, and `MPC_Controller` MUST rotate into body heading frame via $R_z(\psi)^T$ (and back-rotate anti-windup `aw_e(1:2)` via $R_z(\psi)$), with yaw thrust-tilt compensation in the Kalman predictor so 3D tracking remains stable at arbitrary yaw (e.g. `Yaw = 90°`).
6. **Kalman Predictor & Saturation Consistency (LQG / LQI / MPC):**
   - Discrete predictor form: `L_pred = Ad * L_curr`, `A_kalman = Ad - L_pred * Cd`.
   - Always feed **`u_sat`** (never `u_raw`) into the Kalman `Bd` input so observer states do not diverge during actuator saturation.
   - Do not use hardcoded clamps like `|x_i| <= 1.0` on integrators; use **Back-Calculation Anti-Windup** (`T_aw = 0.2 s`, `K_aw = -(1/T_aw)*inv(K_i)`) driven by `u_sat - u_raw`.
   - LQI integral error MUST be computed on measured tracked output (`r - C_track * y_meas`), not `x_hat`, so constant mass/trim disturbances are rejected with zero true steady-state error.
7. **Independent 12-Channel Sensor Noise:** Never pass a scalar `Cov` to `Band-Limited White Noise` feeding a 12-state vector. Always use `Cov = noise_cov` (`1x12`) with `seed = 23341 + (0:11)`.
8. **Time Vector & Logging:** Plant runs at `ode4` step `ts/5 = 0.002 s` while `To Workspace` loggers sample at `ts = 0.01 s`. Always use `out.x_true.Time(:)` (not `out.tout`) as the time vector.
9. **Protected Files:** Do NOT modify `GEMINI.md` or `Thuyết minh/main_report.docx`, and never `addpath` `legacy/`.

---

## 4. Acceptance Criteria (Report Table 1.3) & Verification

For step tracking on nominal linear/hover conditions:
- Settling time (`2%` band): `ts <= 3.5 s`
- Overshoot: `POT <= 5%`
- Steady-state error: `ess <= 2%`
- Tail servo angle: `|alpha| <= 30 deg` (`0.5236 rad`)

Quick verification commands (PowerShell):
```powershell
& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; run_lqi_sim('nominal', false); run_lqg_sim('nominal', false); run_mpc_sim('nominal', false); run_fuzzy_sim('fuzzy_pd_lpf', 'thesis_noisy', false);"
& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; export_thesis_figures(false);"
```
