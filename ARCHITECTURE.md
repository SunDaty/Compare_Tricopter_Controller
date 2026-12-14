# ARCHITECTURE.md — System & Developer Guide

Concise technical reference for developers and AI coding agents working on this 6-DOF Tricopter control benchmark (`MATLAB/Simulink R2026b`).

---

## 1. Closed-Loop System Flow

All 4 controllers (`LQG`, `LQI`, `Fuzzy PD + LPF`, `MPC`) execute against the **exact same** 16-state nonlinear 6-DOF plant, actuator saturation/lag, sensor noise, and closed-loop `Mission_Manager`.

```text
  Ref_Traj ──► Mission_Manager (100 Hz FSM) ──► x_ref (4x1)
                   ▲                                  │
                   │ x_true (ZOH 100 Hz)              ▼
                   │                          Controller Subsystem
                   │                       ┌────────────────────────┐
                   │                       │ LQG / LQI / MPC (Obs.) │
                   │                       │ or Fuzzy PD + LPF      │
                   │                       └──────────┬─────────────┘
                   │                                  │ u_sat (4x1: dT, Mx, My, alpha)
                   │                                  ▼
             x_true (12x1) ◄── 6-DOF Plant (ode4, 500 Hz) + Mixer + BLDC/Servo Lag
                   │
                   └──► + 12-Ch White Noise ──► ZOH_Meas (100 Hz) ──► y_meas ──► Controller
```

- **Plant solver:** Fixed-step `ode4` at `ts/5 = 0.002 s` (`500 Hz`).
- **Controller / Kalman / Mission FSM rate:** `ts = 0.01 s` (`100 Hz`).
- **MPC QP solver rate:** `T_mpc = 0.02 s` (`50 Hz`), wrapped inside an Atomic Subsystem.
- **Target codegen config:** `ert.tlc` (`ARM Compatible -> ARM Cortex-M`).

---

## 2. Module Map

| Path | Role |
|---|---|
| `main.m` | Interactive runner (`compare_task` = 3 ctrls, `compare_pbl6` = 4 ctrls, single modes, `benchmark`, `thesis_export`) |
| `setup_project.m` | Adds active directories to MATLAB path (**never** adds `legacy/`) |
| `plant/tricopter_params.m` | **Single Source of Truth** for mass, inertia, rotor/servo dynamics, saturation bounds, noise, battery |
| `plant/tricopter_linear_model.m` | 12-state continuous `(A, B)` and discrete ZOH `(Ad, Bd)` hover linearization |
| `plant/add_tricopter_6dof_plant.m` | Shared 16-state 6-DOF Newton–Euler + Y-frame Mixer + BLDC (`25 ms`) & Servo (`30 ms`) PT1 lag |
| `plant/add_mission_manager.m` | Closed-loop `Mission_FSM` (`Mode 0`: passthrough, `Mode 1`: setpoint, `Mode 2`: round-trip circle + `Stop Simulation`) |
| `controllers/<name>/` | Strictly 3 files per controller: `design_<name>.m`, `build_tricopter_<name>_model.m`, `run_<name>_sim.m` |
| `models/*.slx` | Generated R2026b Simulink models (`Tricopter_LQG`, `Tricopter_LQI`, `Tricopter_Fuzzy_PD`, `Tricopter_MPC`) |
| `utils/plot_compare_results.m` | Merges 3 or 4 controllers into 3 synchronized 2D comparison windows |
| `utils/animate_tricopter_3d.m` | Minimalist black Y-frame 3D visualizer (`1×3` or `2×2`) with `Time` and `Energy` HUD |
| `utils/evaluate_metrics.m` | Computes `tr`, `ts (±2%)`, `POT`, `ess`, 3D/Radial RMSE, and Table 1.3 pass/fail |
| `utils/compute_energy.m` | Computes rotor shaft + drive (`eta = 0.80`) + tail servo power & 3S LiPo energy (`J`, `mAh`) |
| `utils/ensure_fresh_models.m` | Closes stale in-memory `.slx` diagrams if modified on disk |
| `benchmark/compare_controllers.m` | Runs Suites A, B, C across all 4 controllers |

---

## 3. Controller Module Contract

Every controller under `controllers/<name>/` must follow this 3-file interface:
1. **`design_<name>(...)`** — returns `ctrl` struct (gains, observer matrices if model-based, linear stability margins). Model-free controllers must not read `(Ad, Bd)`.
2. **`build_tricopter_<name>_model()`** — programmatically constructs and saves `models/Tricopter_<NAME>.slx` using `add_tricopter_6dof_plant` and `add_mission_manager`.
3. **`run_<name>_sim(scenario, show_plots, plot_opts)`** — runs via `Simulink.SimulationInput` (never pollutes base workspace), calls `ensure_fresh_models`, aligns vectors to `out.x_true.Time(:)`, and returns `[sim_data, metrics, ctrl]`.

Required `sim_data` fields for `evaluate_metrics`, `compute_energy`, `plot_compare_results`, and `animate_tricopter_3d`:
- `controller`, `scenario`, `task_type`, `traj_info`, `t`, `t_complete`, `mission_completed`
- `x_ref`, `x_true`, `u_sat`, `u_raw`, `w_rotors`, `alpha_actual`
- `has_kalman` (`true`/`false`), `x_hat` (`[]` if model-free), `track_idx`, `energy`

---

## 4. Non-Negotiable Physics & Simulink Invariants

1. **Single Source of Truth:** Read all physical/actuator/noise/battery constants from `tricopter_params()` (`m = 1.5 kg`, `L = 0.29 m`, `Ix = Iy = 0.018137`, `Iz = 0.036274`, `alpha_trim ≈ 2.37°`).
2. **Tail Yaw Sign Coupling:** Tail rotor at `rx = -L` tilting by `+alpha` creates positive lateral force (`B(8,4) > 0`) and **negative** yaw torque (`B(12,4) < 0`). Keep signs opposite in linear/decentralized designs (`C0(4) < 0` in Fuzzy).
3. **Body-Frame $R_z(\psi)^T$ Rotation:** XY position/velocity/integral errors in `LQG`, `LQI`, and `MPC` rotate into body heading frame via $R_z(\psi)^T$ (and `Kalman_Step_16` compensates `g_eff = max(0.2*g, g + dT/m)`).
4. **Observer Saturation Consistency:** Always feed **`u_sat`** (never `u_raw`) to Kalman `Bd` inputs to prevent observer divergence during saturation.
5. **Fuzzy Isolation:** `Tricopter_Fuzzy_PD.slx` contains zero Kalman blocks (`has_kalman = false`) and relies solely on discrete PT1 LPFs (`LPF_Error`, `LPF_XY`).
6. **12-Channel Noise Independence:** Always pass `Cov = noise_cov` (`1×12`) with `seed = 23341 + (0:11)` to `Band-Limited White Noise`.
7. **Time Vector Integrity:** Because the plant integrates at `ts/5` while loggers sample at `ts`, always use `out.x_true.Time(:)` (never `out.tout`).
8. **Stateflow Port Breaking:** In feedback loops (`Integrator` / `Unit Delay`), explicitly set `Stateflow.Data.Props.Array.Size` and `DataType` (`boolean`/`double`) to break circular Simulink type/dimension inference.

---

## 5. Adding a New Controller (4 Steps)

1. Create `controllers/<new>/` implementing `design_<new>.m`, `build_tricopter_<new>_model.m`, and `run_<new>_sim.m`.
2. Register `'Tricopter_<NEW>'` inside `utils/ensure_fresh_models.m`.
3. Add a line style entry in `get_controller_style` inside `utils/plot_compare_results.m`.
4. Wire `<new>` into `setup_project.m`, `main.m`, and `benchmark/compare_controllers.m`.

---

## 6. Execution & Verification (Windows PowerShell)

Always invoke **MATLAB R2026b** explicitly (avoid bare `matlab` if an older version is on `PATH`):
```powershell
& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; run_lqi_sim('nominal', false); run_mpc_sim('nominal', false);"
```
