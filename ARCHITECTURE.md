# ARCHITECTURE.md — System & AI Developer Guide

Concise technical reference for developers and AI agents working on this 6-DOF Tricopter control project (`MATLAB/Simulink R2026b`).

---

## 1. Environment & Execution Rules

- **MATLAB Version:** Always use **MATLAB R2026b** (`C:\Program Files\MATLAB\R2026b\bin\matlab.exe`).
- **PowerShell 5.1:** Use `;` instead of `&&` / `||`.
- **Path Safety:** Run `setup_project;` first. **Never** add `legacy/` to the MATLAB path.
- **Batch Test Command:**
  ```powershell
  & "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; run_lqi_sim('nominal', false); run_mpc_sim('nominal', false);"
  ```

---

## 2. Closed-Loop System Flow

All 4 controllers (`LQG`, `LQI`, `Fuzzy PD + LPF`, `MPC`) execute against the **exact same** 16-state nonlinear 6-DOF plant, actuator lag, 12-channel sensor noise, and `Mission_Manager`.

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
- **Controller / Kalman / FSM rate:** `ts = 0.01 s` (`100 Hz`).
- **MPC QP rate:** `T_mpc = 0.02 s` (`50 Hz`, `Np = 35`, 6 move blocks, `MaxIterations = 120`, `ert.tlc` ARM Cortex-M ready).

---

## 3. Module Map & 3-File Controller Contract

| Path | Role |
|---|---|
| `main.m` | Interactive runner (`compare_task` = 3 ctrls, `compare_pbl6` = 4 ctrls, single, `benchmark`, `thesis_export`) |
| `plant/tricopter_params.m` | **Single Source of Truth** (`m = 1.5 kg`, `L = 0.29 m`, `Ix=Iy=0.018137`, `Iz=0.036274`, `alpha_trim ≈ 2.37°`) |
| `plant/tricopter_linear_model.m` | 12-state continuous `(A, B)` and ZOH discrete `(Ad, Bd)` hover linearization |
| `plant/add_tricopter_6dof_plant.m` | Shared 16-state 6-DOF Newton–Euler + Y-frame Mixer + BLDC (`25 ms`) & Servo (`30 ms`) lag |
| `plant/add_mission_manager.m` | `Mission_FSM` (`Mode 0`: passthrough, `Mode 1`: setpoint, `Mode 2`: circle + `Stop Simulation`) |
| `controllers/<name>/` | Strictly 3 files: `design_<name>.m`, `build_tricopter_<name>_model.m`, `run_<name>_sim.m` |
| `utils/` | `plot_compare_results.m`, `animate_tricopter_3d.m`, `evaluate_metrics.m`, `compute_energy.m`, `ensure_fresh_models.m` |

### Required `sim_data` Fields (returned by `run_<name>_sim`)
`controller`, `scenario`, `task_type`, `traj_info`, `t`, `t_complete`, `mission_completed`, `x_ref`, `x_true`, `u_sat`, `u_raw`, `w_rotors`, `alpha_actual`, `has_kalman`, `x_hat`, `track_idx`, `energy`.

---

## 4. Non-Negotiable Physics & Simulink Invariants

1. **Single Source of Truth:** Read all constants from `tricopter_params()`. Never hardcode mass/inertia elsewhere.
2. **Tail Yaw Sign Coupling:** Tail rotor at `rx = -L` with `+alpha` creates `+Y` force (`B(8,4) > 0`) and **negative** yaw torque (`B(12,4) < 0`). Keep `C0(4) < 0` in decentralized Fuzzy Yaw.
3. **Body-Frame $R_z(\psi)^T$ Rotation:** XY position/velocity/integral errors in `LQG`, `LQI`, and `MPC` rotate into body heading frame via $R_z(\psi)^T$ (and `Kalman_Step_16` scales `g_eff = max(0.2*g, g + dT/m)`).
4. **Observer Saturation Consistency:** Always feed **`u_sat`** (never `u_raw`) to Kalman `Bd` inputs. `LQI` uses Back-Calculation Anti-Windup (`T_aw = 0.2 s`).
5. **Fuzzy Isolation:** `Tricopter_Fuzzy_PD.slx` is 100% model-free (`has_kalman = false`) with discrete PT1 LPFs (`LPF_Error`, `LPF_XY`).
6. **12-Channel Noise Independence:** Pass `Cov = noise_cov` (`1×12`) with `seed = 23341 + (0:11)` to `Band-Limited White Noise`.
7. **Time Vector Integrity:** Always use `out.x_true.Time(:)` (not `out.tout`) because the plant integrates at `ts/5` while loggers sample at `ts`.
8. **Stateflow Port Breaking:** In feedback loops (`Integrator` / `Unit Delay`), explicitly set `Stateflow.Data.Props.Array.Size` and `DataType` (`boolean`/`double`).

---

## 5. Metrics & Design Notes

- **Why `ts` shows `NaN`:** In Task 1 (`Step Hover`), `LQG` and `Fuzzy PD` lack integral/disturbance estimation, leaving a steady-state offset on `Y` beyond the `±2%` band (`ess_Y = 0.0346 m` for LQG). In Task 2 (`Circle`), `tr/ts/POT` are `NaN` for all controllers because start and end targets are both `[0, 0, 0]`.
- **Adding a New Controller (4 Steps):**
  1. Create `controllers/<new>/` with `design_<new>.m`, `build_tricopter_<new>_model.m`, `run_<new>_sim.m`.
  2. Register `'Tricopter_<NEW>'` in `utils/ensure_fresh_models.m`.
  3. Add line style in `utils/plot_compare_results.m`.
  4. Wire `<new>` into `setup_project.m`, `main.m`, and `benchmark/compare_controllers.m`.
