# Compare Tricopter Controllers (6-DOF MATLAB/Simulink)

Modeling, control design, and benchmarking of **4 flight controllers** (**LQG**, **LQI + Back-Calculation Anti-Windup**, **Fuzzy PD + PT1 LPF**, and **Offset-Free Constrained Linear MPC**) on a shared **16-state nonlinear 6-DOF Y-frame Tricopter plant** (`m = 1.5 kg`, `L = 0.29 m`, 3 BLDC rotors + 1 tail tilt servo) in **MATLAB/Simulink R2026b** (`ert.tlc` ARM Cortex-M ready).

For internal architecture, physics invariants, and developer/AI onboarding, see [`ARCHITECTURE.md`](ARCHITECTURE.md).

---

## Controllers Implemented

| Controller | Architecture | Observer / Filter | Key Characteristics |
|---|---|---|---|
| **LQG** | Discrete LQR + Feedforward `M_ref` | 12-state Kalman predictor (`100 Hz`) | Fast response; has steady-state offset under load/tail coupling (no integral action) |
| **LQI (AW)** | Discrete LQI + Back-Calc Anti-Windup (`T_aw = 0.2 s`) | 12-state Kalman predictor (`100 Hz`) | Zero steady-state error, lowest peak power (`161.3 W`), smooth attitude |
| **Fuzzy PD + LPF** | 49-rule Sugeno Fuzzy PD + Outer XY cascade (model-free) | 1st-order discrete PT1 LPF (`no Kalman`) | Zero model dependency; LPF suppresses 12-channel sensor noise chattering |
| **MPC** | Offset-Free Constrained Linear MPC (`50 Hz` QP, `Np = 35`, move blocking) | 16-state disturbance-augmented Kalman (`100 Hz`) | Fastest constraint-safe tracking (`|φ|, |θ| <= 20°`), disturbance & windup rejection |

---

## Quick Start (`main.m`)

### Prerequisites
- **MATLAB & Simulink R2026b**
- Toolboxes: **Control System Toolbox**, **Fuzzy Logic Toolbox**, **Model Predictive Control Toolbox** (and **Embedded Coder** optional for `ert.tlc` code generation).

### Running Interactive Simulations
1. Open [`main.m`](main.m) in MATLAB R2026b.
2. Configure the top-level switches and click **Run**:

| Parameter / Mode | Options | Description |
|---|---|---|
| `TASK_ID` | `1` / `2` | `1`: Step setpoint hover `[1, 1, 1, 0.5]` · `2`: Round-trip circle (`Z = 2 m, R = 1.5 m`) with auto-stop at origin |
| `NOISE_ENABLE` | `false` / `true` | Toggle independent 12-channel white sensor noise |
| `FUZZY_USE_LPF` | `true` / `false` | Enable/disable PT1 low-pass filters on `Fuzzy PD` |
| `RUN_MODE = 'compare_task'` | *(default, alias `'compare'`)* | Compare **3 controllers** (`LQG`, `LQI`, `Fuzzy PD + LPF`) in 3 unified 2D windows + `1×3` 3D animation |
| `RUN_MODE = 'compare_pbl6'` | | Compare all **4 controllers** (`LQG`, `LQI`, `Fuzzy PD + LPF`, **MPC**) in 3 unified 2D windows + `2×2` 3D animation |
| `RUN_MODE = 'lqg'` / `'lqi'` / `'fuzzy'` / `'mpc'` | | Run a single controller for the selected task |
| `RUN_MODE = 'benchmark'` | | Run full benchmark suites (`Suites A, B, C`) in console & plots |
| `RUN_MODE = 'thesis_export'` | | Export 24 publication-grade 300-DPI PNGs into `figures/` |

### Running Headless via PowerShell (Batch Mode)
```powershell
& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; compare_controllers(false);"
```

---

## Simulation Results

### Task 1 — Step Setpoint Hover (`[1, 1, 1, 0.5]` at `t = 1.0 s`, Ideal)

![Task 1 Step Hover Comparison](assets/task1_setpoint_compare.png)

| Controller | Table 1.3 | Settling Time `ts` (`±2%`) `[X, Y, Z, Yaw]` (s) | 3D RMSE (m) | Energy `E_elec` (J) | Peak Power (W) |
|---|:---:|---|---:|---:|---:|
| **LQG** | `FAIL` *(Y)* | `2.49, NaN, 2.05, 1.07` | `0.4273` | `1373.8` | `251.3` |
| **LQI (AW)** | **`PASS`** | `3.40, 3.39, 3.03, 2.70` | `0.5850` | **`1363.1`** | **`161.3`** |
| **Fuzzy PD + LPF** | `FAIL` | `6.94, NaN, 2.60, 1.40` | `0.4358` | `1391.0` | `376.4` |
| **MPC** | **`PASS`** | **`1.99, 1.78, 1.73, 1.23`** | **`0.4222`** | `1374.3` | `265.5` |

### Task 2 — Round-Trip Circle Mission (`Z = 2.0 m, R = 1.5 m`, Auto-Return to Origin)

![Task 2 Round-Trip Circle Comparison](assets/task2_circle_compare.png)

![Task 2 Attitude Angles Comparison](assets/task2_attitude_compare.png)

| Controller | Completion Time *(Ideal / Noisy)* | Energy `E_elec` *(Ideal / Noisy)* | Peak Pitch `|θ|_max` | Peak Power *(Ideal)* |
|---|---|---|---|---|
| **LQG** | **`17.38 s`** / **`17.37 s`** | **`2406.6 J`** / **`2406.9 J`** | `32.67°` *(aggressive tilt)* | `370.5 W` |
| **LQI (AW)** | `22.00 s` / `22.08 s` | `3001.7 J` / `3015.4 J` | **`10.35°`** *(smoothest)* | **`187.2 W`** |
| **Fuzzy PD + LPF** | `18.06 s` / `20.38 s` | `2538.6 J` / `2919.9 J` | `29.96°` | `379.9 W` |
| **MPC** | `17.51 s` / `17.52 s` | `2422.4 J` / `2425.2 J` | `24.97°` *(constrained)* | `383.8 W` |

> **Why `ts` shows `NaN`:** In Task 1, `LQG` and `Fuzzy PD` lack integral/disturbance estimation, leaving a small steady-state offset on `Y` beyond the `±2%` band (`ess_Y = 0.0346 m` for LQG). In Task 2, `tr/ts/POT` are `NaN` for all controllers because start and end positions are both `[0, 0, 0]`.

### Robustness Highlights (Disturbance, Saturation & `Yaw = 90°`)
- **+20% Payload Step Disturbance:** `LQI` (`Z_ess = 0.0006 m`) and `MPC` (`Z_ess = 0.0003 m`) reject constant mass/tail disturbances, while `LQG` drops permanently by `0.3761 m`.
- **Extreme Saturation `[0, 0, 15 m, 5 rad]`:** `MPC` locks peak pitch to `20.73°` (vs `54.77°` for `LQG`) with `Z_ts = 2.31 s`; `LQI` Back-Calculation AW limits pitch to `20.81°`.
- **Yaw = 90° 3D Flight:** Body-frame $R_z(\psi)^T$ decoupling keeps X/Y tracking stable across arbitrary headings (`LQI` & `MPC` pass all 4 channels).

---

## Repository Structure

```text
├── main.m                     # Entry point (RUN_MODE selector for compare, single, benchmark, export)
├── setup_project.m            # Adds active folders to MATLAB path
├── ARCHITECTURE.md            # System architecture, invariants & AI/developer guide
├── assets/                    # Comparison preview PNGs rendered in README
├── plant/                     # Single-source params, 6-DOF nonlinear plant, linear model & Mission_FSM
├── controllers/               # lqg/, lqi/, fuzzy/, mpc/ (3-file contract: design/build/run)
├── models/                    # Auto-generated R2026b Simulink .slx diagrams (ert.tlc)
├── utils/                     # Unified compare plotter, 3D wireframe animator, metrics & energy
└── benchmark/                 # Full quantitative benchmark & thesis figure exporter
```
