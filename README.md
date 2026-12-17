# Compare Tricopter Controllers (6-DOF MATLAB/Simulink)
Design, simulation, and benchmarking of **4 flight controllers** on a shared **16-state nonlinear 6-DOF Y-frame Tricopter plant** in **MATLAB/Simulink**.
---
## Description
- **Unified 6-DOF Benchmark:** All 4 controllers run on the exact same nonlinear Newton–Euler plant, mixer, actuator lag, and 12-channel sensor noise.
- **Programmatic Simulink Build:** `.slx` models are generated cleanly via MATLAB scripts (`ert.tlc` ARM Cortex-M ready).
- **Mission & Energy Evaluation:** Closed-loop finite-state machine (`Mission_FSM`) measures completion time, 3D tracking RMSE, and 3S LiPo energy consumption (`J` / `mAh`).

---

## Controllers Compared

| Controller | Type | Observer / Filter | Key Strength |
|---|---|---|---|
| **LQG** | Optimal LQR + Feedforward | 12-state Kalman | Fast response; steady-state offset under load |
| **LQI (AW)** | LQR + Integral + Anti-Windup | 12-state Kalman | Zero steady-state error, lowest peak power (`161.3 W`) |
| **Fuzzy PD + LPF** | 49-rule Sugeno Fuzzy (model-free) | PT1 Low-Pass Filter | No plant model required; LPF suppresses sensor noise |
| **MPC** | Constrained Linear MPC (`50 Hz` QP) | 16-state Disturbance Kalman | Fastest constraint-safe tracking & disturbance rejection |

---

## RUN

1. Open [`main.m`](main.m) in **MATLAB R2026b** (requires Control System, Fuzzy Logic, and Model Predictive Control Toolboxes).
2. Set `TASK_ID` (`1`: Step Hover, `2`: Round-Trip Circle), `NOISE_ENABLE` (`false`/`true`), and `RUN_MODE`:
   - `'compare_task'` *(default)* — Compare **LQG, LQI, Fuzzy PD + LPF** (3 unified 2D windows + `1×3` 3D animation).
   - `'compare_pbl6'` — Compare all **4 controllers including MPC** (3 unified 2D windows + `2×2` 3D animation).
   - `'lqg'` / `'lqi'` / `'fuzzy'` / `'mpc'` — Run a single controller.
   - `'benchmark'` — Run full quantitative benchmark (`Suites A, B, C`).
3. Click **Run** (or run headless: `& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "setup_project; compare_controllers(false);"`).

---

## Results

### **3D TASK REVIEW**

![Task 1 Setpoint](assets/Fig_Task1_Setpoint_3D_4Controllers.png)
![Task 2 Circle](assets/Fig_Task2_Circle_3D_4Controllers.png)
### Task 1 — Step Setpoint Hover (`[1, 1, 1, 0.5]`, Ideal)

![Task 1 Step Hover Comparison](assets/task1_setpoint_compare.png)

| Controller | Table 1.3 | Settling Time `ts` `[X, Y, Z, Yaw]` (s) | 3D RMSE (m) | Energy (J) | Peak Power (W) |
|---|:---:|---|---:|---:|---:|
| **LQG** | `FAIL` *(Y)* | `2.49, NaN, 2.05, 1.07` | `0.4273` | `1373.8` | `251.3` |
| **LQI (AW)** | **`PASS`** | `3.40, 3.39, 3.03, 2.70` | `0.5850` | **`1363.1`** | **`161.3`** |
| **Fuzzy PD + LPF** | `FAIL` | `6.94, NaN, 2.60, 1.40` | `0.4358` | `1391.0` | `376.4` |
| **MPC** | **`PASS`** | **`1.99, 1.78, 1.73, 1.23`** | **`0.4222`** | `1374.3` | `265.5` |

### Task 2 — Round-Trip Circle (`Z = 2.0 m, R = 1.5 m`, Auto-Return)

![Task 2 Round-Trip Circle Comparison](assets/task2_circle_compare.png)

![Task 2 Attitude Angles Comparison](assets/task2_attitude_compare.png)

| Controller | Completion Time *(Ideal / Noisy)* | Energy *(Ideal / Noisy)* | Max Pitch Angle | Peak Power *(Ideal)* |
|---|---|---|---|---|
| **LQG** | **`17.38 s`** / **`17.37 s`** | **`2406.6 J`** / **`2406.9 J`** | `32.67°` | `370.5 W` |
| **LQI (AW)** | `22.00 s` / `22.08 s` | `3001.7 J` / `3015.4 J` | **`10.35°`** | **`187.2 W`** |
| **Fuzzy PD + LPF** | `18.06 s` / `20.38 s` | `2538.6 J` / `2919.9 J` | `29.96°` | `379.9 W` |
| **MPC** | `17.51 s` / `17.52 s` | `2422.4 J` / `2425.2 J` | `24.97°` | `383.8 W` |

---
