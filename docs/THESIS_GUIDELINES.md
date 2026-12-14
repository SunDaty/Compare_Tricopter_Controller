# Quy tắc Thiết kế Fuzzy & Trình bày Đồ thị Chuẩn Thuyết minh

Tài liệu này tổng hợp các quy tắc chuẩn hóa cho mô-đun **Fuzzy PD** và toàn bộ hệ thống **vẽ & xuất đồ thị** của dự án **UAV Tricopter 6-DOF** (`PBL5_Remake`), bám sát Chương 5 trong [Thuyết minh](file:///c:/Users/ADMIN/OneDrive%20-%20The%20University%20of%20Technology/Documents/MATLAB/PBL5_Remake/Thuy%E1%BA%BFt%20minh/main_report.docx).

---

## 1. Quy tắc Chọn & Thiết kế Bộ điều khiển Fuzzy

### 1.1. Tại sao chọn Fuzzy PD (và không dùng Fuzzy P, Fuzzy PID, hay Fuzzy–Kalman)?

| Cấu trúc | Số biến vào & số luật | Đặc tính điều khiển trên Tricopter 6-DOF | Kết luận |
|---|---|---|---|
| **Chỉ Fuzzy (P thuần)** | 1 biến ($e$) $\rightarrow$ 7 luật | Các kênh độ cao và tư thế của UAV có bản chất xấp xỉ tích phân kép ($1/s^2$). Thiếu thành phần đạo hàm $\dot{e}$ gây dao động kéo dài, vọt lố lớn. | **Loại** |
| **Fuzzy PD** | 2 biến ($e, \dot{e}$) $\rightarrow$ $7 \times 7 = 49$ luật | Có tác động giảm chấn sớm nhờ $\dot{e}$, đáp ứng nhanh và độ vọt lố rất thấp ($0\%$ ở môi trường lý tưởng), hoàn toàn **model-free**. | **Chọn làm nền tảng** |
| **Fuzzy PID** | 3 biến ($e, \dot{e}, \int e$) $\rightarrow$ $7^3 = 343$ luật | Bùng nổ tổ hợp luật; nếu tách nhánh `+ I` cộng ngoài dễ gây windup, giảm biên pha và trùng vai trò triệt sai số tĩnh với **LQI**. | **Loại** |
| **Fuzzy–Kalman** | Fuzzy PD + LQE (`Ad, Bd`) | Bộ lọc Kalman phụ thuộc trực tiếp mô hình không gian trạng thái `(Ad, Bd)`, làm mất lợi thế *không phụ thuộc mô hình* của Logic mờ (dễ bị phản biện: *đã có mô hình sao không dùng LQI?*). | **Bỏ khỏi mô-đun Fuzzy** |
| **Fuzzy PD + LPF** *(Cải tiến)* | Fuzzy PD + Lọc PT1 | Giữ nguyên **100% model-free** (không phụ thuộc `Ad, Bd`), lọc thông thấp PT1 rời rạc trên sai lệch (`LPF_Error` & `LPF_XY`) để triệt tiêu *chattering* và giúp hoàn thành Task 1 & Task 2 dưới nhiễu trắng 12 kênh. | **Chọn làm cấu hình chuẩn (4 bộ: LQG, LQI, Fuzzy PD + LPF, MPC)** |

### 1.2. Kiến trúc Fuzzy Sugeno 49 luật, Tầng Ngoài XY & Lọc Thông Thấp PT1 Rời Rạc

- **Tập mờ chuẩn hóa** trên miền $[-1, 1]$ cho $e$, $\dot{e}$ và đầu ra đơn trị $u$ (`tricopter_sugeno_49.fis`):
  `{NB, NM, NS, Z, PS, PM, PB}`, hàm hợp thành `prod`, giải mờ trung bình trọng số `wtaver`.
- **Chuẩn hóa 4 kênh** `[Z, Roll (φ), Pitch (θ), Yaw (ψ)]`:
  - `Ce = [0.60; 0.70; 0.70; 0.70]`
  - `Cd = [0.50; 0.16; 0.16; 0.38]`
  - `C0 = [14.5; 1.40; 1.40; -0.45]` *(dấu âm của kênh Yaw khớp dấu vật lý `B(12,4) < 0` của servo đuôi)*.
- **Tầng ngoài XY tầng bậc (Cascaded XY → Pitch/Roll):** ánh xạ sai số vị trí `(e_xb, e_yb)` qua xoay khung Yaw sang góc nghiêng đặt `θ_ref, φ_ref` (bão hòa `±0.35 rad`) đưa vào bộ Fuzzy PD tầng trong (`Ce_xy = [0.65; 0.65]`, `Cd_xy = [0.85; 0.85]`, `C0_xy = [0.35; -0.35]`).
- **Bộ lọc thông thấp bậc 1 rời rạc (PT1 LPF)** ($\Delta t = t_s = 0.01\text{ s}$):
  $$a_{f,i} = \frac{\tau_{f,i}}{\tau_{f,i} + t_s}, \qquad e_{f,i}[k] = a_{f,i}\, e_{f,i}[k-1] + (1 - a_{f,i})\, e_i[k]$$
  - Chế độ mặc định `'fuzzy_pd_lpf'`: `tau_f = [0.08; 0.03; 0.03; 0.05] s` (vòng trong) và `tau_f_xy = [0.12; 0.12] s` (vòng ngoài XY).
  - Chế độ chẩn đoán không lọc `'fuzzy_pd'`: `tau_f = 0`, `tau_f_xy = 0` ($a_f = 0$, đạo hàm trực tiếp không qua lọc).

---

## 2. Quy tắc Gộp Tín hiệu & Trình bày Đồ thị Chuẩn Thuyết minh

Các quy tắc sau được cài đặt mặc định trong `apply_thesis_style.m` và `plot_tricopter_results.m` (`opts.mode = 'thesis'`, `opts.lang = 'en'`, `opts.angle_unit = 'deg'` — toàn bộ nhãn, tiêu đề, chú giải đồ thị và mô phỏng 3D xuất bằng **tiếng Anh**):

1. **Gộp thông minh theo Tham chiếu Chung (Shared-Reference Auto-Grouping):**
   - **Quỹ đạo XYZ (Hình LQG 5.5, LQI 5.10):** Khi $x_{\text{ref}} \equiv y_{\text{ref}} \equiv z_{\text{ref}}$ (cùng bước nhảy $1\text{ m}$), gộp cả 3 đáp ứng $X(t), Y(t), Z(t)$ vào **1 hệ trục duy nhất** với **1 đường tham chiếu nét đứt đen**. Chỉ tách `2×1` khi biên độ các kênh đặt khác nhau quá 5 lần (ví dụ kịch bản `'saturation'`).
   - **Góc tư thế ($\phi, \theta, \psi$):**
     - Khi $\psi_{\text{ref}} \equiv 0$ (Hình LQG 5.6, Fuzzy 5.21/5.23): gộp cả 3 góc `Roll (φ), Pitch (θ), Yaw (ψ)` trên **1 hệ trục duy nhất** kèm 1 đường `Tham chiếu = 0`.
     - Khi $\psi_{\text{ref}} \neq 0$ (LQI bám 4 kênh hoặc `yaw90`): tự động dùng `2×1` chia sẻ trục thời gian `t` — ô trên gộp `Roll (φ)` & `Pitch (θ)` quanh `0`, ô dưới vẽ `Yaw (ψ)` so với `ψ_ref` để không làm bẹp biên độ nhỏ của Roll/Pitch.

2. **Gộp theo Đơn vị Vật lý (Tín hiệu điều khiển — LQG 5.7, LQI 5.12):**
   - Dùng bố cục **`3×1` chia sẻ trục thời gian `t`** (`linkaxes(..., 'x')`):
     - **Hàng 1:** Lực đẩy bù $\Delta T$ ($\text{N}$) từ điểm lơ lửng $T_{\text{hover}} = mg$.
     - **Hàng 2:** Gộp chung Mô-men Roll & Pitch ($M_x, M_y$) ($\text{N}\cdot\text{m}$) trên cùng 1 trục.
     - **Hàng 3:** Góc nghiêng servo đuôi $\alpha$ ($\text{độ}$) — ghi chú rõ *(tạo mô-men Yaw $M_z$)* trong tiêu đề phụ.

3. **Chống bẹp trục Y (Anti-Squashing Rule):**
   - Không vẽ cứng các đường giới hạn bão hòa `±30°`, `±1.5 N·m`, `±15 N` và đường `u_raw` khi tín hiệu chưa tiến gần giới hạn.
   - Chỉ hiển thị `u_raw` và `yline` giới hạn trên từng kênh khi có bão hòa thực sự ($\max|u_{\text{raw}} - u_{\text{sat}}| > 10^{-4}$) hoặc tín hiệu đạt $\ge 70\%$ ngưỡng giới hạn. Nhờ đó đường cong ở chế độ danh định luôn chiếm rõ 65–80% khung hình.

4. **Khóa tỷ lệ trục Y cho cặp đồ thị đối chứng (Synchronized Y-Scale):**
   - Cặp đồ thị Fuzzy lý tưởng (Hình 5.21) và Fuzzy có nhiễu (Hình 5.23) phải dùng chung giới hạn `z_ylim` và `att_ylim` khi xuất bản báo cáo để người đọc đặt cạnh nhau trong Word thấy ngay sự gia tăng dao động do nhiễu.

5. **Tách bạch dữ liệu Kalman & Chuẩn in ấn A4:**
   - Khi `sim_data.has_kalman == false` (mọi chế độ Fuzzy PD), tuyệt đối **không** vẽ đường ước lượng Kalman hay Figure lỗi ước lượng.
   - Nền trắng tinh (`'w'`), kích thước khung chuẩn A4 (`16 × 9.5–12 cm`), font `Times New Roman` 11 pt, lưới mờ `GridAlpha = 0.22`, xuất **PNG 300 DPI** bằng `exportgraphics`. Bảng màu chọn lọc kết hợp kiểu nét (`-`, `--`, `-.`, `:`) để đọc rõ cả khi in đen trắng.

---

## 3. Bảng Ánh xạ 24 Đồ thị Xuất vào `figures/` & Nhiệm vụ (`Mission_Manager`)

Hệ thống `Mission_Manager` (`plant/add_mission_manager.m`) + `Stop Simulation` hỗ trợ 2 nhiệm vụ đối sánh 4 bộ điều khiển (`LQG`, `LQI`, `Fuzzy PD + LPF`, `MPC`):
- **Task 1 (`setpoint`):** Bám bước nhảy & giữ vị trí tại `[1, 1, 1, 0.5]` (`t_step = 1.0 s`, `T_sim = 10.0 s`) để đo $t_s$ ($\pm 2\%$), POT, $e_{ss}$ và 3D RMSE.
- **Task 2 (`circle`):** Bay thẳng lên độ cao bất kỳ `[0, 0, z_alt]` → ra biên `[R, 0, z_alt]` → bay đủ vòng tròn $360^\circ$ → về tâm `[0, 0, z_alt]` → hạ cánh về `[0, 0, 0]` → ổn định → dừng & ghi nhận `t_complete`.

Sinh tự động toàn bộ 24 hình tiếng Anh (300 DPI) bằng `export_thesis_figures(false)` (hoặc `RUN_MODE = 'thesis_export'` trong `main.m`):

| STT | File xuất (`figures/*.png`) | Nội dung & Bố cục | Vị trí trong Thuyết minh |
|---|---|---|---|
| 1 | `Fig_5_5_LQG_Trajectory.png` | Quỹ đạo gộp `X, Y, Z` + 1 `Reference` (`r = [1,1,1,0.5]`) | Mục 5.4 — Hình 5.5 |
| 2 | `Fig_5_6_LQG_Attitude.png` | `2×1`: `Roll & Pitch` gộp + `Yaw vs ψ_ref` | Mục 5.4 — Hình 5.6 |
| 3 | `Fig_5_7_LQG_Controls.png` | `3×1` tín hiệu điều khiển LQG (`ΔT`, gộp `Mx & My`, `α`) | Mục 5.4 — Hình 5.7 |
| 4 | `Fig_5_10_LQI_Trajectory.png` | Quỹ đạo gộp `X, Y, Z` của LQI (nhiễu 12 kênh) | Mục 5.5.4 — Hình 5.10 |
| 5 | `Fig_5_11_LQI_Attitude.png` | `2×1`: `Roll & Pitch` gộp + `Yaw vs ψ_ref` | Mục 5.5.4 — Hình 5.11 |
| 6 | `Fig_5_12_LQI_Controls.png` | `3×1` tín hiệu điều khiển LQI (`ΔT`, gộp `Mx & My`, `α`) | Mục 5.5.4 — Hình 5.12 |
| 7 | `Fig_5_21_FuzzyPD_Ideal.png` | `2×1`: `Z vs Z_ref` + gộp `Roll, Pitch, Yaw` (lý tưởng, không LPF) | Mục 5.7.2 — Hình 5.21 |
| 8 | `Fig_5_23_FuzzyPD_Noisy.png` | `2×1`: Fuzzy PD dưới nhiễu 12 kênh (cùng thang Y với 5.21) | Mục 5.7.3 — Hình 5.23 |
| 9 | `Fig_5_21_FuzzyPD_LPF_Setpoint.png` | `3×1`: Fuzzy PD + LPF bám Task 1 `[1, 1, 1, 0.5]` lý tưởng | Mục 5.7.2–5.7.4 |
| 10 | `Fig_5_27_Fuzzy_Noise_Comparison.png` | `2×1` đối sánh dưới cùng nhiễu: `Z(t)` & `Mx(t)` (`Fuzzy PD` vs `Fuzzy PD + LPF` vs `LQG` vs `LQI` vs `MPC`) | Mục 5.7.3–5.7.4 |
| 11 | `Fig_Bonus_1_LQI_AntiWindup.png` | Đối sánh LQI bật vs tắt Back-Calc Anti-Windup khi bão hòa | Bổ sung trực tiếp **Mục 5.5.5** |
| 12 | `Fig_Bonus_2_6DOF_Actuators.png` | Tốc độ 3 rotor BLDC (RPM) & góc servo thực `α_actual` từ Mixer 6-DOF | Minh chứng **Plant 6-DOF Mixer** |
| 13 | `Fig_Bonus_3_LQG_vs_LQI_Disturbance.png` | Đối sánh **LQG vs LQI vs MPC** dưới nhiễu tải `+20%` tại `t = 5 s` | Minh chứng khử nhiễu tĩnh |
| 14 | `Fig_Bonus_4_3D_Trajectory_Yaw90.png` | Quỹ đạo bay 3D tĩnh `(X, Y, Z)` xoay mũi `Yaw = 90°` (**LQG, LQI, MPC**) | Nâng tầm **Mục 5.7.5 & Chương 7** |
| 15 | `Fig_Bonus_5_Energy_Comparison.png` | Công suất tức thời `P_elec(t)` & năng lượng `ΔE_elec (J)` của **4 bộ** | Đánh giá **hiệu suất & pin LiPo 3S** |
| 16 | `Fig_Bonus_6_3D_Tricopter_4Controllers.png` | Khung hình 3D Tricopter Y-frame tối giản (`2×2`) cho **4 bộ** (Suite A Noisy) | Trực quan hóa **bay 3D song song** |
| 17 | `Fig_Task1_Linear_Setpoint_Comparison.png` | Task 1 Step Hover `[1, 1, 1, 0.5]`: đối sánh `t_s (±2%)` của **4 bộ** | Kiểm chứng **Task 1** |
| 18 | `Fig_Task1_Setpoint_3D_4Controllers.png` | Task 1: Ảnh chụp 3D Tricopter Y-frame tối giản (`2×2`) cho **4 bộ** | Trực quan **Task 1 3D** |
| 19 | `Fig_Task2_Circle_Flight_Comparison.png` | Task 2 khép kín (`Climb → 360° Circle → Land [0,0,0]` tại `Z = 2.0 m`) của **4 bộ** (Ideal vs Noisy) | Kiểm chứng **Task 2 (Round-trip Circle)** |
| 20 | `Fig_Task2_Circle_3D_4Controllers.png` | Task 2: Ảnh chụp 3D Tricopter Y-frame tối giản (`2×2`) hoàn thành vòng tròn về gốc | Trực quan **bay tròn 3D song song** |
| 21 | `Fig_MPC_1_Trajectory.png` | Quỹ đạo gộp `X, Y, Z` của **MPC** (`r = [1, 1, 1, 0.5]`, `t_step = 1 s`) | **Mục MPC — Đáp ứng vị trí** |
| 22 | `Fig_MPC_2_Attitude.png` | `2×1`: `Roll & Pitch` gộp + `Yaw vs ψ_ref` của **MPC** | **Mục MPC — Góc tư thế** |
| 23 | `Fig_MPC_3_Controls.png` | `3×1` tín hiệu điều khiển **MPC** (`ΔT`, gộp `Mx & My`, `α`) | **Mục MPC — Tín hiệu điều khiển** |
| 24 | `Fig_MPC_4_Saturation_Comparison.png` | `3×1` bão hòa cực đại `[0, 0, 15, 5]`: `Z(t)`, `ΔT(t)`, `θ(t)` (**LQG vs LQI AW vs MPC**) | **Mục MPC — Xử lý ràng buộc QP** |
