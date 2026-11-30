# Research & Design Decisions – nn-balance-policy

## Summary
- **Feature**: `nn-balance-policy`
- **Discovery Scope**: Extension (thêm chế độ điều khiển vào firmware có sẵn + pipeline train mới dựa trên mô phỏng có sẵn)
- **Key Findings**:
  - Mô phỏng `FwSim` đã chạy **code C thật** của `main.c` (DLL từ `fw_build.py`), vật lý đã khớp log 29/11 + số cân 30/11,
    có độ rơ 1°. Đây là môi trường train đúng nhất có thể; không cần (và không nên) viết lại bộ điều khiển bằng Python.
  - Tốc độ đo 30/11: 5 s mô phỏng mất 3.08 s (≈ 1.6× thời gian thực / tiến trình); khởi tạo FwSim mới 0.16–0.36 s
    (lần đầu 20 s do biên dịch DLL). 44 % thời gian nằm ở `_mpu_sample` (numpy mảng nhỏ) → còn dư địa tăng tốc nếu cần.
  - Máy: 12 lõi, RTX 3050 6 GB, Python 3.12.10, mujoco 4.0.1; **chưa có** torch, gymnasium, stable-baselines3, pytest.
  - Dự án kiểm thử bằng script `check_*.py` / `selftest.py` trả mã thoát (không dùng pytest) → giữ kiểu đó.

## Research Log

### Luồng điều khiển hiện tại (main.c, 30/11)
- **Context**: Mạng thay thế cái gì, lấy tín hiệu ở đâu.
- **Findings**:
  - Ngắt TIM6 1 ms (`CTRL_TS 0.001f`): `Cmd_Poll` → `Mpu6050_Update` (Kalman, `g_angle_deg`, `g_gyro_dps`) →
    `Control_Step` → `Telemetry_Send` (mỗi 2 ngắt).
  - `Control_Step`: rpm 2 bánh (cửa sổ 10 ms + lọc 0.29) → `g_x_m` (count x4, 1980/vòng), `g_v_mps` → bảo vệ (mất MPU,
    nghiêng > 30°) → reset PID khi đổi armed/mode → PID vị trí (`g_pid_pos`, ra góc đặt thêm ±5°) → PID góc (`g_pid_bal`,
    ra rad/s, kẹp `RPM_REF_MAX` 100 rpm) → 2 PID động cơ (rpm → %duty, ff 0.99) → `Motor_Set`.
  - `Motor_Set(id, duty)`: kẹp ±`DUTY_MAX_PCT` 99.9; |duty| < 0.5 → thả trôi; còn lại bù vùng chết
    `mag = 60 + mag × (99.9 − 60)/99.9`. `g_duty1/2` lưu duty **trước** bù vùng chết → miền đầu ra của NN giống PID.
  - `Can_Arm()` chỉ kiểm MPU + góc khi `g_test_mode == TEST_BALANCE`; chế độ khác trả 1 → **phải sửa** cho `TEST_NN`.
  - Bảo vệ nghiêng/mất MPU trong `Control_Step` chỉ áp cho `TEST_BALANCE` → **phải mở rộng** cho `TEST_NN`.
  - Telemetry `status`: bit0 armed, bit1–2 fault (0–3), bit3 auto_arm, **bit4–5 mode (2 bit)**, bit6–7 trống →
    mode 4 cần mở rộng lên 3 bit (bit 4–6). `FAULT_NN = 3` vừa 2 bit.
- **Implications**: NN chèn vào `case TEST_NN` của `Control_Step`; dùng lại bước 1/1b (cảm biến) và `Motor_Set`.

### Mô phỏng (sim_mujoco)
- **Findings**:
  - `fw_build.py` ghép các khối USER CODE PTD, PD, PV, 0, 2, 3, 4 (không có khối `Includes`), `-I firmware/` chỉ có
    `hal_stub.h`; mã băm để biên dịch lại chỉ gồm `main.c`, `main.h`, `hal_stub.h`, `fw_build.py`.
    → Header trọng số mới phải được thêm vào: khối `Includes`, `-I Core/Inc`, mã băm.
  - `sim_addr()` tự xuất mọi biến `g_*` khai báo trong khối PV (regex nhận cả mảng `g_x[8]`).
  - `FwSim.step()`: mỗi 0.5 ms; sau `sim_tim6_irq()` đọc ngay chân PWM (`_read_driver`) → cần tách bước để chèn hành
    động từ Python giữa "tính quan sát" và "xuất PWM".
  - `FwSim.fell` chỉ xét `mode == 3` → mở rộng cho mode 4.
  - Hai động cơ dùng chung `P` (cùng R, Ke, ma sát) → chưa có bất đối xứng 2 bánh; nhiễu mômen 2 bánh độc lập có sẵn.
  - `params.py` mục "DIEU KHIEN" đã cũ (`CTRL_TS 0.002`, PID cũ); FwSim lấy `CTRL_TS` từ `MX_TIM6_Init` và mọi hằng khác
    từ `main.c` → môi trường train phải làm như FwSim.
  - Khe gạch 30 cm (`SEAM_*`), ma sát lăn, nhiễu MPU + rung, bias gyro, lệch lắp −0.43°, độ trễ ISR 0.5 ms đều có sẵn.
- **Implications**: Một lớp gymnasium mỏng bọc FwSim + vài móc nhỏ trong `fw_build.py`/`sim_fw.py` là đủ.

### Thư viện RL / BC
- **Sources**: [stable-baselines3 changelog](https://stable-baselines3.readthedocs.io/en/master/misc/changelog.html),
  [PyPI stable-baselines3](https://pypi.org/project/stable-baselines3).
- **Findings**: SB3 2.9.0 (15/06/2026) cần `torch >= 2.8`, `gymnasium >= 0.29.1, < 2.0`. `MlpPolicy` với
  `net_arch=dict(pi=[32, 32], vf=[64, 64])`, `activation_fn=nn.Tanh` cho actor đúng 8→32→32→(Linear)1; đầu ra trung bình
  tuyến tính, SB3 tự cắt hành động vào `Box(−1, 1)` → triển khai = `clamp(mean, −1, 1)`.
- **Implications**: Cần cài `torch` (bản CPU đủ: mạng 1 377 tham số, nút thắt là mô phỏng), `gymnasium`,
  `stable-baselines3` → **phải hỏi người dùng trước khi `pip install`** (AGENTS.md).

### Khởi tạo PPO từ BC
- **Sources**: [Kernbach et al. 2026 – pretraining actor-critic](https://arxiv.org/abs/2602.23804),
  [Fan et al. – embodiment-aware pretraining](https://arxiv.org/abs/2510.12363v2).
- **Findings**: BC cho actor là cách phổ biến; critic khởi tạo ngẫu nhiên làm những cập nhật PPO đầu phá chính sách BC.
  Huấn luyện trước critic (trên return của chính sách đã học) tăng hiệu quả mẫu đáng kể.
- **Implications**: (1) nạp BC vào actor, (2) `log_std` nhỏ (−3.0 ≈ σ 0.05 ≈ 5 % duty; −2.0 ≈ σ 0.135 làm BC ngã 5/5 sau ~2 s – đo lúc chạy thử R5-01 30/11), (3) đóng băng actor
  `critic_warmup_sim_s` đầu để critic học giá trị của chính sách BC.

### Sim-to-real cho xe hai bánh
- **Sources**: [Physics-guided regularization, two-wheeled balancer (2025)](https://arxiv.org/html/2507.23445v1),
  [upkie/ppo_balancer](https://github.com/upkie/ppo_balancer),
  [Make: Train a balance bot with RL](https://makezine.com/article/technology/robotics/train-a-balance-bot-with-reinforcement-learning/).
- **Findings**: Chính sách chỉ dựa vào ngẫu nhiên hoá miền hay **dao động kéo dài** trên xe thật; phạt độ lớn/độ thay
  đổi của hành động (gain regularization) giúp đóng khoảng cách sim–thật. upkie dùng SB3 PPO + ngẫu nhiên hoá + MLP nhỏ.
- **Implications**: Thưởng có phạt `a²` và `(a − a_prev)²`; ngẫu nhiên hoá cả độ trễ ISR; đánh giá dao động gyro 1–10 Hz
  như một tiêu chí (PID thật đang tự dao động ~4 Hz).

### Ngân sách tính toán trên STM32F407
- **Findings**: 8·32 + 32·32 + 32·1 = 1 312 phép nhân-cộng + 65 bias + 64 `tanhf`. Cortex-M4F: ~2–3 chu kỳ/MAC (nạp +
  VFMA) ≈ 4 k chu kỳ; `tanhf` thư viện ~60–150 chu kỳ × 64 ≈ 4–10 k → tổng ≲ 15 k chu kỳ ≈ 90 µs ở 168 MHz. ISR hiện ~0.45 ms
  (I2C). 1 377 float = 5.4 KB flash. Ước lượng, phải đo trên xe (`g_nn_us_max`).
- **Implications**: Float32 + `tanhf` là đủ; không cần CMSIS-NN / int8 (ngoài phạm vi).

## Architecture Pattern Evaluation

| Option | Description | Strengths | Risks / Limitations | Notes |
|---|---|---|---|---|
| A. Quan sát tính trong C, Python cấp hành động qua móc `SIM_BUILD` | Firmware tính `g_nn_obs`; mô phỏng dừng giữa ngắt, Python trả `u`, `sim_nn_apply` xuất PWM | Một nguồn sự thật cho quan sát (train = triển khai); đúng độ trễ | Thêm ~15 dòng `#ifdef SIM_BUILD` trong main.c | **Chọn** |
| B. Python tự tính quan sát từ biến firmware | Đọc `g_angle_deg`… rồi tính lại | Không sửa firmware lúc train | Hai bản công thức → lệch khi sửa một bên | Chỉ dùng trong spike |
| C. Callback C → Python trong ngắt | Firmware gọi con trỏ hàm Python | Không tách bước | Ngược luồng `env.step()` của gym, không batch được | Loại |
| D. Viết lại bộ điều khiển bằng Python (`controller.py`) | Mô phỏng Python thuần | Nhanh hơn | `controller.py` đã cũ, lệch main.c | Loại |

## Design Decisions

### Decision: Chu kỳ mạng `NN_DIV`
- **Context**: ISR 1 ms; RL học tốt hơn ở 50–200 Hz; BC khớp tốt nhất khi cùng nhịp giáo viên (1 kHz).
- **Alternatives**: 1 ms (1 kHz); 2 ms; 5 ms (200 Hz).
- **Selected Approach**: `#define NN_DIV 5U` trong main.c (200 Hz). Spike R4-00 (30/11): BC@1 ms R² 0.999 / đứng 8/8 /
  gyro 1–10 Hz 51 °/s; BC@5 ms R² 0.991 / 8/8 / 47 °/s; PID 8/8 / 13 °/s → chọn 5 (đủ tốt, PPO rẻ hơn 5×).
- **Status**: Accepted (spike)
- **Rationale**: Dao động riêng của xe ~4 Hz, hằng số thời gian cơ động cơ 30–150 ms → 200 Hz dư 50× băng thông; tầm nhìn
  RL ngắn hơn 5×. PI lệch hướng vẫn chạy 1 kHz.
- **Trade-offs**: a(t−1), a(t−2) phủ 10 ms thay vì 2 ms; giữ duty 5 ms (ZOH).
- **Follow-up**: Spike ghi số liệu vào task file; header ghi `NN_TRAINED_DIV` để chặn nạp nhầm.

### Decision: Chuẩn hoá quan sát cố định (không dùng VecNormalize)
- **Context**: Thống kê chạy (running mean/std) phải chép sang C và thay đổi theo lần train.
- **Selected Approach**: Hệ số cố định trong `main.c` (Contract C1), kẹp ±5; `NN_OBS_VER` tăng khi đổi định nghĩa.
- **Trade-offs**: Kém tối ưu một chút về điều kiện số; đổi lại đơn giản, không lệch train/triển khai.

### Decision: PI lệch hướng ngoài mạng (người dùng chọn)
- **Selected Approach**: `g_pid_yaw` dùng `PID_Update` sẵn có, e = −Δω (rpm), ra ±`NN_YAW_DUTY_MAX` (15 %), 1 kHz.
- **Rationale**: 2 PID động cơ cũ ngầm giữ Δω ≈ 0; bỏ chúng thì xe quay dần do 2 bánh lệch vùng chết/ma sát.
- **Follow-up**: Hệ số khởi đầu `NN_YAW_KP 1.0`, `NN_YAW_KI 10.0` (%duty/rpm, %duty/(rpm·s)), chỉnh trong mô phỏng ở R1-01.

### Decision: Giáo viên BC = trung bình duty 2 PID động cơ
- **Selected Approach**: `g_nn_teacher_u = 0.5 (g_duty1 + g_duty2)/DUTY_MAX_PCT` ở nhịp `NN_DIV`; hướng lệch giữa 2 bánh
  do PI lệch hướng lo. Nhiễu loạn vật lý (đẩy, nhiễu mômen, bước x_ref) đưa giáo viên tới trạng thái lệch → giảm lệch phân
  bố mà không cần DAgger (không có "PID chạy bóng" trong firmware).
- **Follow-up**: Nếu spike cho thấy BC không tự đứng được, BC vẫn dùng làm khởi tạo; PPO sửa phần lệch.
- **Cập nhật 30/11 (chạy thử R5-01, người dùng chọn)**: BC thuần học u ≈ 1.42·a(t−1) − 0.46·a(t−2) + phản hồi trạng thái
  nhỏ (θ 0.04, gyro 0.07, v 0.10, x 0.012 trên đơn vị chuẩn hoá) – mạng tự dựng khâu tích phân của chuỗi PID từ lịch sử lệnh,
  hệ số a1 + a2 = 0.96 → khuếch đại độ lệch ×26. PPO đổi trọng số ≤ 0.005 đã làm hệ số x đổi dấu → xe trôi rồi ngã (2 lần
  thử sụp sau 100–150 k bước). Sửa: BC train với nhiễu Gaussian σ 0.1 cộng vào a(t−1), a(t−2) của mẫu train
  (`train_bc.py --hist-noise 0.1`, kiểu DART) → a1 + a2 = 0.44 (×1.8), phản hồi trạng thái thật (θ 0.31, gyro 0.29, v 0.96,
  x 0.074); R² val 0.945, đứng 8/8 nhưng std góc 3.9° (BC thuần 1.4°); PPO từ BC này không sụp (300 k bước: ngã 0.50 → 0.38–0.44,
  thưởng 1335 → 1820–1910). Không đổi kiến trúc, đầu vào hay thưởng C6.

### Decision: Thư viện
- **Selected Approach**: `torch` (CPU) ≥ 2.8, `gymnasium` ≥ 1.0 < 2.0, `stable-baselines3` 2.9.x, ghi trong
  `sim_mujoco/nn/requirements.txt`; không dùng GPU (mạng quá nhỏ, mô phỏng là nút thắt).

## Risks & Mitigations
- BC không tự cân bằng được ở `NN_DIV` = 5 → spike so 1/5; nếu cả hai hỏng: báo người dùng, đề xuất PPO từ đầu + curriculum.
- PPO quá chậm (> 4 h) → giảm bước, tăng env; tối ưu `_mpu_sample` chỉ khi người dùng duyệt (ngoài phạm vi Hold).
- Khoảng cách sim–thật (dao động trên xe) → phạt Δa, ngẫu nhiên hoá trễ + bất đối xứng; quy trình thử từng bước; giữ PID.
- Bù vùng chết 60 % + PI lệch hướng: khi u ≈ 0, ±u_yaw nhỏ cũng thành ±60 % thật → rung; đo trong đánh giá (Δω rms,
  |duty|), giới hạn `NN_YAW_DUTY_MAX`.
- Không có khâu tích phân sai số x (8 đầu vào cố định) → có thể lệch tĩnh khi lệch lắp MPU/trọng tâm; R7-01 phát hiện và hỏi
  người dùng (red team #1).
- `-ffp-contract=off` ở mô phỏng vs ARMCLANG có thể gộp FMA → lệch ~1e-6; ngưỡng khớp 1e-5 trên `u` đã tính tới.

## References
- [stable-baselines3 changelog](https://stable-baselines3.readthedocs.io/en/master/misc/changelog.html) – phiên bản, yêu cầu torch/gymnasium.
- [PyPI stable-baselines3](https://pypi.org/project/stable-baselines3) – gói cài đặt.
- [Kernbach et al. 2026](https://arxiv.org/abs/2602.23804) – pretrain critic cho PPO khởi tạo từ BC.
- [Fan et al.](https://arxiv.org/abs/2510.12363v2) – warm-start PPO.
- [Two-wheeled balancer sim-to-real (2025)](https://arxiv.org/html/2507.23445v1) – dao động khi chỉ ngẫu nhiên hoá miền.
- [upkie/ppo_balancer](https://github.com/upkie/ppo_balancer) – SB3 PPO cho robot bánh xe.
- `sim_mujoco/README.md` – thông số đã khớp 30/11 và giới hạn mô hình (chưa tái tạo hiện tượng "dính").
