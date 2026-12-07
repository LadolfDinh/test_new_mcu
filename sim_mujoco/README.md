# Mô phỏng MuJoCo – xe 2 bánh tự cân bằng, chạy **code C thật** của `main.c`

`fw_build.py` lấy nguyên các khối `USER CODE` (PTD, PD, PV, 0, 2, 3, 4) trong `testNewBrain/Core/Src/main.c`
rồi biên dịch thành thư viện chạy trên PC, thay HAL bằng `firmware/hal_stub.h`.
**Không có PID nào chép tay.** Sửa `main.c` thì lần chạy sau tự biên dịch lại.

## Thời gian lấy mẫu và PID rời rạc khớp với code như thế nào
| Thành phần | Trên xe | Trong mô phỏng |
|---|---|---|
| Chu kỳ điều khiển | TIM6: PSC 83, ARR 1999 → 2 ms | đọc PSC/ARR từ `MX_TIM6_Init`, gọi `HAL_TIM_PeriodElapsedCallback(&htim6)` mỗi 2 ms |
| PID góc, 2 PID động cơ | `PID_UpdateRate`, `PID_Update` với `Ts = CTRL_TS` | **chính các hàm đó** (đã biên dịch) |
| MPU6050 | I2C đọc 14 byte, DLPF 44 Hz, lấy mẫu 1 kHz | ghi thanh ghi 0x3B–0x48 theo cấu hình code đã ghi vào 0x19/0x1A/0x1B/0x1C |
| Kalman, `dt` | `DWT->CYCCNT` | `DWT->CYCCNT` chạy theo thời gian mô phỏng (168 MHz) |
| Encoder | EXTI cả 2 sườn kênh A, đọc B | sinh xung A/B 11 xung/vòng × 1:45 trên đúng chân trong `main.h`, mỗi sườn A gọi `HAL_GPIO_EXTI_Callback` |
| Đo tốc độ | cửa sổ 5 mẫu (10 ms) theo DWT, lọc thêm với hệ số 0.5 | `Encoder_GetRpm` thật |
| L298N | TIM1/TIM8 PWM 10 kHz, IN1–IN4 | đọc CCR/ARR và mức chân IN, áp lên động cơ sau 0.5 ms (thời gian chạy ngắt) |
| Khởi động | `main()`: `PID_Init`, hiệu chuẩn 2×500 mẫu, `Auto_Arm_Poll` | chạy nguyên khối USER CODE 2 và vòng `while(1)` |

Kiểm tra: `python check_vs_c.py` so bản Python (`controller.py`) với hàm C. Sai lệch nhỏ hơn 4e-4 (do float32 so với float64).

## Cài đặt (Windows)
```
pip install mujoco matplotlib numpy pillow
```
- Thư viện `build/fw_sim.dll` đã dựng sẵn cho bản `main.c` hiện tại.
- Khi **sửa `main.c`**, cần một trình biên dịch C để tự biên dịch lại: `pip install ziglang` (không phải cài MinGW), hoặc có `gcc` trong PATH.
- Không có trình biên dịch thì script tự dùng bản Python `controller.py` (đã kiểm tra khớp, nhưng không cập nhật theo `main.c`).

## Chạy
| Lệnh | Việc |
|---|---|
| `python test_speed_pid.py` | **Chế độ 2** (`TEST_SPEED_PID`): nhấc bánh, 2 PID động cơ bám `g_test_rpm` = 40 → 80 → 20 → −40 → 0 → `results/speed_pid_10kHz.png` |
| `python run_sim.py` | **Chế độ 3** (cân bằng): PID góc → tốc độ đặt → 2 PID động cơ. So sánh *MPU6050 + Kalman* và *góc lý tưởng* → `results/run_*.png` |
| `python run_sim.py --mass 1.0 --com 0.15 --offset 0.5 --kp 20` | đổi thân xe, trọng tâm (m), lệch góc đặt (°, ghi vào `g_bal_setpoint_deg`), PID (ghi vào struct như cửa sổ Watch) |
| `python sweep.py` | quét khối lượng × trọng tâm → `results/sweep.png` |
| `python viewer.py` | xem 3D. Phím **P**/**O** đẩy xe tới/lui, **R** thả lại |
| `python render_video.py` | xuất `results/so_sanh.mp4` (cần ffmpeg) |
| `python fit_real.py [log.csv] --t0 5 --t1 75` | **khớp thông số vật lý** với log CSV xe thật (mặc định: `robot_*.csv` mới nhất) → `results/fit_<log>.json` |
| `python fit_real.py --check results/fit_<log>.json --t0 0 --t1 1e9` | chạy lại bộ đã khớp trên cả log, in bảng so sánh, vẽ `results/fit_<log>_check_*.png` |

## Độ rơ hộp số, ma sát lăn, nhiễu (29/11)
- **Độ rơ** `BACKLASH_DEG` (mặc định 1°, người dùng đo trên xe thật): mỗi bánh gồm 2 khớp. `wheel_x` là trục ra hộp số,
  nơi có encoder, mômen động cơ, ma sát hộp số và quán tính rotor. `play_x` là bánh, xoay tự do trong khe ±0.5° và chỉ
  nhận lực khi chạm đầu khe (giới hạn khớp, độ cứng `BACKLASH_TC`). Vì vậy encoder đo phía động cơ như trên xe thật.
  **Luôn bật độ rơ** cho tới khi xử lý xong phần cơ khí. Đặt `BACKLASH_DEG = 0` sẽ ra đúng mô hình cũ.
- **Ma sát lăn** `ROLL_FRICTION` (m, MuJoCo `condim 6`) giữ xe đứng yên khi nghiêng lệch góc cân bằng một chút.
  Nó chỉ giải thích một phần hiện tượng "dính" trong log: việc xe dính lặp lại ở cùng vị trí thì chưa tái tạo được (xem dưới).
- **Nhiễu**: MPU6050 (trắng + rung khi động cơ chạy `VIB_*`, bias gyro), lượng tử encoder, và nhiễu mômen mỗi bánh
  `TORQUE_NOISE_NM` (lọc `TORQUE_NOISE_HZ`, 2 bánh độc lập: răng hộp số không đều, mặt sàn).
- `fit_real.py` chạy code C thật với đúng lịch `x_ref` trong log, rồi so các đặc trưng không phụ thuộc pha
  (dao động tự kích là hỗn loạn nên không so từng điểm được): tần số trọng tâm phổ gyro 1–10 Hz, độ lớn dao động
  gyro / góc / rpm / duty, nhiễu gyro 25–250 Hz, chênh rpm 2 bánh, |duty| trung bình, sai số vị trí, góc đặt trung bình,
  quỹ đạo x lọc 0.5 s và duty bắt đầu quay (vùng chết 60 % đo ở chế độ 1). Tối ưu bằng phương pháp cross-entropy,
  chạy song song nhiều tiến trình.

## Thông số vật lý (khớp với log xe thật `robot_20261129_210551.csv`, cập nhật 30/11)
Khớp bằng `fit_real.py` trên đoạn 5–75 s, kiểm tra trên cả log 154 s với 4 seed nhiễu khác nhau.

**Số đo của người dùng (30/11, sai số khoảng 10 %):** cả xe nặng 720 g, trọng tâm cả xe cách trục bánh 2.5 cm.
- Bánh có trọng tâm nằm đúng trên trục. Lấy mỗi bánh 35 g (giả định) thì thân xe nặng 0.65 kg, trọng tâm thân 2.77 cm.
- Khi khớp, hai đại lượng này chỉ được chạy trong ±10 % quanh số đo (`MEAS_*` trong `fit_real.py`).

| Đại lượng | Giá trị | Ghi chú |
|---|---|---|
| Thân xe (trừ bánh) | 0.648 kg, trọng tâm 2.74 cm trên trục, Iyy **0.00086** kg·m² | khối lượng và trọng tâm trùng số đo; Iyy là giá trị khớp |
| Động cơ | R 12.9 Ω, **L 4.5 mH**, Ke 0.0185 V·s/rad, 1:45, ma sát hộp số 0.040 N·m | L lớn → dòng gần liên tục, L298N xả nhanh → vùng chết 59.5 % (đo: 60 %) |
| Rotor quy về trục bánh | 1.2e-3 kg·m² mỗi bánh | khớp; lớn hơn cả quán tính thân xe |
| Nguồn | 12.0 V | |
| Độ rơ hộp số | 1° tại trục ra | người dùng đo, giữ cố định khi khớp |
| Mặt sàn | ma sát lăn 1.7 mm, khe gạch 30 cm (bề rộng giả định 4 mm) | |
| Nhiễu | mômen 0.026 N·m/bánh, rung gyro 9.7 °/s, rung gia tốc 0.007 g | |
| MPU6050 | lệch lắp −0.43° | |

| Đặc trưng (cả log) | Xe thật | Mô phỏng |
|---|---|---|
| Tần số dao động tự kích (gyro 1–10 Hz) | 3.95 Hz | 3.57 Hz |
| Độ lớn dao động gyro / góc − góc đặt | 19.4 °/s / 0.84° | 16.2 °/s / 0.68° |
| Nhiễu gyro 25–250 Hz | 3.18 | 3.13 |
| Dao động rpm / duty trung bình (trị tuyệt đối) | 9.3 / 6.1 % | 6.7 / 8.5 % |
| Sai số vị trí trung bình | 12.2 cm | 10.2 cm |

**Quán tính thân xe.** Xe thật nhẹ hơn giả định cũ (0.65 kg thay vì 1.2 kg), nên mômen trọng lực m·g·h chỉ còn khoảng
một nửa. Với Iyy cũ (0.0015), tần số dao động trong mô phỏng tụt còn 3.0 Hz. Để trở lại khoảng 3.6 Hz cần Iyy nhỏ,
tức bán kính quán tính khoảng 3.6 cm: khối lượng dồn gần trục bánh, hợp với trọng tâm thấp 2.5 cm. Với Iyy dưới 0.0008,
mô phỏng ngã ngay lúc khởi động, nên tần số mô phỏng dừng ở khoảng 3.6 Hz trong khi xe thật là 3.95 Hz.

**Khởi động (đã sửa firmware 30/11).** Trước đây `Auto_Arm_Poll` khởi tạo `t_ok = 0`, nên lúc bật nguồn bỏ qua
thời gian giữ thẳng 0.5 s (`AUTO_ARM_HOLD_MS`). Động cơ chạy ngay ms đầu tiên sau hiệu chuẩn, đúng lúc Kalman vừa khởi tạo
với K0 = 0.5, tức đang tin gia tốc kế mạnh. Cú giật đầu tiên làm góc ước lượng sai hơn 10°, và mô phỏng ngã khoảng
1/3 đến 3/4 số lần khi thả xe lệch 0–3°.
- Bây giờ lần gọi đầu đặt `t_ok = now`, nên động cơ chạy ở 1.75 s thay vì 1.25 s. Lúc đó K0 = 0.007.
- Kết quả: 0/32 lần ngã khi thả xe lệch 0–3° với 8 seed.
- `fit_real.py` vẫn thả xe đúng ở góc mà MPU đọc 0°, vì log thật bắt đầu khi xe đã đứng.

**Chưa tái tạo được:** xe thật "dính" nhiều giây ở các vị trí cố định (x ≈ −0.34, −0.16, +0.05, +0.21 m) rồi bật đi.
Mô hình khe gạch mép cứng không làm được việc này, vì vòng PI đẩy bánh qua mép. Các vị trí dính không cách nhau 30 cm,
còn +0.05 và −0.156 cách nhau đúng một chu vi bánh (0.207 m) → nghi có điểm nặng trong hộp số mỗi vòng bánh.

**Nên đo thêm:**
- Quán tính thân xe bằng con lắc vật lý: treo cả xe lỏng trên một chốt cách trọng tâm d, đo chu kỳ T của dao động nhỏ.
  Khi đó I_trọng tâm = m·g·d·T²/(4π²) − m·d².
- Quay tay từng bánh thật chậm xem có chỗ nặng lặp lại mỗi vòng không.

## Mạng nơ-ron (`sim_mujoco/nn`, 30/11)
MLP 8 → 32 → 32 → 1 thay chuỗi PID ở **chế độ 4 (`TEST_NN`)**: ra 1 duty chung cho 2 bánh, PI lệch hướng (Δω) nằm ngoài mạng.
Spec đầy đủ: `specs/nn-balance-policy/`. Cài một lần ở gốc repo (không cài global):
```
python -m venv .venv && .venv\Scripts\pip install -r sim_mujoco/nn/requirements.txt
```
Mọi lệnh chạy trong `sim_mujoco/` bằng `..\.venv\Scripts\python` (dưới đây viết tắt `py`), đặt `PYTHONIOENCODING=utf-8`.

| Bước | Lệnh | Kết quả |
|---|---|---|
| 1. Dữ liệu giáo viên (PID thật trong DLL, vật lý ngẫu nhiên + nhiễu loạn) | `py -m nn.collect_teacher --episodes 200 --jobs 10` | `nn/runs/teacher_<ts>/teacher.npz` |
| 2. Học bắt chước | `py -m nn.train_bc --data nn/runs/teacher_<ts>/teacher.npz --epochs 25 --hist-noise 0.1` | `nn/runs/bc_<ts>/bc_policy.pt` |
| 3. PPO tinh chỉnh | `py -m nn.train_ppo --bc nn/runs/bc_<ts>/bc_policy.pt` (tiếp tục: `--resume nn/runs/ppo_<ts>/ckpt/<..>.zip`) | `nn/runs/ppo_<ts>/best_policy.pt`, `eval_log.csv` |
| 4. Xuất header C + kiểm khớp | `py -m nn.export_c --policy <pt>` rồi `py -m nn.check_c_parity --policy <pt>` | `<run>/export/nn_policy_weights.h`, `parity.json` |
| 5. Đánh giá so với PID (S1–S5) | `py -m nn.evaluate --policy <pt> --jobs 10` (`--quick` khi thử) | `nn/runs/eval_<ts>/report.md` + PNG |
| 6. Đưa vào firmware (chỉ khi 4–5 đạt và người dùng đồng ý) | `py -m nn.export_c --policy <pt> --promote` | `testNewBrain/Core/Inc/nn_policy_weights.h`, `nn/models/<model_id>.pt/.json` |
| 7. **Cổng kiểm tra trước khi nạp** | `py -m nn.check_nn_all` | `GATE PASS` mới build Keil (F7) + nạp (F8) |

- `--hist-noise 0.1`: cộng nhiễu vào a(t−1), a(t−2) khi train BC. Không có nó, BC tự dựng khâu tích phân từ lịch sử lệnh
  (a1 + a2 ≈ 0.96) và PPO làm hỏng chỉ sau vài lần cập nhật (đo 30/11).
- Kiểm tra nhanh từng phần: `check_env`, `check_bc`, `check_ppo`, `check_c_parity`, `check_firmware_nn`, `check_pid_regression`
  (chuỗi PID phải giống từng bit bản `nn/baseline/main_baseline.c`), `check_telemetry`, `check_fwsim_hooks`; hiệu năng:
  `py -m nn.bench mcu --cross`, `py -m nn.bench sim`.
- `nn/runs/` (dữ liệu, checkpoint, báo cáo) bị `.gitignore`; chỉ `nn/models/` (mô hình đã promote) và `nn/baseline/` được commit.
  Mô hình nạp bằng `torch.load(weights_only=True)`; `--resume` chỉ nhận file trong `nn/runs/` hoặc `nn/models/`.
- Header trong `Core/Inc` mặc định là **bản giữ chỗ** (`NN_MODEL_VALID 0`): firmware nạp vẫn an toàn, chế độ 4 không tự chạy.
- Độ rơ hộp số mặc định luôn bật khi train/đánh giá (bảng ngẫu nhiên hoá: `BACKLASH_DEG` 0.8–1.5°). Chỉ tắt bằng `"backlash": false`
  trong file cấu hình (`env_nobl.json`, người dùng yêu cầu 07/12); `collect_teacher`, `train_bc`, `evaluate` nhận `--env-config`.

## Kết quả cũ (25/11, thông số đoán trước khi khớp – chỉ để tham khảo)
- **PID động cơ (chế độ 2, bánh nhấc):** lên 90 % sau 16–26 ms, vọt lố 24–35 %, ổn định ±5 % sau 0.18–0.26 s.
  Vọt lố vì feedforward 0.99 %/rpm giả định duty tỉ lệ thuận với tốc độ, trong khi mô hình có vùng chết (40 rpm chỉ cần 27 % duty).
  Đặt 0 rpm thì khâu I giữ khoảng 15 % duty mà bánh vẫn đứng yên.
- **Cân bằng (chế độ 3):** với MPU6050 + Kalman, xe đổ ở cả 48/48 tổ hợp, phần lớn sau 0.8–1 s (trọng tâm 4 cm thì trụ được 2–8 s).
  Với góc lý tưởng thì đứng được, nhưng lệch góc đặt 0.5° hoặc bị đẩy 0.5 N là đổ sau 1–3 s, vì chưa có vòng tốc độ xe.
- Code cho chạy **ngay khi hiệu chuẩn xong** (`t_ok` của `Auto_Arm_Poll` bắt đầu từ 0), lúc Kalman còn hệ số lớn.
  Vì vậy góc ước lượng lệch 1–2° ngay vài trăm ms đầu.
