# Requirements Document – nn-balance-policy

## Project Description (Input)
Lập kế hoạch build và train mạng nơ-ron **8×32×32×1** điều khiển xe hai bánh tự cân bằng:
- 8 đầu vào: θ (góc nghiêng, Kalman), dθ/dt (gyro), v (tốc độ xe = trung bình 2 bánh), x (vị trí so với lúc bắt đầu,
  kẹp ±1 m), Δω = rpm1 − rpm2, v_cmd (= 0 khi chỉ đứng yên), a(t−1), a(t−2) (2 lệnh ra gần nhất).
- 2 lớp ẩn 32×32, 1 đầu ra = duty PWM điều khiển 2 động cơ.
- Thông số khớp với code (`main.c`); train bằng MuJoCo với thông số vật lý đã khớp log xe thật (30/11/2026).

Quyết định của người dùng (30/11/2026, phạm vi **Hold**):
- Cách train: **BC** (bắt chước chuỗi PID hiện có) → **PPO** tinh chỉnh, ngẫu nhiên hoá thông số vật lý.
- Chênh 2 bánh: 1 đầu ra duty chung `u`; thêm **PI lệch hướng** cổ điển: `duty1 = u + u_yaw`, `duty2 = u − u_yaw`.
  Δω vẫn là đầu vào mạng.
- v_cmd: biến Watch `g_v_cmd_mps`, mặc định 0, không đổi giao thức PC. Đầu vào x = `x − x_ref` (x_ref = tích phân v_cmd +
  lệnh 0x14), kẹp ±1 m; với v_cmd = 0 và không có lệnh 0x14 thì trùng định nghĩa "vị trí so với lúc bắt đầu".

## Introduction
Thay chuỗi 4 PID (vị trí → góc → 2 động cơ) bằng một chính sách MLP nhỏ chạy trong ngắt TIM6 của STM32F407, train hoàn
toàn trong mô phỏng MuJoCo chạy **code C thật** của `main.c`. Chuỗi PID giữ nguyên làm chế độ dự phòng (`TEST_BALANCE`)
và làm "giáo viên" cho bước BC. Mọi giới hạn an toàn hiện có giữ nguyên.

Tên hệ thống dùng trong tiêu chí (EARS):
- **Firmware** / **NN Controller**: `testNewBrain/Core/Src/main.c` (chế độ `TEST_NN`).
- **Sim Env**: môi trường gymnasium bọc `sim_mujoco/sim_fw.py::FwSim`.
- **BC Trainer**, **PPO Trainer**, **Exporter**, **Evaluator**: script trong `sim_mujoco/nn/`.
- **PC Monitor**: `pc_monitor/` (protocol.py, sim_esp32.py, app.py).

## Requirements

### Requirement 1: Chế độ điều khiển NN trong firmware
**Objective:** Là người làm xe, tôi muốn firmware có chế độ chạy mạng nơ-ron thay chuỗi PID, so that tôi bật/tắt nó bằng
`g_test_mode` mà vẫn giữ PID làm dự phòng.

#### Acceptance Criteria
1.1 While `g_test_mode` = `TEST_NN` (4) and `g_armed` = 1, the NN Controller shall tính vector quan sát `g_nn_obs[8]` đúng
    thứ tự, đơn vị, hệ số chuẩn hoá và ngưỡng kẹp của Contract C1 (design.md) một lần mỗi `NN_DIV` ngắt TIM6.
1.2 When một bước NN chạy, the NN Controller shall tính `u = clamp(MLP(g_nn_obs), −1, 1)` với MLP 8→32→32→1
    (tanh, tanh, tuyến tính) dùng trọng số trong `nn_policy_weights.h`, và giữ `duty_common = u × DUTY_MAX_PCT` tới bước NN sau.
1.3 While `TEST_NN` đang chạy, the NN Controller shall mỗi ngắt 1 ms xuất `duty1 = duty_common + u_yaw`,
    `duty2 = duty_common − u_yaw` qua `Motor_Set`, với `u_yaw` = PI lệch hướng trên sai số `−(rpm1 − rpm2)`, kẹp ±`NN_YAW_DUTY_MAX`.
1.4 The NN Controller shall đưa 2 lệnh đã áp gần nhất (chuẩn hoá −1..1) vào `obs[6]` = a(t−1), `obs[7]` = a(t−2).
1.5 When `g_armed` hoặc `g_test_mode` đổi, the NN Controller shall đặt lại a(t−1), a(t−2), PI lệch hướng và bộ chia `NN_DIV` về 0.
1.6 While `g_test_mode` ∈ {`TEST_BALANCE`, `TEST_NN`} and `g_armed` = 1, the Firmware shall tích phân
    `g_x_ref_m += v_cmd_eff × CTRL_TS`, với `v_cmd_eff = clamp(g_v_cmd_mps, ±NN_V_CMD_MAX_MPS)` và `v_cmd_eff = 0` khi
    `g_x_ref_m` đã chạm ±`POS_REF_MAX_M` theo chiều của v_cmd.
1.7 While `g_test_mode` = `TEST_BALANCE` and `g_armed` = 1, the Firmware shall tính `g_nn_obs[8]` và
    `g_nn_teacher_u = clamp(0.5 × (g_duty1 + g_duty2) / DUTY_MAX_PCT, −1, 1)` ở cùng nhịp `NN_DIV`, và a(t−1), a(t−2) lấy từ
    `g_nn_teacher_u`.
1.8 While `g_test_mode` = `TEST_BALANCE` and `g_v_cmd_mps` = 0, the Firmware shall cho ra `g_duty1`, `g_duty2` giống hệt
    (từng bit, cùng seed mô phỏng) bản `main.c` trước thay đổi.
1.9 Where firmware được biên dịch cho mô phỏng (`SIM_BUILD` được định nghĩa) and `g_nn_ext` = 1, the NN Controller shall
    tính `g_nn_obs`, đặt `g_nn_wait` = 1 và bỏ qua MLP C để máy chủ cấp `u` qua `sim_nn_apply(u)`; bản Keil (không
    `SIM_BUILD`) shall không chứa nhánh này.
1.10 The NN Controller shall xuất các biến Watch `g_nn_u`, `g_nn_obs[8]`, `g_nn_us`, `g_nn_us_max`, `g_v_cmd_mps`.

### Requirement 2: An toàn của chế độ NN
**Objective:** Là người làm xe, tôi muốn chế độ NN có ít nhất các bảo vệ như chế độ PID và thêm bảo vệ riêng cho mạng,
so that một mạng train sai không làm hỏng xe hay động cơ.

#### Acceptance Criteria
2.1 If `g_test_mode` = `TEST_NN` and (mất cảm biến hoặc |`g_angle_deg` − `g_bal_setpoint_deg`| ≥ `ARM_ANGLE_DEG`),
    the Firmware shall không cho chạy động cơ (`Can_Arm()` trả 0), giống `TEST_BALANCE`.
2.2 If `TEST_NN` đang chạy and (|`g_angle_deg` − `g_bal_setpoint_deg`| > `FALL_ANGLE_DEG` hoặc góc không hợp lệ),
    the Firmware shall tắt động cơ trong cùng ngắt và đặt `g_fault` = `FAULT_FALL` / `FAULT_MPU`.
2.3 If `TEST_NN` đang chạy and |`g_rpm1`| hoặc |`g_rpm2`| > `NN_RPM_TRIP` (110 rpm) liên tục ≥ `NN_TRIP_MS` (200 ms),
    the Firmware shall tắt động cơ và đặt `g_fault` = `FAULT_NN` (3).
2.4 If đầu ra MLP không hữu hạn (NaN/Inf), the Firmware shall áp `u = 0`, tắt động cơ và đặt `g_fault` = `FAULT_NN`.
2.5 If `NN_MODEL_VALID` = 0 (header giữ chỗ) and không phải (`SIM_BUILD` và `g_nn_ext` = 1), the Firmware shall không cho
    chạy động cơ ở `TEST_NN`.
2.6 If `NN_TRAINED_OBS_VER` ≠ `NN_OBS_VER` hoặc `NN_TRAINED_DIV` ≠ `NN_DIV`, the Firmware build shall dừng lúc biên dịch (`#error`).
2.7 The Firmware shall giữ nguyên giá trị `BAL_KP_MAX`, `BAL_KI_MAX`, `BAL_KD_MAX`, `BAL_SP_MAX_DEG`, `RPM_REF_MAX`,
    `DUTY_MAX_PCT`, `POS_ANGLE_MAX_DEG`, `POS_ERR_MAX_M`, `POS_REF_MAX_M`, `FALL_ANGLE_DEG`, `ARM_ANGLE_DEG`,
    `MOTOR1_DEADZONE_PCT`, `MOTOR2_DEADZONE_PCT`.
2.8 When người dùng nhấn K1 lúc `TEST_NN` đang chạy, the Firmware shall tắt động cơ và tắt tự chạy như các chế độ khác.
2.9 If `TEST_NN` đang chạy and |`g_x_m` − `g_x_ref_m`| > `NN_X_TRIP_M` (1.5 m; mạng chỉ thấy x kẹp ±1 m),
    the Firmware shall tắt động cơ và đặt `g_fault` = `FAULT_NN`.

### Requirement 3: Môi trường mô phỏng để train
**Objective:** Là người train mạng, tôi muốn một môi trường gymnasium chạy đúng code C của `main.c` với vật lý đã khớp xe
thật, so that mạng học trên đúng bộ lọc, encoder, PWM, độ rơ và độ trễ của xe.

#### Acceptance Criteria
3.1 The Sim Env shall chạy `main.c` thật (FwSim, DLL từ `fw_build.py`) ở `TEST_NN` với `g_nn_ext` = 1; mỗi `step()` =
    một bước NN; quan sát = `g_nn_obs` đọc từ firmware (Python không tự tính lại).
3.2 When `reset()`, the Sim Env shall lấy mẫu thông số vật lý theo bảng ngẫu nhiên hoá Contract C5 quanh `params.py`
    (bộ đã khớp 30/11), với `BACKLASH_DEG` ≥ 0.8° ở mọi episode.
3.3 The Sim Env shall mô phỏng bất đối xứng 2 bánh bằng hệ số mômen riêng `WHEEL_TORQUE_SCALE_L/R` ∈ [0.9, 1.1].
3.4 The Sim Env shall tạo nhiễu loạn theo episode (đẩy thân xe, bước `g_x_ref_m`, lịch `g_v_cmd_mps`) từ seed của episode.
3.5 The Sim Env shall tính thưởng đúng công thức Contract C6.
3.6 If firmware tắt động cơ (`g_armed` = 0 sau khi đã chạy) hoặc |góc thật| > 45°, the Sim Env shall kết thúc episode
    (`terminated` = True) với thưởng phạt `R_FALL`.
3.7 The Sim Env shall đọc mọi hằng điều khiển (`CTRL_TS`, `NN_DIV`, `DUTY_MAX_PCT`, `FALL_ANGLE_DEG`, …) từ `main.c`
    (`fw_build.read_defines` / `read_cubemx`), không lấy từ mục "DIEU KHIEN" của `params.py`.
3.8 The Sim Env shall qua `gymnasium.utils.env_checker.check_env` và cho cùng chuỗi thưởng khi cùng seed.
3.9 The Sim Env shall chạy được trong `SubprocVecEnv` (start method `spawn`) với ≥ 8 tiến trình trên Windows.
3.10 When `nn_policy_weights.h` đổi nội dung, `fw_build.py` shall biên dịch lại DLL mô phỏng; the DLL shall xuất
    `sim_nn_apply(float)` và `sim_nn_forward(const float *obs)`.

### Requirement 4: Học bắt chước (BC) từ chuỗi PID
**Objective:** Là người train mạng, tôi muốn khởi tạo mạng bằng cách bắt chước chuỗi PID đang đứng được, so that PPO bắt
đầu từ một chính sách đã cân bằng thay vì ngẫu nhiên.

#### Acceptance Criteria
4.1 The BC Trainer shall thu dữ liệu giáo viên bằng cách chạy `TEST_BALANCE` trong Sim Env (cùng ngẫu nhiên hoá + nhiễu
    loạn), ghi cặp (`g_nn_obs`, `g_nn_teacher_u`) ở mỗi bước NN, tối thiểu 200 episode × 20 s.
4.2 The BC Trainer shall chia train/val theo episode (không trộn mẫu của cùng episode giữa 2 tập), tỉ lệ 90/10.
4.3 The BC Trainer shall train MLP 8-32-32-1 (tanh, tanh, tuyến tính) bằng MSE và lưu `state_dict` cùng file cấu hình.
4.4 When train xong, the BC Trainer shall báo R² trên tập val; R² ≥ 0.90 là đạt.
4.5 When train xong, the BC Trainer shall chạy chính sách BC trong Sim Env (thông số danh định, 8 seed, 20 s, không
    nhiễu loạn) và ghi số episode đứng hết 20 s.

### Requirement 5: Tinh chỉnh bằng PPO
**Objective:** Là người train mạng, tôi muốn tinh chỉnh chính sách BC bằng học tăng cường trên vật lý ngẫu nhiên hoá,
so that mạng vượt PID và bền với sai lệch mô hình.

#### Acceptance Criteria
5.1 The PPO Trainer shall dùng stable-baselines3 PPO với actor đúng [32, 32] tanh + đầu ra tuyến tính 1 chiều,
    không gian hành động `Box(−1, 1, (1,))`, critic [64, 64] tanh.
5.2 The PPO Trainer shall nạp trọng số BC vào actor trước bước học đầu tiên.
5.3 The PPO Trainer shall chỉ cập nhật critic (actor và `log_std` đóng băng) trong `critic_warmup_sim_s` đầu (mặc định 1 000 s mô phỏng = 200 000 bước ở 5 ms).
5.4 The PPO Trainer shall chạy `SubprocVecEnv` (mặc định 10 env), đọc siêu tham số từ file cấu hình, lưu checkpoint mỗi
    1 250 s mô phỏng và đánh giá trên bộ kịch bản cố định mỗi 500 s mô phỏng (250 000 / 100 000 bước ở 5 ms);
    `gamma` và `n_steps` suy ra từ `NN_DIV` theo tầm nhìn 2 s và cửa sổ 5.12 s.
5.5 The PPO Trainer shall giữ mô hình tốt nhất theo (tỉ lệ ngã thấp nhất, rồi thưởng trung bình cao nhất) và xuất actor
    của nó thành `state_dict` cùng định dạng với BC.

### Requirement 6: Xuất trọng số sang C và kiểm tra khớp
**Objective:** Là người làm xe, tôi muốn trọng số đã train được chép đúng vào firmware, so that mạng chạy trên STM32 giống
hệt mạng đã đánh giá trong mô phỏng.

#### Acceptance Criteria
6.1 The Exporter shall ghi `testNewBrain/Core/Inc/nn_policy_weights.h` từ `state_dict` theo Contract C4 (mảng trọng số,
    `NN_MODEL_VALID` 1, `NN_MODEL_ID`, `NN_TRAINED_OBS_VER`, `NN_TRAINED_DIV`, số float 9 chữ số có nghĩa).
6.2 If kích thước lớp khác 8-32-32-1 hoặc có trọng số không hữu hạn, the Exporter shall không ghi file và thoát mã ≠ 0.
6.3 The Exporter parity check shall cho max |u_C − u_torch| ≤ 1e-5 trên ≥ 10 000 vector quan sát (ngẫu nhiên trong
    vùng kẹp + ghi từ mô phỏng), với `u_C` từ `sim_nn_forward` của DLL.
6.4 The Exporter parity check shall phát lại (obs, u) ghi từ một lần chạy `TEST_NN` dùng MLP C (`g_nn_ext` = 0) qua torch
    và cho max |Δu| ≤ 1e-5.
6.5 The repository shall chứa header giữ chỗ (`NN_MODEL_VALID` 0, trọng số 0) để firmware biên dịch được trước khi có mô hình.

### Requirement 7: Đánh giá trong mô phỏng so với PID
**Objective:** Là người làm xe, tôi muốn số liệu so sánh NN với PID trên cùng kịch bản, so that tôi chỉ nạp mạng lên xe
khi nó đã tốt hơn hoặc bằng PID trong mô phỏng.

#### Acceptance Criteria
7.1 The Evaluator shall chạy bộ kịch bản Contract C7 (S1–S5) cho NN (`TEST_NN`, MLP C) và PID (`TEST_BALANCE`) với cùng seed.
7.2 The Evaluator shall ghi `report.json` và hình PNG gồm: tỉ lệ ngã, độ lệch chuẩn góc, gyro rms 1–10 Hz, sai số x RMS,
    |duty| trung bình, % duty bão hoà, Δω rms, cho từng kịch bản và từng bộ điều khiển.
7.3 The Evaluator shall coi là đạt khi: S1 0 lần ngã; S2 không ngã và |x| < 0.10 m sau 5 s; S3 lệch **trung bình** |TB(x − x_ref)| < 0.05 m và |x − x_ref| < 0.10 m sau 6 s (người dùng 02/12: xe dao động ±10 cm / ±1.5° quanh điểm đặt để tránh rung là được phép, không phải sai số; kịch bản S3 dài 15 s);
    S4 |v̄ − v_cmd| ≤ 0.03 m/s trong 1–4 s; S5 tỉ lệ ngã ≤ 5 % và ≤ tỉ lệ ngã của PID; gyro rms 1–10 Hz ở S1 ≤ của PID.
7.4 If một tiêu chí 7.3 không đạt, the Evaluator shall thoát mã ≠ 0 và liệt kê tiêu chí trượt.

### Requirement 8: Telemetry hiển thị chế độ NN
**Objective:** Là người dùng app PC, tôi muốn thấy xe đang ở chế độ NN và lỗi NN, so that tôi biết đang chạy bộ điều khiển nào.

#### Acceptance Criteria
8.1 The Firmware shall mã hoá `status` bit 4–6 = `g_test_mode` (3 bit), bit 7 = 0, bit 1–2 = `g_fault` với `FAULT_NN` = 3.
8.2 The PC Monitor shall giải mã `mode = (status >> 4) & 0x07`, có `MODE_NAMES[4]` = "NN" và `FAULT_NAMES[3]` = "NN".
8.3 The PC Monitor `sim_esp32.py` shall phát được khung với mode 4 và các trường khác giữ nguyên (khung `0x01` vẫn 51 byte).
8.4 The PC Monitor `selftest.py` shall chạy qua (mã thoát 0) sau thay đổi.

## Non-Functional Requirements

### Requirement 9: Hiệu năng
**Objective:** Là người làm xe, tôi muốn mạng chạy kịp trong ngắt 1 ms và train xong trong thời gian hợp lý trên máy hiện có.

#### Acceptance Criteria
9.1 The NN Controller shall chạy một lần MLP trên STM32F407 168 MHz trong ≤ 150 µs (`g_nn_us_max`; ước lượng trong spec,
    người dùng đo trên xe).
9.2 While `TEST_NN` chạy 60 s trên xe, the Firmware shall giữ `g_isr_us_max` ≤ 900 µs và `g_overrun_cnt` không tăng.
9.3 The Firmware shall dùng thêm ≤ 8 KB flash cho trọng số và ≤ 512 B RAM cho trạng thái NN.
9.4 The Sim Env shall đạt tổng ≥ 5 giây mô phỏng / giây thực với 10 tiến trình trên máy phát triển (12 luồng)
    (hạ từ 10 sau spike R4-00 đo 5.5 – người dùng chấp nhận, Validation Session 2).
9.5 The Training Pipeline shall chạy hết thu dữ liệu BC + BC + PPO 5 triệu bước trong ≤ 4 giờ trên máy phát triển.

### Requirement 10: Bảo mật & độ tin cậy của quy trình
**Objective:** Là người duy trì dự án, tôi muốn mỗi mô hình truy được nguồn gốc và có cổng kiểm tra tự động, so that
không nạp nhầm mô hình sai hay làm hỏng chế độ PID.

#### Acceptance Criteria
10.1 The Training Pipeline shall chỉ nạp mô hình từ đường dẫn cục bộ trong repo, dùng `torch.load(..., weights_only=True)`
     hoặc file `.zip` SB3 do chính pipeline tạo.
10.2 The Training Pipeline shall ghi `manifest.json` cho mỗi lần chạy: commit git + cờ "dirty", sha256 của `main.c`,
     `params.py`, `nn_policy_weights.h`, seed, phiên bản thư viện, bảng ngẫu nhiên hoá và hệ số thưởng.
10.3 When chạy lại BC với cùng manifest và seed trên CPU, the BC Trainer shall cho trọng số giống hệt (`torch.use_deterministic_algorithms(True)`).
10.4 The gate script `check_nn_all.py` shall chạy: kiểm tra khớp C–torch (6.3, 6.4), bất biến giới hạn an toàn (2.7),
     hồi quy chế độ PID (1.8), kịch bản S1 (7.3), và thoát 0 chỉ khi tất cả đạt.
10.5 The Training Pipeline shall không ghi mật khẩu WiFi hay thông tin cá nhân vào manifest, log hay mô hình.

## Open Questions
- ~~`NN_DIV`~~ đã chốt 5 (200 Hz) bởi spike `task-R4-00` (30/11).
- Ngưỡng 7.3 có thể phải nới sau khi thấy PID baseline trên S2–S4 (PID hiện dao động ~4 Hz, sai số x ~12 cm trên xe thật).
- Hiệu năng 9.1/9.2 chỉ xác nhận được khi người dùng nạp bằng Keil.
