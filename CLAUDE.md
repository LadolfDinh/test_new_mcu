@AGENTS.md

# CLAUDE.md – Xe hai bánh tự cân bằng (STM32F407 + ESP32 + PC)

Trả lời người dùng bằng **tiếng Việt**. Tài liệu trong repo viết tiếng Việt; comment trong code C/ino viết
tiếng Việt **không dấu** (giữ đúng kiểu hiện có).

## Bản đồ repo
- `testNewBrain/` – firmware STM32F407VET, CubeMX 6.18 + Keil MDK-ARM (ARMCLANG 6). **Gần như toàn bộ logic
  nằm trong `Core/Src/main.c`** (PID, Kalman, encoder, telemetry, lệnh PC). Keil project: `MDK-ARM/testNewBrain.uvprojx`.
- `esp32/esp32_bridge/` – firmware ESP32 đang dùng (Arduino, ESP32 Dev Module, core 3.x). Chỉ kiểm CRC và chuyển
  nguyên khung `AA 55` giữa UART2 (921600) và UDP (ESP nghe 4210, PC nghe 4211). `esp_stm_pc/` là bản cũ.
- `pc_monitor/` – app PyQt6 + pyqtgraph: `app.py` (GUI), `link.py` (UDP), `protocol.py` (định dạng khung),
  `tuner.py` (tự chỉnh PID), `sim_esp32.py` (giả lập ESP32+STM32), `selftest.py`.
- `sim_mujoco/` – MuJoCo; `fw_build.py` trích các khối `USER CODE` của `main.c`, thay HAL bằng
  `firmware/hal_stub.h`, biên dịch thành DLL bằng gcc hoặc `python -m ziglang cc`.
- `inverted_pendulum_model/` – mô hình toán cart–pendulum (numpy/sympy/MATLAB).

## Không đọc / không sửa
- `testNewBrain/Drivers/` (HAL + CMSIS của ST), `MDK-ARM/RTE/`, `startup_stm32f407xx.s`: code nhà cung cấp.
- Thư mục `_backup*`, `testNewBrain/Claude outputs/`, `*_truoc_*`: bản sao cũ, đã bị `.gitignore`.
- `pc_monitor/logs/`, `sim_mujoco/results/`, `sim_mujoco/build/`: dữ liệu sinh ra. CSV log rất dài – muốn phân tích
  thì dùng skill `local-ai-delegate` (Codex đọc, trả tóm tắt) thay vì tự đọc.

## Quy tắc firmware STM32
- Chỉ sửa code giữa `/* USER CODE BEGIN x */ … /* USER CODE END x */` trong file CubeMX sinh ra; phần ngoài
  bị xoá khi Generate. Đổi chân/ngoại vi → sửa `testNewBrain.ioc` bằng CubeMX, không sửa tay `MX_*_Init`.
- Mô phỏng phụ thuộc đúng tên khối USER CODE (Includes, PTD, PD, PV, 0, 2, 3, 4) và các hàm `MX_TIMx_Init` – đổi tên/di
  chuyển khối thì sửa `sim_mujoco/fw_build.py`. DLL mô phỏng biên dịch với `-DSIM_BUILD` và `-I Core/Inc`: nhánh
  `#ifdef SIM_BUILD` trong `main.c` chỉ dành cho móc mô phỏng (bản Keil không có); đổi `Core/Inc/nn_*.h` → DLL tự dựng lại.
- Vòng điều khiển chạy trong ngắt TIM6 **1 ms** (`CTRL_TS 0.001f`). Telemetry gửi mỗi `TELEM_DIV`=2 ngắt
  (500 khung/s) và `tick = s_tick_count / 2` (đơn vị 2 ms) – vì vậy `protocol.py` có `CTRL_TS = 0.002`, `TELEM_DIV = 1`.
  Đổi một bên thì phải đổi bên kia.
- Không có toolchain Keil trong PATH của Claude: **không build được firmware ở đây**. Sau khi sửa `main.c`, nói rõ
  người dùng cần build/nạp bằng Keil (F7/F8) và kiểm tra bằng mô phỏng nếu được (skill `robot-verify-no-hw`).
- Giới hạn an toàn (`BAL_*_MAX`, `RPM_REF_MAX`, `DUTY_MAX_PCT`) là bảo vệ phần cứng – không nới mà không hỏi.

## Giao thức (STM32 ↔ ESP32 ↔ PC)
Khung: `AA 55 | type | len | payload | CRC-8` (đa thức 0x07, init 0, tính từ `type` đến hết payload), little-endian.
- STM32 → PC: `0x01` trạng thái (`TelemFrame_t`), `0x02` tham số PID (`ParamsFrame_t`).
- PC → STM32: `0x10` rpm, `0x11` PID góc + góc đặt, `0x12` hỏi tham số, `0x13` góc đặt, `0x14` vị trí đặt x (m), `0x15` đặt mốc x = 0 tại chỗ
  (xác nhận: trường `x_zero_cnt` của khung `0x02`).
- Khung `0x01` 51 byte (`<IffffhhBB5f`, payload 46): byte `status` = bit0 armed | bit1-2 lỗi (3 = NN) | bit3 auto_arm |
  bit4-6 chế độ (4 = `TEST_NN`, mạng nơ-ron) | bit7 = 0. Cuối khung có `x, v, x_ref, ang_ref, gyro` (vị trí/tốc độ xe từ encoder x4,
  vị trí đặt, góc đặt thật = góc đặt gốc + đầu ra PID vị trí, tốc độ nghiêng dθ/dt °/s). Điều khiển: PID vị trí → PID góc → 2 PID động cơ.
Thêm/đổi trường hay lệnh → làm theo skill `robot-protocol-change` (phải sửa đồng thời `main.c`, `protocol.py`,
`sim_esp32.py`; ESP32 không cần nạp lại).

## Bí mật
WiFi SSID/mật khẩu nằm trong `esp32/*/secrets.h` (đã `.gitignore`; mẫu: `secrets.example.h`). Không bao giờ
chép mật khẩu vào `.ino`, README, commit hay prompt gửi AI khác.

## Lệnh hay dùng
```bash
cd pc_monitor && python app.py [--esp-ip <IP>]          # app PC (run.bat tự cài thư viện)
cd pc_monitor && python sim_esp32.py                    # giả lập ESP32+STM32 ở 127.0.0.1
cd sim_mujoco && python run_sim.py | test_speed_pid.py | check_vs_c.py
cd inverted_pendulum_model && PYTHONIOENCODING=utf-8 python pendulum_model.py
cd sim_mujoco && PYTHONIOENCODING=utf-8 ../.venv/Scripts/python -m nn.check_nn_all   # cổng kiểm tra trước khi nạp firmware có NN
```
Mạng nơ-ron (`sim_mujoco/nn/`, spec `specs/nn-balance-policy/`): thư viện ở `.venv` trong repo (không cài global); pipeline
collect_teacher → train_bc → train_ppo → export_c → check_c_parity → evaluate → `export_c --promote` (chỉ khi người dùng đồng ý)
→ check_nn_all; chi tiết trong `sim_mujoco/README.md`. Không sửa tay `Core/Inc/nn_policy_weights.h` (sinh bởi `export_c.py`).
**Mỗi lần train phải giữ phiên bản trước + ghi chú** (người dùng yêu cầu 02/12): `train_ppo`/`train_bc` bắt buộc `--note`, tự lưu vào
`nn/models/archive/<run>/` và `nn/models/HISTORY.md` (git theo dõi; `runs/` bị gitignore). Đổi thưởng/dải ngẫu nhiên → tạo file
`nn/config/env_<tag>.json` mới, không sửa đè `env_default.json`. Sau evaluate/thử xe, ghi kết quả vào mục của phiên bản đó trong HISTORY.md.
Console Windows của máy này không phải UTF-8: chạy script in tiếng Việt với `PYTHONIOENCODING=utf-8`.

## Vấn đề đang mở
- (01/12) **Chế độ 4 `TEST_NN` (mạng nơ-ron)**: header `Core/Inc/nn_policy_weights.h` chứa mô hình PPO
  `ppo_20261130_222921_0ccb4374`, promote bằng `--force` để thử xe thật dù **chưa đạt 7.3** (S3: bám x_ref chậm ~1 cm/s; S5 ngã
  12 % so với PID 46 %). Chờ người dùng báo kết quả chạy thử (Rollout pha 1–3, `specs/nn-balance-policy/design.md`), sau đó
  train tiếp theo phương án (c): tăng hệ số thưởng x (đã thử 01/12: S3 chỉ tốt hơn chút, chưa thay mô hình). **`BOOT_TEST_NN 1U`
  (01/12, người dùng yêu cầu): bật nguồn là chạy NN**; về PID: `g_test_mode` = 3 trong Watch hoặc `BOOT_TEST_NN 0U` (bắt buộc
  khi nạp lại header giữ chỗ – có `#error`). PID không đổi (`check_pid_regression`).
  **(02/12) Xe thật: chạy 1 chiều mượt, giữ vị trí thì rung.** Chưa có log NN thật (log 01/12 đều là chế độ 3). Chẩn đoán mô phỏng:
  NN đổi chiều duty ~45 lần/s, mỗi lần nhảy ±60 % PWM do bù vùng chết `MOTOR*_DEADZONE_PCT`; nếu vùng chết thật < 60 % (mô phỏng
  `MOTOR_L` ×0.5 → 44 %) răng chạy qua khe 13 lần/s, rung ~7 Hz; log PID thật khớp độ rơ ~1.5° hơn 1°. Thưởng cũ gần như không
  phạt rung. Đã train 2 lần tinh chỉnh PPO (`env_vib`, `env_band` – xem `nn/models/HISTORY.md`): **cả hai suy giảm** (ngã 6 → 44 %,
  mạng học trôi/đứng lệch x), không nạp; PPO tinh chỉnh đang bất ổn (cả 01/12 cũng không vượt điểm xuất phát). **Thêm `NN_COAST_PCT`
  4 % (02/12)**: chế độ NN |duty| < 4 % thì thả trôi thay vì nhảy lên 60 % – mô phỏng (vùng chết 44 %, độ rơ 1.5°) rung 16.5 → 9.7 °/s,
  PID giống hệt từng bit. Chờ người dùng nạp Keil và báo kết quả. Tiêu chí S3 mới: lệch **trung bình** < 5 cm, dao động ±10 cm được phép.
- (07/12) **Mạng train không độ rơ `ppo_20261207_141352`** (người dùng yêu cầu; `env_nobl.json`: `"backlash": false`, khối lượng ±10 %,
  trọng tâm ±20 %): mô phỏng không rơ đạt hết trừ S4, nhưng độ rơ ≥ 0.8° thì rung ~11 Hz (1°: 22 °/s; 1.5° + vùng chết 44 %: 70 °/s).
  **Chưa promote; không nạp khi hộp số còn rơ ≥ 0.8°.** `S1_osc` của `evaluate.py` chỉ đo 1–10 Hz nên không thấy rung này.
- (29/11) **Hộp số 2 bánh có độ rơ ~1°** (động cơ quay ~1° ở trục ra thì bánh mới nhận lực). Mô phỏng phải luôn bật
  `BACKLASH_DEG` trong `sim_mujoco/params.py` cho tới khi người dùng báo đã xử lý xong (hoặc không xử lý được).
  Thông số vật lý trong `params.py` được khớp với log thật bằng `sim_mujoco/fit_real.py`. Xe đã cân (30/11): 720 g, trọng tâm
  cách trục 2.5 cm (±10 %) → khi khớp, khối lượng và trọng tâm chỉ được chạy ±10 % (`MEAS_*`).
- (30/11) Đã sửa `Auto_Arm_Poll`: trước đây `t_ok = 0` nên lúc bật nguồn bỏ qua thời gian giữ 0.5 s, và động cơ chạy khi Kalman
  vừa khởi tạo (K0 = 0.5) → mô phỏng hay ngã lúc khởi động. Chờ người dùng nạp lại bằng Keil và xác nhận trên xe thật.
- (28/11) Đã sửa `fw_build.py`/`hal_stub.h` cho TIM1 CH2 + UART RX DMA; mô phỏng chạy lại được. Gửi lệnh PC vào
  STM32 mô phỏng: `s.fw.uart_rx(protocol.build_set_x(0.3))` (phụ thuộc tên `s_cmd_rx`, `s_hdma_usart1_rx`, `CMD_RX_BUF`).
- CubeMX 6.18 có thể sinh code không giao diện: `jre/bin/java.exe -jar STM32CubeMX.exe -q <script>` (script:
  `config load <ioc>` / `project generate` / `exit`). Nó viết lại định dạng `.uvprojx` (chỉ bỏ các thẻ rỗng).
