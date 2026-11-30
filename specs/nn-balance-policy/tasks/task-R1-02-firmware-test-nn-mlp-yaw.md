# Task R1-02: Firmware – chế độ `TEST_NN`: MLP C, header trọng số giữ chỗ, PI lệch hướng, móc `SIM_BUILD`

**Requirement:** R1 — Chế độ điều khiển NN trong firmware
**Status:** pending
**Priority:** P1
**Estimated Effort:** 4h
**Dependencies:** tasks/task-R1-01-firmware-nn-obs-vcmd-teacher.md
**Spec:** specs/nn-balance-policy/

## Objective
Thêm đường chạy `TEST_NN` (4) vào `Control_Step`: tính MLP 8-32-32-1 bằng C từ `nn_policy_weights.h`, giữ duty chung
`NN_DIV` ms, chia 2 bánh bằng PI lệch hướng mỗi 1 ms, đo thời gian suy luận; và móc `#ifdef SIM_BUILD` để Python cấp hành
động khi train. Kèm header giữ chỗ để firmware biên dịch được trước khi có mô hình.

## Constraints
- **MUST**: Đúng Contract C2 (kiến trúc, clamp, `NN_Commit`), C3 (nhịp, thứ tự, móc), C4 (header), C10 (tên hằng/biến).
- **MUST**: Mỗi ngắt gọi `Motor_Set` cho mỗi động cơ đúng 1 lần (kể cả nhánh `SIM_BUILD`: lần gọi nằm trong `NN_SimApply`).
- **MUST**: Nhánh `g_nn_ext` / `g_nn_wait` / `NN_SimApply` nằm trong `#ifdef SIM_BUILD` – bản Keil không có; thêm
  `#if defined(SIM_BUILD) && defined(__ARMCC_VERSION)` / `#error "SIM_BUILD chi dung cho mo phong"` (red team #4: lỡ định nghĩa
  trong Keil thì firmware sẽ chờ Python mãi ở mỗi bước NN). <!-- Updated: Red team #4 -->
- **MUST**: `#include "nn_policy_weights.h"` trong khối `USER CODE BEGIN Includes`; kiểm `#error` ở khối PD (sau `NN_OBS_VER`).
- **SHOULD**: Vòng lặp MLP dạng đơn giản (2 vòng for lồng, tích luỹ float) – để ARMCLANG tự tối ưu; dùng `tanhf`.
- **MUST NOT**: Đổi `Motor_Set`, `PID_Update`, chuỗi PID, giới hạn an toàn. Bảo vệ riêng NN để task R2-01.

## Implementation Steps

- [x] 1. Header trọng số
  - [x] 1.1 Tạo `testNewBrain/Core/Inc/nn_policy_weights.h` giữ chỗ
    - Đúng khung Contract C4: `NN_MODEL_VALID 0U`, `NN_MODEL_ID "placeholder"`, `NN_TRAINED_OBS_VER 1U`,
      `NN_TRAINED_DIV` = `NN_DIV` đã chốt, mảng toàn 0 (`{0}`), comment "TU SINH boi sim_mujoco/nn/export_c.py - KHONG SUA TAY".
    - Header-only: không cần thêm vào `.uvprojx` (đường dẫn `../Core/Inc` đã có trong IncludePath của Keil).
    - _Requirements: 6.5, 1.2_
  - [x] 1.2 Include + kiểm phiên bản trong `main.c`
    - Khối Includes: `#include "nn_policy_weights.h"`.
    - Khối PD (sau hằng NN): `#if (NN_TRAINED_OBS_VER != NN_OBS_VER) || (NN_TRAINED_DIV != NN_DIV)` /
      `#error "nn_policy_weights.h khong khop NN_OBS_VER / NN_DIV: train lai hoac xuat lai"` / `#endif`;
      `typedef char NN_dim_check[(NN_IN == 8 && NN_H1 == 32 && NN_H2 == 32) ? 1 : -1];` (kiểu như `TelemFrame_size_check`).
    - _Requirements: 2.6_

- [x] 2. Suy luận và áp lệnh
  - [x] 2.1 `static float NN_Forward(const volatile float *obs)`
    - `h1[j] = tanhf(NN_B1[j] + Σ_i NN_W1[j][i]·obs[i])`, `h2[k] = tanhf(NN_B2[k] + Σ_j NN_W2[k][j]·h1[j])`,
      `y = NN_B3[0] + Σ_k NN_W3[k]·h2[k]`; mảng tạm trên stack (2 × 32 float = 256 B).
    - Đo `g_nn_us` bằng `DWT->CYCCNT` quanh lời gọi; cập nhật `g_nn_us_max`.
    - _Requirements: 1.2, 1.10, 9.1_
  - [x] 2.2 `static uint8_t NN_Commit(float y)`
    - Kiểm hữu hạn bằng biểu thức không phụ thuộc thư viện: `(y == y) && (fabsf(y) < 1.0e30f)` (red team #8: MicroLIB/Keil có
      thể thiếu `isfinite`; cần Keil **không** bật `-ffast-math` – nhắc người dùng xem Options for Target → C/C++).
      <!-- Updated: Red team #8 -->
    - Nếu không hữu hạn → trả 0 (R2-01 xử lý lỗi); ngược lại `u = Clampf(y, -1, 1)`, `s_nn_a2 = s_nn_a1`, `s_nn_a1 = u`,
      `g_nn_u = u`, `s_nn_duty = u * DUTY_MAX_PCT`; trả 1.
    - _Requirements: 1.2, 1.4_
  - [x] 2.3 PI lệch hướng `g_pid_yaw` + `static void NN_YawSplit(float *d1, float *d2)`
    - Hằng PD: `NN_YAW_KP 1.0f`, `NN_YAW_KI 10.0f`, `NN_YAW_DUTY_MAX 15.0f`; `PID_Init(&g_pid_yaw, NN_YAW_KP, NN_YAW_KI, 0, 0,
      1.0f, MOT_KAW, NN_YAW_DUTY_MAX)` trong khối USER CODE 2 (cạnh 4 PID cũ).
    - `u_yaw = PID_Update(&g_pid_yaw, -(g_rpm1 - g_rpm2), 0.0f, CTRL_TS)`; `*d1 = s_nn_duty + u_yaw`; `*d2 = s_nn_duty - u_yaw`.
    - Reset `g_pid_yaw`, `s_nn_duty` ở khối reset bước 3 (cùng `PID_Reset` khác).
    - _Requirements: 1.3, 1.5_
  - [x] 2.4 `case TEST_NN` trong `Control_Step`
    - Bước NN (`s_nn_div == 0`): `NN_ComputeObs(v_eff)`; `#ifdef SIM_BUILD if (g_nn_ext) { g_nn_wait = 1U; return; } #endif`;
      `y = NN_Forward(g_nn_obs)`; `NN_Commit(y)` (giá trị trả dùng ở R2-01).
    - Mọi ngắt: `NN_YawSplit(&d1, &d2)` → rơi xuống `Motor_Set(1, d1); Motor_Set(2, d2);` chung. `g_rpm_ref = 0` ở chế độ này.
    - Bước NN ở `TEST_NN` không cập nhật `g_nn_teacher_u` (chỉ `TEST_BALANCE`).
    - _Requirements: 1.1, 1.2, 1.3_
  - [x] 2.5 Móc mô phỏng `#ifdef SIM_BUILD`
    - PV: `volatile uint8_t g_nn_ext = 0U, g_nn_wait = 0U;`
    - Khối 0: `void NN_SimApply(float u)` (không `static`, để wrapper gọi): `NN_Commit(u)` (NaN → R2-01), `NN_YawSplit`,
      `Motor_Set(1, d1)`, `Motor_Set(2, d2)`, `g_nn_wait = 0U`.
    - _Requirements: 1.9_
  - [x] 2.6 Biến Watch
    - PV: `volatile float g_nn_u; volatile uint32_t g_nn_us, g_nn_us_max; PID_t g_pid_yaw;` static `s_nn_duty`.
    - _Requirements: 1.10_

- [x] 3. Chỉnh PI lệch hướng trong mô phỏng
  - [x] 3.1 Thử với `FwSim(mode=4, nn_ext=True)`, Python cấp `u` = 0.3·sin(2π·0.5·t) (xe nhấc bánh: `LIFTED` True),
    `WHEEL_TORQUE_SCALE_L = 0.9`
    - Đo `|rpm1 − rpm2|` rms; chọn `NN_YAW_KP/KI` cho rms ≤ 5 rpm và không dao động (ghi số vào Progress Log).
    - _Requirements: 1.3_

- [x] 4. Test coverage cho R1-02 (bổ sung `check_firmware_nn.py`)
  - [x] 4.1 Ca `nn_cadence`: `mode=4, nn_ext=True` – `nn_pending` xuất hiện đúng mỗi `NN_DIV` ngắt; `apply_nn(u)` đặt
    `g_nn_u = clamp(u)`; obs[6]/obs[7] ở bước sau = u, u trước.
    - _Requirements: 1.1, 1.4, 1.9_
  - [x] 4.2 Ca `hold_and_yaw`: giữa 2 bước NN `g_duty1 + g_duty2 = 2·s_nn_duty` (± lượng tử 0.5 % của `Motor_Set`) và
    `g_duty1 − g_duty2 = 2·u_yaw` cùng dấu với `−(rpm1 − rpm2)`.
    - _Requirements: 1.3_
  - [x] 4.3 Ca `c_forward_zero`: với header giữ chỗ (trọng số 0), `sim_nn_forward(obs)` = 0.0 cho 100 vector ngẫu nhiên.
    (Đường MLP C trong vòng kín + `g_nn_us` được kiểm ở R6-01 khi đã có mô hình hợp lệ; từ R2-01 trở đi `TEST_NN` với
    header giữ chỗ không arm được.)
    - _Requirements: 1.2_
  - [x] 4.4 Ca `reset_on_arm`: tắt/bật lại → `s_nn_a1/a2` (obs[6]/[7]) = 0 và bước đầu sau khi arm là bước NN.
    - _Requirements: 1.5_
  - [x] 4.5 Hồi quy: `check_pid_regression.py` vẫn đạt.
    - _Requirements: 1.8_

## Related Files

| Path | Action | Description |
|---|---|---|
| `testNewBrain/Core/Inc/nn_policy_weights.h` | Create | Header giữ chỗ (Contract C4) |
| `testNewBrain/Core/Src/main.c` | Modify | Includes, PD, PV, 0, 2: MLP, Commit, PI lệch hướng, `case TEST_NN`, `NN_SimApply` |
| `sim_mujoco/nn/check_firmware_nn.py` | Modify | Thêm 4 ca chế độ NN |

## Completion Criteria
- [x] `check_firmware_nn.py` (ca cũ + 4 ca mới) và `check_pid_regression.py` thoát 0.
- [x] `fw_sim.c` sinh ra có `sim_nn_apply`, `sim_nn_forward` (wrapper R3-01 kích hoạt).
- [x] Hệ số PI lệch hướng cuối cùng ghi trong main.c và Progress Log kèm số đo rms.
- [ ] Nhắc người dùng build Keil (F7): không lỗi, không cảnh báo mới; bản Keil không có ký hiệu `NN_SimApply` (xem file .map).

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.check_firmware_nn && python -m nn.check_pid_regression`
  - Expected proof: thoát 0; in `8/8 cases OK`.
- [x] Artifact / runtime verification
  - Inspect: `testNewBrain/Core/Inc/nn_policy_weights.h`, `sim_mujoco/build/fw_sim.c`
  - Expect: header đúng khung C4 với `NN_MODEL_VALID 0U`; `fw_sim.c` có `#define SIM_BUILD`-dependent code + 2 wrapper.
- [x] Contract / negative-path verification
  - Check: sửa tạm `NN_TRAINED_DIV` trong header khác `NN_DIV` rồi dựng DLL.
  - Expect: biên dịch lỗi với thông báo `#error ... khong khop NN_OBS_VER / NN_DIV`; khôi phục header sau đó.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| ±u_yaw nhỏ thành ±60 % thật do bù vùng chết khi u ≈ 0 | Medium | `NN_YAW_DUTY_MAX`; đo Δω rms và |duty| ở R7-01 |
| `return` sớm trong nhánh SIM bỏ sót telemetry | Low | Telemetry nằm trong `Control_Tick` sau `Control_Step` – vẫn chạy |
| Mảng `static const` trong header bị nhân bản nếu include nhiều nơi | Low | Chỉ `main.c` include |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: tạo `Core/Inc/nn_policy_weights.h` giữ chỗ (C4, `NN_MODEL_VALID 0U`, `NN_TRAINED_DIV 5U`); `main.c`:
  include header, `#error` khi lệch `NN_OBS_VER`/`NN_DIV`, `#error` khi `SIM_BUILD` + ARMCLANG, `NN_dim_check`,
  `NN_YAW_KP 1.0f / KI 10.0f / DUTY_MAX 15.0f`, biến `g_nn_u`, `g_nn_us(_max)`, `g_pid_yaw`, `s_nn_duty`, (SIM) `g_nn_ext`,
  `g_nn_wait`; hàm `NN_Forward` (đo DWT), `NN_Commit` (kiểm hữu hạn không dùng isfinite), `NN_YawSplit`, (SIM)
  `NN_SimApply`; `case TEST_NN`; reset `g_pid_yaw` + `s_nn_duty`; `PID_Init(&g_pid_yaw…)` ở USER CODE 2. NaN hiện chỉ đặt
  duty 0 – tắt máy + `FAULT_NN` để R2-01. `check_firmware_nn.py` thêm 4 ca.
- Chỉnh PI lệch hướng (bánh nhấc, u = 0.3·sin 0.5 Hz, 6 s): không PI |w1−w2| rms 8.4 rpm; KP/KI 0.5/5 → 5.6; **1/10 → 4.2**
  (rung d1−d2 > 5 Hz 6 %, do lượng tử encoder 3 rpm, không tăng dần); 2/20 → 3.3 (rung 10 %); 4/40 → 3.1 (rung 17 %).
  Giữ 1/10 (đạt ≤ 5 rpm, rung vừa phải). Bánh trái yếu 0.7, u = 0.5: d1 − d2 TB +5.9 %, w1 − w2 TB −0.04 rpm.
- Kiểm: `check_firmware_nn` 8/8 (thêm `nn_cadence` khoảng cách 5 ngắt + clamp + lịch sử; `hold_and_yaw` sai số duty chung
  7.6e-7; `c_forward_zero` 0.0; `reset_on_arm` bước NN ngay ngắt tự chạy lại sau 499 ngắt, obs[6..7] = 0, yaw uI = 0),
  `check_pid_regression` 3/3 bit-identical, `check_fwsim_hooks` 4/4, `common --selftest` OK; header test `NN_TRAINED_DIV 1U`
  → biên dịch lỗi đúng thông báo `#error`. `fw_sim.c` có `sim_nn_apply` + `sim_nn_forward`.
- Sửa spec R6-01: `g_nn_us` luôn 0 trong mô phỏng (DWT không trôi trong 1 ngắt).
- Còn lại: người dùng build Keil (F7) kiểm ARMCLANG + xem `.map` không có `NN_SimApply` (gộp khi xong task firmware).
