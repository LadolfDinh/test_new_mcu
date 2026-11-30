# Task R2-01: Firmware – bảo vệ an toàn cho chế độ `TEST_NN`

**Requirement:** R2 — An toàn của chế độ NN
**Status:** pending
**Priority:** P0
**Estimated Effort:** 3h
**Dependencies:** tasks/task-R1-02-firmware-test-nn-mlp-yaw.md
**Spec:** specs/nn-balance-policy/

## Objective
Đảm bảo `TEST_NN` có ít nhất mọi bảo vệ của `TEST_BALANCE` (không arm khi nghiêng/mất cảm biến, tắt khi ngã) và thêm
bảo vệ riêng cho mạng: chặn mô hình giữ chỗ, tắt khi đầu ra NaN, tắt khi bánh chạy quá tốc độ kéo dài.

## Constraints
- **MUST**: Giữ nguyên giá trị mọi giới hạn ở 2.7 (`common.check_safety_defines()` = []).
- **MUST**: Lỗi NN dùng `FAULT_NN 3U` (vừa 2 bit `status`); tắt động cơ trong **cùng ngắt** phát hiện lỗi (`armed = 0` → `Motor_StopAll`).
- **MUST**: `Button_Poll` không đổi (K1 vẫn dừng hẳn ở mọi chế độ – 2.8).
- **MUST NOT**: Đổi hành vi `TEST_OPEN_LOOP`, `TEST_SPEED_PID`, `TEST_BALANCE` (`check_pid_regression.py` vẫn đạt).

## Implementation Steps

- [ ] 1. Điều kiện cho chạy
  - [ ] 1.1 `Can_Arm()`
    - Mục đích: xe không tự chạy khi đang nằm/mất cảm biến hoặc khi chưa có mô hình thật.
    - Nhánh hiện tại `if (g_test_mode != TEST_BALANCE) return 1U;` → đổi thành: chế độ ∉ {`TEST_BALANCE`, `TEST_NN`} → 1;
      `TEST_NN` và `NN_MODEL_VALID == 0U` → 0; sau đó kiểm MPU + góc như `TEST_BALANCE`.
    - Ngoại lệ duy nhất: `#ifdef SIM_BUILD` và `g_nn_ext != 0` (Python cấp hành động lúc train, không dùng trọng số C)
      → bỏ qua kiểm `NN_MODEL_VALID`. Bản Keil không có ngoại lệ này.
    - _Requirements: 2.1, 2.5_
  - [ ] 1.2 Phòng thủ trong `Control_Step`
    - Nếu `mode == TEST_NN` và `NN_MODEL_VALID == 0U` mà `armed` (vd ai đó ghi `g_armed = 1` trong Watch) → `armed = 0`,
      `g_fault = FAULT_NN` (cùng ngoại lệ `SIM_BUILD` + `g_nn_ext` như 1.1).
    - _Requirements: 2.5_

- [ ] 2. Tắt khi đang chạy
  - [ ] 2.1 Bước 2 của `Control_Step` (mất MPU / nghiêng > `FALL_ANGLE_DEG`) áp cho `mode == TEST_BALANCE || mode == TEST_NN`.
    - _Requirements: 2.2_
  - [ ] 2.2 Trip tốc độ
    - Hằng PD: `FAULT_NN 3U`, `NN_RPM_TRIP 110.0f` (= `RPM_REF_MAX` + 10, comment: PID không bao giờ đặt quá 100 rpm),
      `NN_TRIP_MS 200U`; static `s_nn_trip_ms`.
    - Ở `TEST_NN` armed: nếu `fabsf(g_rpm1) > NN_RPM_TRIP || fabsf(g_rpm2) > NN_RPM_TRIP` → `s_nn_trip_ms++` (mỗi ngắt 1 ms)
      ngược lại `= 0`; `>= NN_TRIP_MS` → `armed = 0`, `g_fault = FAULT_NN`. Reset `s_nn_trip_ms` ở khối reset bước 3.
    - _Requirements: 2.3_
  - [ ] 2.3 NaN
    - Ở bước NN (đường C) và trong `NN_SimApply`: nếu `NN_Commit(y) == 0` → `s_nn_duty = 0`, `g_armed = 0`,
      `g_fault = FAULT_NN`, `Motor_StopAll()` (trong `Control_Step` dùng biến `armed` cục bộ + `return` sau `Motor_StopAll`
      như nhánh `armed == 0` hiện có).
    - _Requirements: 2.4_
  - [ ] 2.4 Trip lệch vị trí (red team #3)
    - Mục đích: mạng chỉ thấy x kẹp ±1 m; nếu xe trôi xa hơn thì mạng "mù" hướng về → tắt thay vì chạy tiếp vào tường.
    - Hằng PD `NN_X_TRIP_M 1.5f`; ở `TEST_NN` armed: `fabsf(g_x_m - g_x_ref_m) > NN_X_TRIP_M` → `armed = 0`, `g_fault = FAULT_NN`.
    - <!-- Updated: Red team #3 — them trip lech x -->
    - _Requirements: 2.9_

- [ ] 3. Test coverage cho R2-01 (bổ sung `check_firmware_nn.py`)
  - [ ] 3.1 Ca `no_arm_tilted`: `mode=4`, mô hình hợp lệ giả (header tạm trong thư mục test với trọng số 0 và
    `NN_MODEL_VALID 1U`, dựng bằng `build(tag='safetytest', inc_dir=<thư mục test>)` – tham số của R3-01), giữ xe nghiêng
    15° → `g_armed` vẫn 0 sau 3 s; θ0 = 0 → arm sau 0.5 s.
    - _Requirements: 2.1_
  - [ ] 3.2 Ca `no_arm_placeholder`: header giữ chỗ, `nn_ext=False`, θ0 = 0 → `g_armed` = 0 sau 3 s; ép `g_armed = 1` →
    ngắt sau đặt lại 0, `g_fault` = 3. Ca đối chứng: cùng header, `nn_ext=True` → arm sau 0.5 s (ngoại lệ train).
    - _Requirements: 2.5_
  - [ ] 3.3 Ca `fall_trip`: `nn_ext=True`, cấp `u = +1` liên tục trên sàn → xe ngã; `g_armed` = 0 và `g_fault` = 2 khi
    |góc| > 30°, trong cùng ngắt vượt ngưỡng (so `angle_est` log).
    - _Requirements: 2.2_
  - [ ] 3.4 Ca `rpm_trip`: `LIFTED` True, `nn_ext=True`, `u = +1`, override vật lý **chỉ cho test** `V_BATT` = 14.0 V
    (không nhấc bánh ~105–111 rpm ở 12–12.6 V, chưa chắc vượt 110) → rpm > 110 liên tục 200 ms thì `g_fault` = 3, động cơ tắt;
    kèm ca âm: `u = +1` ở 12.0 V trong 1 s mà rpm < 110 → không trip. Không đổi `NN_RPM_TRIP` trong main.c.
    - _Requirements: 2.3_
  - [ ] 3.5 Ca `nan`: `apply_nn(float('nan'))` → `g_fault` = 3, `g_duty1 = g_duty2 = 0` ngay ngắt đó.
    - _Requirements: 2.4_
  - [ ] 3.6 Ca `k1`: mô phỏng nhấn K1 (`sim_set_input` chân `BTN_K1` trong 50 ms) khi `TEST_NN` đang chạy → `g_armed` = 0, `g_auto_arm` = 0.
    - _Requirements: 2.8_
  - [ ] 3.7 Bất biến: `check_safety_defines()` = [] và `check_pid_regression.py` đạt.
    - _Requirements: 2.7_
  - [ ] 3.8 Phiên bản: đã kiểm ở R1-02 (`#error`) – nhắc lại trong `check_firmware_nn.py --list`.
    - _Requirements: 2.6_
  - [ ] 3.9 Ca `x_trip`: `nn_ext=True`, ghi `g_x_ref_m = -1.6` khi xe đứng ở x ≈ 0 → ngắt kế tiếp `g_armed` = 0, `g_fault` = 3;
    ca âm: `g_x_ref_m = -1.4` → không trip.
    - _Requirements: 2.9_

## Related Files

| Path | Action | Description |
|---|---|---|
| `testNewBrain/Core/Src/main.c` | Modify | `Can_Arm`, bước 2 `Control_Step`, trip rpm, trip lệch x, NaN, hằng `FAULT_NN`, `NN_RPM_TRIP`, `NN_TRIP_MS`, `NN_X_TRIP_M` |
| `sim_mujoco/nn/check_firmware_nn.py` | Modify | 9 ca an toàn |

## Completion Criteria
- [ ] 9 ca an toàn đạt; các ca R1 cũ vẫn đạt.
- [ ] `check_safety_defines()` trả `[]`.
- [ ] `check_pid_regression.py` thoát 0.
- [ ] Nhắc người dùng build Keil (F7).

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.check_firmware_nn && python -m nn.check_pid_regression && python -m nn.common --selftest`
  - Expected proof: thoát 0; in `16/16 cases OK` (hoặc đúng tổng số ca), `safety_changed=[]`.
- [ ] Artifact / runtime verification
  - Inspect: `main.c` hàm `Can_Arm`, `Control_Step` bước 2
  - Expect: cả `TEST_BALANCE` và `TEST_NN` qua cùng nhánh kiểm MPU + góc; `NN_MODEL_VALID` được kiểm.
- [ ] Contract / negative-path verification
  - Check: ca `nan`, `rpm_trip`, `x_trip`, `no_arm_placeholder`.
  - Expect: động cơ tắt trong ngắt phát hiện, `g_fault` = 3.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Mô phỏng không đạt 110 rpm nên không kiểm được trip | Medium | Header test hạ ngưỡng (không đổi main.c); ghi lại |
| Trip rpm tắt nhầm khi xe chạy nhanh hợp lệ | Low | v_cmd ≤ 0.2 m/s ≈ 58 rpm; ngưỡng 110 rpm cách xa |
| Bỏ sót đường `NN_SimApply` (chỉ mô phỏng) khi kiểm NaN | Low | Ca `nan` đi qua đúng đường đó |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
