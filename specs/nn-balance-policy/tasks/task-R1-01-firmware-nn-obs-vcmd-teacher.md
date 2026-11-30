# Task R1-01: Firmware – vector quan sát, tích phân v_cmd, nhãn giáo viên ở `TEST_BALANCE`

**Requirement:** R1 — Chế độ điều khiển NN trong firmware
**Status:** pending
**Priority:** P1
**Estimated Effort:** 3h
**Dependencies:** tasks/task-R4-00-spike-bc-feasibility.md, tasks/task-R3-01-fw-build-and-fwsim-nn-hooks.md
**Spec:** specs/nn-balance-policy/

## Objective
Thêm vào `main.c` phần dùng chung cho cả chế độ PID và NN: hằng/biến NN, hàm `NN_ComputeObs` theo Contract C1, tích
phân `g_v_cmd_mps` vào `g_x_ref_m`, nhãn giáo viên `g_nn_teacher_u` và lịch sử a(t−1), a(t−2) ở `TEST_BALANCE` – sao cho
duty của chuỗi PID **không đổi một bit** khi `g_v_cmd_mps` = 0.

## Constraints
- **MUST**: Chỉ sửa trong khối USER CODE (PD, PV, 0) của `testNewBrain/Core/Src/main.c`; comment tiếng Việt không dấu.
- **MUST**: Dùng `NN_DIV` do spike R4-00 chốt (design.md C3); các hằng khác đúng Contract C10.
- **MUST**: Thứ tự tính trong `Control_Step`: bước 1/1b (rpm, x, v) → tích phân v_cmd (1.6) → … → PID → `Motor_Set` →
  nhãn giáo viên + dịch lịch sử (chỉ ở bước NN). `NN_ComputeObs` gọi ở bước NN, **sau** tích phân v_cmd, **trước** PID.
- **MUST NOT**: Đổi thứ tự hay công thức của chuỗi PID; đổi bất kỳ giới hạn an toàn nào (2.7).
- **MUST NOT**: Thêm `TEST_NN` vào `switch` ở task này (R1-02 làm).

## Implementation Steps

- [x] 1. Hằng và biến
  - [x] 1.1 Khối PD: hằng Contract C10 phần quan sát
    - `TEST_NN 4U` (chỉ khai báo, chưa dùng), `NN_DIV`, `NN_OBS_VER 1U`, `NN_OBS_CLIP 5.0f`, `NN_SC_ANGLE_DEG 10.0f`,
      `NN_SC_GYRO_DPS 200.0f`, `NN_SC_V_MPS 0.5f`, `NN_X_CLAMP_M 1.0f`, `NN_SC_DW_RPM 50.0f`, `NN_V_CMD_MAX_MPS 0.20f`.
    - Comment khối giải thích: thứ tự 8 đầu vào, đổi bảng → tăng `NN_OBS_VER` và train lại.
    - _Requirements: 1.1_
  - [x] 1.2 Khối PV: `volatile float g_v_cmd_mps = 0.0f; volatile float g_nn_obs[8]; volatile float g_nn_teacher_u;`
    và `static float s_nn_a1, s_nn_a2; static uint8_t s_nn_div;`
    - Kiểm tra regex `gnames` của `fw_build.py` nhận `g_nn_obs` (mảng) để `sim_addr` xuất được.
    - _Requirements: 1.10_

- [x] 2. Hàm và tích hợp
  - [x] 2.1 `static float NN_VcmdEff(void)` + tích phân x_ref
    - Mục đích: cho phép "chạy với tốc độ v_cmd" mà x vẫn là sai số vị trí (người dùng chọn: x = x − x_ref).
    - `v = Clampf(g_v_cmd_mps, -NN_V_CMD_MAX_MPS, NN_V_CMD_MAX_MPS)`; nếu (`v > 0` và `g_x_ref_m >= POS_REF_MAX_M`) hoặc
      (`v < 0` và `g_x_ref_m <= -POS_REF_MAX_M`) → 0.
    - Trong `Control_Step`, khi `armed` và `mode` ∈ {`TEST_BALANCE`, `TEST_NN`}: `g_x_ref_m = Clampf(g_x_ref_m + v*CTRL_TS,
      -POS_REF_MAX_M, POS_REF_MAX_M)` – đặt sau bước 1b, trước bước 2. Với `g_v_cmd_mps` = 0 → phép cộng 0.0f → không đổi bit.
    - _Requirements: 1.6_
  - [x] 2.2 `static void NN_ComputeObs(float v_cmd_eff)` đúng bảng C1
    - 8 phần tử, mỗi phần tử `Clampf(·, -NN_OBS_CLIP, NN_OBS_CLIP)`; obs[3] kẹp `g_x_m − g_x_ref_m` vào ±`NN_X_CLAMP_M` trước khi chia.
    - Ghi vào `g_nn_obs[]` (volatile) – nguồn duy nhất cho cả firmware lẫn Python.
    - _Requirements: 1.1, 1.4_
  - [x] 2.3 Nhịp `NN_DIV` + reset
    - `s_nn_div`: tăng mỗi ngắt khi armed, quay vòng `NN_DIV`; bước NN khi `s_nn_div == 0` trước khi tăng.
    - Ở khối reset bước 3 (`armed`/`mode` đổi): `s_nn_a1 = s_nn_a2 = 0; s_nn_div = 0;` (cùng chỗ `PID_Reset`).
    - _Requirements: 1.5_
  - [x] 2.4 Nhãn giáo viên ở `TEST_BALANCE`
    - Ở bước NN: gọi `NN_ComputeObs(v_eff)` trước PID; sau `Motor_Set(1/2)`:
      `g_nn_teacher_u = Clampf(0.5f*(g_duty1 + g_duty2)/DUTY_MAX_PCT, -1, 1); s_nn_a2 = s_nn_a1; s_nn_a1 = g_nn_teacher_u;`
    - Không đọc/ghi biến PID → duty không đổi.
    - _Requirements: 1.7, 1.8_

- [x] 3. Test coverage cho R1-01
  - [x] 3.1 `sim_mujoco/nn/check_pid_regression.py`
    - Dựng `fw_sim_baseline.dll` từ `sim_mujoco/nn/baseline/main_baseline.c` (tag `baseline`) và DLL hiện tại; chạy
      `FwSim(mode=3)` 10 s với seed 0, 1, 2 (θ0 = 3°, có đẩy 1.5 N tại 4 s); so `g_duty1`, `g_duty2`, `angle_est`, `x_fw`
      **bằng nhau từng phần tử** (`numpy.array_equal`). Thoát 0 nếu đạt.
    - _Requirements: 1.8_
  - [x] 3.2 `sim_mujoco/nn/check_firmware_nn.py` (tạo mới, các task sau bổ sung)
    - Ca `obs_formula`: `FwSim(mode=3)` 3 s; ở mỗi bước NN đọc `g_nn_obs` và tính lại C1 từ `g_angle_deg, g_gyro_dps,
      g_v_mps, g_x_m, g_x_ref_m, g_rpm1, g_rpm2, g_bal_setpoint_deg` (Python làm "oracle" trong test) → sai số ≤ 1e-6.
    - Ca `history`: obs[6] ở bước k = `g_nn_teacher_u` ở bước k−1; obs[7] = ở bước k−2; nhịp đúng `NN_DIV` ngắt.
    - Ca `vcmd`: `g_v_cmd_mps = 0.15` trong 2 s → `g_x_ref_m` tăng 0.30 ± 0.001 m; `g_v_cmd_mps = 5` → bị kẹp 0.20 m/s;
      `g_x_ref_m = 1.99`, `g_v_cmd_mps = 0.2` → dừng ở 2.0 và obs[5] = 0.
    - Ca `clip`: ép `g_bal_setpoint_deg = -60` → obs[0] = 5.0 đúng (kẹp), không NaN.
    - _Requirements: 1.1, 1.4, 1.5, 1.6, 1.7_

## Related Files

| Path | Action | Description |
|---|---|---|
| `testNewBrain/Core/Src/main.c` | Modify | Khối PD, PV, 0 (Control_Step): hằng, biến, `NN_VcmdEff`, `NN_ComputeObs`, nhãn giáo viên |
| `sim_mujoco/nn/check_pid_regression.py` | Create | Hồi quy từng bit chế độ PID |
| `sim_mujoco/nn/check_firmware_nn.py` | Create | Kiểm quan sát, lịch sử, v_cmd |

## Completion Criteria
- [x] `check_pid_regression.py` thoát 0 (duty PID giống từng bit bản cũ khi v_cmd = 0).
- [x] `check_firmware_nn.py` 4 ca `obs_formula`, `history`, `vcmd`, `clip` đạt.
- [x] `g_nn_obs`, `g_v_cmd_mps`, `g_nn_teacher_u` đọc được qua `sim_addr`.
- [ ] Người dùng được nhắc build Keil (F7) để chắc không lỗi biên dịch ARMCLANG (Claude không build được Keil).

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.check_pid_regression && python -m nn.check_firmware_nn`
  - Expected proof: cả hai thoát 0; in `PID regression: 3/3 seeds bit-identical` và `4/4 cases OK`.
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/build/fw_sim.c` có `NN_ComputeObs`, `g_nn_obs` trong bảng `sim_addr`.
  - Expect: có; DLL dựng lại tự động.
- [x] Contract / negative-path verification
  - Check: `common.check_safety_defines()`; v_cmd vượt giới hạn và x_ref chạm ±2 m (ca `vcmd`).
  - Expect: `[]`; v_cmd bị kẹp, x_ref không vượt `POS_REF_MAX_M`.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Thêm phép cộng float làm duty PID đổi bit | Medium | Chỉ cộng khi armed; `+ 0.0f` không đổi giá trị; check_pid_regression bắt được |
| Quan sát tính trước khi rpm/x cập nhật | Medium | Thứ tự trong Constraints; ca `obs_formula` |
| Keil cảnh báo/biên dịch khác gcc | Low | Người dùng build F7; giữ C99 thuần |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: `main.c` (khối PD, PV, 0): `TEST_NN 4U`, hằng C1/C10 phần quan sát (`NN_DIV 5U` theo spike),
  `g_v_cmd_mps`, `g_nn_obs[8]`, `g_nn_teacher_u`, `s_nn_a1/a2`, `s_nn_div`; `NN_VcmdEff`, `NN_ComputeObs`; `Control_Step`:
  1c tích phân v_cmd (chế độ 3, 4, khi armed), reset lịch sử + bộ chia ở khối reset, 3b nhịp NN + tính quan sát trước PID,
  6 nhãn giáo viên sau `Motor_Set`. Tạo `nn/check_pid_regression.py`, `nn/check_firmware_nn.py`.
- Kiểm: `check_pid_regression` 3/3 seed (10 000 ngắt, θ0 3°, đẩy 1.5 N) **giống từng bit** duty1/2, góc, x, rpm so với
  `main_baseline.c`; `check_firmware_nn` 4/4: `obs_formula` (600 bước/3000 ngắt, khoảng cách đúng 5, sai số C1 = 0),
  `history` (398 bước, 0 sai), `vcmd` (+0.30000 m sau 2 s ở 0.15 m/s; kẹp 0.2 m/s; dừng đúng 2.0 m, obs[5] = 0),
  `clip` (obs[3] = 1.0 khi x − x_đặt = 1.9 m); `common --selftest`: safety_changed = [].
- Lệch so với task: ca `clip` dùng x_đặt −1.9 m thay cho góc đặt −60° (góc đặt −60° làm bảo vệ nghiêng tắt máy ngay
  trước khi tính quan sát → không kiểm được). Ca `vcmd`/`clip` chạy bánh nhấc để PID không ngã khi bám dốc x_đặt.
- Còn lại: người dùng build Keil (F7) để xác nhận ARMCLANG không lỗi (gộp chung khi xong các task firmware).
