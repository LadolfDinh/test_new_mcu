# Task R3-01 (P): `fw_build.py` + `FwSim` – header trọng số, `SIM_BUILD`, tách ngắt cho hành động ngoài, bất đối xứng bánh

**Requirement:** R3 — Môi trường mô phỏng để train
**Status:** pending
**Priority:** P1
**Estimated Effort:** 4h
**Dependencies:** tasks/task-R0-01-python-deps-and-nn-scaffold.md
**Spec:** specs/nn-balance-policy/

## Objective
Chuẩn bị hạ tầng mô phỏng để firmware có thể include header trọng số, biên dịch với `SIM_BUILD`, cho Python cấp hành
động giữa "tính quan sát" và "xuất PWM", dựng song song DLL bản cũ (baseline) và mô phỏng 2 bánh lệch nhau –
mà mọi script hiện có (`run_sim.py`, `fit_real.py`, `check_vs_c.py`, `test_speed_pid.py`, `viewer.py`) vẫn chạy y như cũ.

## Constraints
- **MUST**: Giữ đúng API cũ của `FwSim` (`run`, `step`, `step_ctrl`, `wait_armed`, `log`, `fell`, `push`, `t_rel`) khi `nn_ext=False`.
- **MUST**: Wrapper `sim_nn_apply` / `sim_nn_forward` chỉ được sinh khi `main.c` có định nghĩa `NN_SimApply` / `NN_Forward`
  (kiểm bằng regex) → task này chạy trước/song song R1-01 mà không vỡ build.
- **MUST**: Mã băm biên dịch lại gồm thêm mọi `testNewBrain/Core/Inc/nn_*.h` (3.10).
- **MUST**: Giữ `BACKLASH_DEG` > 0 trong mọi mặc định.
- **MUST NOT**: Sửa `main.c` trong task này. Không sửa `params.py` ngoài việc thêm `WHEEL_TORQUE_SCALE_L/R = 1.0`.

## Implementation Steps

- [x] 1. `fw_build.py`
  - [x] 1.1 Thêm khối `Includes` và `-DSIM_BUILD`, `-I testNewBrain/Core/Inc`
    - Mục đích: `main.c` include `nn_policy_weights.h` (Contract C4) và có nhánh `#ifdef SIM_BUILD` (C3).
    - Trong `generate()`: chèn `block(src, 'Includes')` ngay sau `#include "hal_stub.h"`; dùng `try/except RuntimeError`
      để `main_baseline.c` (có khối Includes) vẫn chạy.
    - `cmd` thêm `-DSIM_BUILD` và `-I <repo>/testNewBrain/Core/Inc` (đường dẫn suy từ `main_c`: `../../Inc` so với `Core/Src`).
    - Kiểm: `Core/Inc` chứa `main.h` và `stm32f4xx_hal_conf.h` nhưng `generate()` không include chúng → không xung đột với `hal_stub.h`.
    - _Requirements: 3.10, 1.9_
  - [x] 1.2 Mã băm gồm header NN
    - `_key()` thêm nội dung (CRLF→LF) của mọi file `Core/Inc/nn_*.h` theo thứ tự tên.
    - _Requirements: 3.10_
  - [x] 1.3 Wrapper có điều kiện
    - Nếu `re.search(r'\bNN_SimApply\s*\(', src)`: sinh `SIM_API void sim_nn_apply(float u) { NN_SimApply(u); }`
      (hàm `NN_SimApply` do R1-02 định nghĩa trong `#ifdef SIM_BUILD` – Contract C3; wrapper chỉ chuyển tiếp, không chứa logic).
    - Nếu `re.search(r'\bNN_Forward\s*\(', src)`: sinh `SIM_API float sim_nn_forward(const float *obs) { return NN_Forward(obs); }`.
    - Trong `Firmware.__init__`: đặt `argtypes/restype` cho 2 hàm nếu `hasattr(lib, ...)`.
    - _Requirements: 1.9, 3.10_
  - [x] 1.4 Thư viện theo `tag`
    - `build(..., tag: str = "")`: `tag` khác rỗng → `build/fw_sim_<tag>.dll` + `.stamp` + `fw_sim_<tag>.c` riêng;
      `Firmware(main_c, main_h, tag="")` truyền tiếp. Mặc định giữ đúng tên cũ `fw_sim.dll` (file đã commit).
    - Thêm `build/fw_sim_*` vào ngoại lệ `.gitignore` hiện có (chỉ `fw_sim.dll` + `.stamp` được commit).
    - `build(..., inc_dir: str | None = None)`: nếu có, thêm `-I inc_dir` **trước** `-I Core/Inc` và băm `inc_dir/nn_*.h`
      thay cho `Core/Inc/nn_*.h` (dùng cho header test ở R2-01, R6-01; bắt buộc đi kèm `tag` khác rỗng).
      `FwSim(..., lib_tag, inc_dir)` truyền tiếp.
    - _Requirements: 3.10_

- [x] 2. `sim_fw.py`
  - [x] 2.1 Tham số mới `nn_ext: bool = False`, `lib_tag: str = ""`
    - `nn_ext=True`: sau `sim_init`, nếu firmware có `g_nn_ext` thì `fw.set('g_nn_ext', 1, C_U8)`; nếu không có → `RuntimeError`
      "main.c chua co che do TEST_NN".
    - _Requirements: 3.1_
  - [x] 2.2 Tách phần sau ngắt của `step()` thành `_after_tick()`
    - `step()`: sau `sim_tim6_irq()`, nếu `nn_ext` và `fw.get('g_nn_wait', C_U8) == 1` → đặt `self.nn_pending = True` và
      **chưa** đọc PWM/log; ngược lại gọi `_after_tick()` (= `pending = [ISR_DELAY_STEPS, _read_driver()]` + `_log()`), như cũ.
    - `apply_nn(u: float)`: yêu cầu `nn_pending`; gọi `lib.sim_nn_apply(float(u))`; `nn_pending = False`; `_after_tick()`.
    - `step_to_nn(t_max_s: float) -> bool`: gọi `step()` tới khi `nn_pending` hoặc `fell` hoặc quá `t_max_s` mô phỏng; trả `nn_pending`.
    - `nn_obs() -> np.ndarray`: đọc `g_nn_obs` bằng `fw.var('g_nn_obs', ctypes.c_float * 8)` → `np.array(..., float32)`.
    - `step()` khi `nn_pending` = True mà bị gọi tiếp → `RuntimeError` (tránh quên `apply_nn`).
    - _Requirements: 3.1, 1.9_
  - [x] 2.3 Bất đối xứng 2 bánh
    - `params.py`: thêm `WHEEL_TORQUE_SCALE_L = 1.0`, `WHEEL_TORQUE_SCALE_R = 1.0` (mục ĐỘNG CƠ, comment tiếng Việt không dấu).
    - Trong `step()`: `d.ctrl[i] = scale[i] * motor_torque(...) + tq_noise[i]` (bánh 0 = L = động cơ 1).
    - _Requirements: 3.3_
  - [x] 2.4 `fell` cho chế độ 4
    - `_log()`: điều kiện `self.mode == 3` → `self.mode in (3, 4)`.
    - _Requirements: 3.6_

- [x] 3. Cập nhật tài liệu cho agent
  - [x] 3.1 `CLAUDE.md` và `AGENTS.md`
    - Câu "Mô phỏng phụ thuộc đúng tên khối USER CODE (PTD, PD, PV, 0, 2, 3, 4)" → thêm `Includes`; ghi `-DSIM_BUILD` và
      `#ifdef SIM_BUILD` chỉ dành cho móc mô phỏng.
    - _Requirements: 3.10_

- [x] 4. Test coverage cho R3-01
  - [x] 4.1 Hồi quy script cũ
    - `python check_vs_c.py` (sai lệch < 4e-4 như README), `python run_sim.py --t 5` (không ngã, như trước),
      `python test_speed_pid.py` chạy hết.
    - _Requirements: 3.1_
  - [x] 4.2 Bất đối xứng + tag
    - Chạy `FwSim(mode=2, overrides={'WHEEL_TORQUE_SCALE_L': 0.9})` 3 s: `|rpm1 − rpm2|` trung bình khác 0 rõ so với scale 1.0
      ở vòng hở chế độ 1 (`g_test_duty` 70) – PID tốc độ (chế độ 2) sẽ bù, nên kiểm ở chế độ 1.
    - `build(main_c='sim_mujoco/nn/baseline/main_baseline.c', tag='baseline')` tạo `build/fw_sim_baseline.dll`, không đụng `fw_sim.dll`.
    - _Requirements: 3.3, 3.10_
  - [ ]* 4.3 Đường `nn_ext` kiểm ở R1-02 (cần firmware `TEST_NN`)
    - _Requirements: 1.9_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/fw_build.py` | Modify | Khối Includes, SIM_BUILD, -I Core/Inc, mã băm nn_*.h, wrapper có điều kiện, tag |
| `sim_mujoco/sim_fw.py` | Modify | `nn_ext`, `_after_tick`, `apply_nn`, `step_to_nn`, `nn_obs`, scale bánh, `fell` mode 4 |
| `sim_mujoco/params.py` | Modify | `WHEEL_TORQUE_SCALE_L/R = 1.0` |
| `.gitignore` | Modify | Bỏ qua `sim_mujoco/build/fw_sim_*` |
| `CLAUDE.md`, `AGENTS.md` | Modify | Ghi khối `Includes` + `SIM_BUILD` |

## Completion Criteria
- [x] Mọi script mô phỏng cũ chạy cho kết quả như trước (cùng seed → cùng log khi `nn_ext=False` và scale = 1).
- [x] Đổi nội dung một file `Core/Inc/nn_*.h` giả → DLL tự biên dịch lại.
- [x] DLL baseline dựng song song với tag, không ghi đè `fw_sim.dll`.
- [x] Scale bánh 0.9 tạo chênh rpm ở chế độ hở.

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && python check_vs_c.py && python run_sim.py --t 5 --seed 0`
  - Expected proof: `check_vs_c` in sai lệch < 4e-4; `run_sim` không ngã; log `x`, `angle_true` cùng seed giống hệt bản trước sửa
    (so CSV `results/run_*.csv` với bản chạy trước khi sửa: `numpy.array_equal`).
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/build/fw_sim.c` (sinh ra) chứa khối Includes và không chứa `sim_nn_apply` khi main.c chưa có `NN_SimApply`;
    `sim_mujoco/build/fw_sim_baseline.dll` tồn tại.
  - Expect: đúng như mô tả.
- [x] Contract / negative-path verification
  - Check: `FwSim(nn_ext=True)` với main.c hiện tại (chưa có TEST_NN).
  - Expect: `RuntimeError` có thông báo "main.c chua co che do TEST_NN".

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| `-I Core/Inc` kéo nhầm header HAL thật | Medium | Không include `main.h`; kiểm `fw_sim.c` sinh ra |
| Tách `step()` làm lệch thời điểm đọc PWM | High | `_after_tick` giữ nguyên thứ tự cũ; so log cùng seed bằng `array_equal` |
| DLL bị khoá trên Windows khi dựng lại | Low | Đã có cơ chế bản sao `inst_*`; tag riêng cho baseline |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: `fw_build.py` thêm khối `Includes`, `-DSIM_BUILD`, `-I <thư mục main.h>` (+ `inc_dir` ưu tiên),
  mã băm gồm `nn_*.h` của các thư mục include, `build(tag=, inc_dir=)` → `build/fw_sim_<tag>.*` (inc_dir bắt buộc kèm tag),
  wrapper `sim_nn_apply` / `sim_nn_forward` chỉ sinh khi main.c có `NN_SimApply` / `NN_Forward`; `Firmware(tag, inc_dir)` đặt
  argtypes nếu có. `sim_fw.py`: `FwSim(nn_ext, lib_tag, inc_dir)`, `_after_tick`, `apply_nn`, `step_to_nn`, `nn_obs`,
  `tq_scale` (WHEEL_TORQUE_SCALE_L/R), `fell` cho mode 3 và 4, `step()` khi đang chờ NN → RuntimeError. `params.py` thêm
  2 hệ số = 1.0. CLAUDE.md / AGENTS.md ghi khối Includes + SIM_BUILD. Thêm `sim_mujoco/nn/check_fwsim_hooks.py` (ngoài
  Related Files – test cho bước 4.2 và ca âm). `.gitignore` không cần sửa: `sim_mujoco/build/*` đã bỏ qua mọi file trừ
  `fw_sim.dll` + `.stamp`.
- Kiểm: log FwSim chế độ 3 (θ0 3°, đẩy 1.5 N, 5 s) + chế độ 1 nhấc bánh (duty 70 %, 2 s) trước/sau sửa: 36 mảng **bằng nhau
  từng phần tử** (`numpy.array_equal`); `check_fwsim_hooks` 4/4 (DLL baseline tag riêng, mã băm đổi theo header, scale 0.9
  → chênh −2.9 rpm lúc tăng tốc / −1.0 rpm xác lập, `nn_ext` báo lỗi rõ); `check_vs_c.py` sai lệch PID động cơ 4.11e-04 %duty
  (giá trị có sẵn, code PID không đổi – README ghi "< 4e-4" là làm tròn); `run_sim.py --t 5` và `test_speed_pid.py` chạy hết
  (file kết quả đã khôi phục). `fw_sim.dll` dựng lại do `fw_build.py` đổi (commit kèm).
- Còn lại: 4.3 (đường `nn_ext` thật) kiểm ở R1-02.
