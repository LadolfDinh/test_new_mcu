# Task R3-02: `BalanceEnv` (gymnasium) – ngẫu nhiên hoá, nhiễu loạn, thưởng, VecEnv

**Requirement:** R3 — Môi trường mô phỏng để train
**Status:** pending
**Priority:** P1
**Estimated Effort:** 5h
**Dependencies:** tasks/task-R2-01-firmware-nn-safety-guards.md, tasks/task-R3-01-fw-build-and-fwsim-nn-hooks.md
**Spec:** specs/nn-balance-policy/

## Objective
Bọc `FwSim` (code C thật) thành môi trường gymnasium để thu dữ liệu giáo viên và train PPO: mỗi `step` = 1 bước NN,
quan sát đọc từ `g_nn_obs`, thông số vật lý ngẫu nhiên quanh bộ đã khớp 30/11 (độ rơ luôn bật), nhiễu loạn theo seed,
thưởng đúng Contract C6.

## Constraints
- **MUST**: Quan sát = `FwSim.nn_obs()` (không tính lại bằng Python) – 3.1.
- **MUST**: Hằng điều khiển lấy từ `common.fw_constants()` (3.7); thông số vật lý danh định từ `params.as_dict()`.
- **MUST**: Bảng ngẫu nhiên hoá đúng Contract C5, `BACKLASH_DEG` ≥ 0.8 (assert trong `sample_params`).
- **MUST**: Thưởng đúng Contract C6, hệ số đọc từ file cấu hình JSON (không hard-code rải rác).
- **MUST**: Chạy được trong `SubprocVecEnv(start_method="spawn")` trên Windows (mỗi tiến trình nạp bản DLL riêng – `Firmware` đã chép `inst_*`).
- **MUST NOT**: Dùng mục "DIEU KHIEN" của `params.py`; dùng `controller.py`.

## Implementation Steps

- [x] 1. Ngẫu nhiên hoá + nhiễu loạn (`sim_mujoco/nn/randomize.py`)
  - [x] 1.1 `sample_params(rng: np.random.Generator, nominal: bool) -> dict[str, float]`
    - Mục đích: mạng bền với sai số khớp mô hình (khối lượng ±10 % theo số cân, motor, ma sát, pin, độ rơ, lệch lắp, trễ).
    - `nominal=True` → trả đúng danh định (scale bánh 1, `ISR_DELAY_STEPS` 1, θ0 0).
    - Bảng C5 là một hằng `RANDOMIZATION: dict[str, tuple[kind, lo, hi]]` (kind ∈ "scale", "abs", "offset", "choice") để
      manifest chép nguyên.
    - _Requirements: 3.2, 3.3_
  - [x] 1.2 `sample_disturbances(rng, t_end_s, cfg) -> Disturbances`
    - Dataclass: `pushes: list[(t0, t1, fx)]`, `xref_steps: list[(t, dx)]`, `vcmd: list[(t0, t1, v)]` theo C5 (Poisson 0.2/s,
      ±[0.3, 1.5] N, [0.05, 0.2] s; p 0.5 bước x_ref; p 0.3 v_cmd). <!-- Updated: Validation Session 2 (spike R4-00) -->
    - Giới hạn: tổng |x_ref| ≤ 1.5 m; v_cmd trong ±`NN_V_CMD_MAX_MPS` đọc từ firmware.
    - _Requirements: 3.4_

- [x] 2. Môi trường (`sim_mujoco/nn/env.py`)
  - [x] 2.1 `EnvConfig` (dataclass) + `config/env_default.json`
    - Trường: `episode_s` 15, `nominal` false, `disturb` true, `reward` (hệ số C6, `r_fall` −100), `arm_timeout_s` 5.
    - Hằng firmware đọc một lần lúc khởi tạo env: `common.fw_constants()` + `require(['tick_s', 'NN_DIV', 'DUTY_MAX_PCT',
      'FALL_ANGLE_DEG', 'NN_V_CMD_MAX_MPS', 'TEST_NN', 'TEST_BALANCE'])`; thiếu khoá → `KeyError` rõ ràng. Không đọc mục
      "DIEU KHIEN" của `params.py`.
    - _Requirements: 3.5, 3.7_
  - [x] 2.2 `BalanceEnv.reset(seed, options)`
    - `rng = np.random.default_rng(seed)`; `params = sample_params(...)`; `FwSim(overrides=params, seed=int(rng.integers(2**31)),
      theta0_deg=params['theta0_deg'], mode=4 nếu mode=="nn" ngược lại 3, nn_ext=(mode=="nn"), lib_tag, inc_dir)`.
    - Gán `sim.push` từ `pushes` (thời điểm tính từ lúc thả tay, như FwSim).
    - `wait_armed(arm_timeout_s)`; không arm → `RuntimeError` kèm `params`.
    - Mode "nn": `step_to_nn()` rồi trả `nn_obs()`; mode "teacher": chạy tới bước NN kế (theo nhịp `NN_DIV` ngắt) rồi trả `g_nn_obs`.
    - `info["params"] = params`.
    - _Requirements: 3.1, 3.2, 3.4_
  - [x] 2.3 `BalanceEnv.step(action)`
    - Mode "nn": `sim.apply_nn(float(clip(action[0], -1, 1)))` → áp lịch x_ref / v_cmd theo `sim.t_rel` (ghi `g_x_ref_m`,
      `g_v_cmd_mps`) → `step_to_nn()`.
    - Mode "teacher": bỏ qua `action`; chạy `NN_DIV` ngắt; `info["teacher_u"] = g_nn_teacher_u`.
    - Thưởng C6: θ, ω thật lấy từ `sim.true_pitch_deg()` và `data.qvel` (tốc độ góc thân quanh trục y, °/s);
      `x, x_ref, v, Δω` từ biến firmware; `u_prev` lưu trong env.
    - `terminated` khi `sim.fell` hoặc `g_armed` = 0 sau khi đã chạy (thưởng += `r_fall`); `truncated` khi `t_rel ≥ episode_s`.
    - `info`: `theta_true_deg, x_err_m, v_mps, dw_rpm, u, fault (= g_fault)`.
    - _Requirements: 3.5, 3.6_
  - [x] 2.4 Spaces và vệ sinh
    - `observation_space = Box(-5, 5, (8,), float32)`, `action_space = Box(-1, 1, (1,), float32)`; `close()` giải phóng FwSim.
    - `make_vec_env(n_envs, cfg, seed) -> SubprocVecEnv` (spawn, `seed + i` mỗi env); `if __name__ == "__main__"` bảo vệ.
    - Dọn DLL tạm (red team #6): mỗi `reset()` gọi `del self.sim` + `gc.collect()` **trước** khi tạo FwSim mới (để
      `Firmware.__del__` FreeLibrary + xoá `inst_*`); lúc khởi tạo env xoá `sim_mujoco/build/inst_*` của các PID không còn
      chạy (bỏ qua lỗi file đang mở). <!-- Updated: Red team #6 -->
    - _Requirements: 3.8, 3.9_

- [x] 3. Test coverage cho R3-02 (`sim_mujoco/nn/check_env.py`)
  - [x] 3.1 `gymnasium.utils.env_checker.check_env(BalanceEnv(...))` đạt (header giữ chỗ vẫn arm được nhờ ngoại lệ
    `SIM_BUILD` + `g_nn_ext` của R2-01).
    - _Requirements: 3.8_
  - [x] 3.2 Tất định: 2 env cùng seed, cùng chuỗi hành động ngẫu nhiên (seed riêng) 300 bước → chuỗi `obs` và `reward` bằng nhau.
    - _Requirements: 3.8_
  - [x] 3.3 Ngẫu nhiên hoá: 1 000 lần `sample_params` → mọi giá trị trong khoảng C5, `BACKLASH_DEG` min ≥ 0.8; `nominal` = `params.py`.
    - _Requirements: 3.2_
  - [x] 3.4 Quan sát = firmware: so `obs` trả về với `fw.var('g_nn_obs')` cùng thời điểm (bằng nhau tuyệt đối).
    - _Requirements: 3.1_
  - [x] 3.5 Kết thúc: hành động +1 liên tục → `terminated` trong < 3 s và thưởng bước cuối ≤ −99; hành động 0 ở mode "teacher"
    → đứng 15 s (`truncated`).
    - _Requirements: 3.6_
  - [x] 3.6 VecEnv: `make_vec_env(8)` chạy 200 bước ngẫu nhiên không lỗi trên Windows; in giây mô phỏng / giây;
    sau 50 lần `reset()` số file `sim_mujoco/build/inst_*` ≤ số env + 2.
    - _Requirements: 3.9_
  - [x] 3.7 Nguồn hằng: env đặt `MAIN_C` (biến môi trường) tới bản sao tạm của `main.c` có `NN_DIV` khác → khoảng thời gian
    giữa 2 bước env (`sim.t`) đổi theo; và grep `sim_mujoco/nn/*.py` không có `params.CTRL_TS` / `P['CTRL_TS']` từ `params.py`.
    - _Requirements: 3.7_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/randomize.py` | Create | Bảng C5, lấy mẫu thông số + nhiễu loạn |
| `sim_mujoco/nn/env.py` | Create | `BalanceEnv`, `EnvConfig`, `make_vec_env` |
| `sim_mujoco/nn/config/env_default.json` | Create | Độ dài episode, hệ số thưởng C6 |
| `sim_mujoco/nn/check_env.py` | Create | 7 ca kiểm tra |

## Completion Criteria
- [x] `check_env.py` thoát 0 với 7/7 ca.
- [x] Không có công thức quan sát trong Python (grep `NN_SC_` chỉ xuất hiện ở main.c và test oracle).
- [x] Thông lượng VecEnv 8 tiến trình được ghi vào Progress Log.

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.check_env`
  - Expected proof: thoát 0; in `7/7 OK` và `VecEnv(8): X sim-s/s`.
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/config/env_default.json`
  - Expect: hệ số thưởng khớp C6 (1.0, 1.00, 0.05, 1.00, 0.50, 0.05, 2.00, 0.05, −100).
- [x] Contract / negative-path verification
  - Check: `sample_params` với cấu hình cố ý đặt `BACKLASH_DEG` = 0; `reset()` với θ0 = 20° (ngoài `ARM_ANGLE_DEG`).
  - Expect: `AssertionError` (độ rơ phải bật); `RuntimeError` "khong arm duoc" kèm params.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| `spawn` trên Windows nạp lại DLL mỗi tiến trình chậm | Low | Đã đo khởi tạo 0.2–0.4 s; chỉ lúc reset |
| Lịch x_ref/v_cmd ghi lệch nhịp so với firmware | Medium | Ghi trước `step_to_nn`, firmware đọc ở ngắt sau – giống lệnh PC thật |
| Thưởng dùng góc thật (đặc quyền) khác cái firmware thấy | Low | Chỉ là thưởng; quan sát vẫn là ước lượng Kalman |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: `nn/randomize.py` (bảng C5 `RANDOMIZATION`, `nominal_params`, `sample_params` có assert độ rơ ≥ 0.8,
  `Disturbances`, `sample_disturbances` với lực đẩy đã hiệu chỉnh ở Validation 2), `nn/env.py` (`EnvConfig` đọc
  `config/env_default.json`, `BalanceEnv` chế độ "nn"/"teacher", thưởng C6, `options` cho phép ép params / nhiễu loạn
  (dùng cho đánh giá R7), dọn DLL tạm, `make_vec_env` spawn), `nn/config/env_default.json`, `nn/check_env.py` (7 ca).
  Chế độ "teacher": căn bước NN bằng lần đầu `g_nn_obs` đổi sau khi arm, sau đó mỗi bước = `NN_DIV` ngắt (ca termination
  xác nhận obs đổi ở 2999/2999 bước).
- Kiểm: `check_env` 7/7 — gym env_checker đạt; tất định (cùng seed + hành động → obs/thưởng giống hệt); 1000 mẫu trong
  khoảng C5, nominal = params.py, độ rơ 0 bị chặn; obs = `g_nn_obs` 50/50 bước; u = +1 ngã 0.15 s, thưởng cuối −115;
  PID danh định đứng hết 15 s (truncated); SubprocVecEnv 8 tiến trình chạy được, 50 reset chỉ còn 1 DLL tạm; `MAIN_C` với
  `NN_DIV 2` → bước env 2.00 ms, không file nào dùng `CTRL_TS` của params.py.
- Ghi chú hiệu năng: ca vecenv đo 1.1 sim-s/s nhưng bị chi phối bởi reset (hành động ngẫu nhiên ngã sau ~0.5 s, mỗi reset
  ~0.7 s hiệu chuẩn) – đo đúng ở R9-01.
- Còn lại: không.
