# Task R4-00 (P): Spike – BC có cân bằng được không, chọn `NN_DIV` (1 ms hay 5 ms), đo tốc độ mô phỏng

**Requirement:** R4 — Học bắt chước (BC) từ chuỗi PID
**Status:** pending
**Priority:** P1
**Estimated Effort:** 4h (time-box cứng; quá 4 h → dừng, báo người dùng)
**Dependencies:** tasks/task-R0-01-python-deps-and-nn-scaffold.md
**Spec:** specs/nn-balance-policy/

## Objective
Trả lời 3 câu hỏi trước khi sửa firmware, **không sửa `main.c`**: (1) MLP 8-32-32-1 bắt chước chuỗi PID có tự đứng được
trong mô phỏng không; (2) nhịp mạng 1 ms hay 5 ms tốt hơn; (3) mô phỏng chạy được bao nhiêu giây mô phỏng/giây với 10 tiến trình.
Kết quả chốt `NN_DIV` cho task R1-01 và quyết định go/no-go cho BC làm khởi tạo PPO.

## Constraints
- **MUST**: Không sửa `main.c`, `fw_build.py`, `sim_fw.py` (chạy song song được với R3-01).
- **MUST**: Luôn bật độ rơ (`BACKLASH_DEG` = 1.0 của `params.py`).
- **MUST**: Tính quan sát trong Python **đúng công thức Contract C1** (design.md) – chỉ dùng cho spike (Option B trong research.md).
- **SHOULD**: Dùng `FwSim(mode=1, overrides={'LIFTED': False})` và ghi `g_test_duty` mỗi bước để "tiêm" duty của mạng
  (chế độ 1 đặt `duty1 = duty2 = g_test_duty`) – chấp nhận trễ thêm 1 ngắt (1 ms) so với thiết kế cuối.
- **MUST NOT**: Commit dữ liệu/mô hình spike (để trong `sim_mujoco/nn/runs/spike_*`).

## Implementation Steps

- [ ] 1. Dữ liệu giáo viên (chế độ 3, PID thật)
  - [ ] 1.1 Viết `sim_mujoco/nn/spike_bc.py collect`
    - Mục đích: lấy cặp (quan sát, duty) từ chuỗi PID đang đứng được.
    - Chạy `FwSim(mode=3, seed=k, theta0_deg=U[-3,3], overrides=ngẫu nhiên nhẹ)` 60 episode × 20 s; đẩy ngẫu nhiên qua
      `sim.push` (±[0.5, 2] N, [0.05, 0.3] s, ~0.2 lần/s); bước `g_x_ref_m` ±0.3 m ở một nửa số episode (`schedule` của `run()`).
    - Từ `sim.log` (đã có `angle_est, gyro_est, rpm1, rpm2, duty1, duty2, x_fw, v_fw, x_ref`) tính quan sát C1 với
      `v_cmd = 0`, `g_bal_setpoint_deg = 0`; nhãn `u = clamp(0.5 (duty1 + duty2)/DUTY_MAX_PCT, −1, 1)`; a(t−1), a(t−2) = nhãn
      của 2 bước trước **ở cùng nhịp** `NN_DIV` ∈ {1, 5} (tạo 2 bộ dữ liệu từ cùng log: lấy mẫu mỗi 1 hoặc mỗi 5 ngắt).
    - Song song bằng `multiprocessing.Pool(10)` (start method `spawn`); lưu `runs/spike_<ts>/teacher_div{1,5}.npz`.
    - _Requirements: 4.1_
  - [ ] 1.2 Đo thông lượng
    - Ghi: giây mô phỏng / giây thực cho 1 tiến trình và tổng cho 10 tiến trình; thời gian khởi tạo FwSim.
    - _Requirements: 9.4_

- [ ] 2. BC nhanh
  - [ ] 2.1 `spike_bc.py train --div {1,5}`
    - MLP 8-32-32-1 (tanh, tanh, tuyến tính – đúng Contract C2 `PolicyMLP`), Adam 1e-3, batch 1024, 30 epoch, MSE;
      chia train/val theo episode 90/10; in R² val.
    - _Requirements: 4.2, 4.3, 4.4_

- [ ] 3. Chạy mạng trong mô phỏng
  - [ ] 3.1 `spike_bc.py eval --div {1,5}`
    - `FwSim(mode=1, overrides={'LIFTED': False}, seed=s)` với s = 0..7, θ0 = 0; đặt `g_test_duty = 0` trước `wait_armed()`.
    - Vòng lặp: `sim.step()`; khi có ngắt mới (`len(sim.log['t'])` tăng) và tới nhịp `NN_DIV`: tính quan sát C1 từ biến
      firmware (`fw.get('g_angle_deg')` …), `u = clamp(net(obs))`, `fw.set('g_test_duty', u * DUTY_MAX_PCT)`.
    - Ngã = |góc thật| > 30° (chế độ 1 không có bảo vệ nghiêng – spike tự dừng). Chạy 20 s.
    - Ghi: số seed đứng hết 20 s, std góc, gyro rms 1–10 Hz; so với PID (chế độ 3) cùng seed.
    - _Requirements: 4.5_
  - [ ]* 3.2 (tuỳ chọn, nếu còn thời gian) Thử 50k bước PPO trên "env spike" (tiêm qua `g_test_duty`) khởi tạo từ BC
    - Chỉ để thấy thưởng có tăng; không cần đạt.
    - _Requirements: 4.5_

- [ ] 4. Kết luận (ghi vào mục **Findings** cuối file này)
  - [ ] 4.1 Bảng kết quả + quyết định
    - Bảng: `NN_DIV` | R² val | số seed đứng 20 s (/8) | std góc | gyro rms 1–10 Hz | ghi chú; thêm hàng PID.
    - Quyết định `NN_DIV`: chọn 5 nếu BC@5 đứng ≥ 6/8 seed; nếu chỉ BC@1 đạt → chọn 1 (ghi lý do: chi phí PPO tăng 5×);
      nếu cả hai < 6/8 → vẫn chọn 5, ghi "BC chỉ làm khởi tạo", và **báo người dùng** (có thể cần đổi sang PPO từ đầu +
      curriculum – thay đổi phương án đã thống nhất, cần duyệt).
    - Thông lượng: nếu tổng 10 tiến trình < 10 s mô phỏng/s → ghi cảnh báo cho R9-01 và báo người dùng.
    - Cập nhật `design.md` Contract C3 (`NN_DIV`) và `research.md` Decision "Chu kỳ mạng" với số liệu.
    - _Requirements: 4.5, 9.4_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/spike_bc.py` | Create | Thu dữ liệu, BC nhanh, chạy thử, đo thông lượng |
| `specs/nn-balance-policy/design.md` | Modify | Chốt `NN_DIV` trong C3 |
| `specs/nn-balance-policy/research.md` | Modify | Số liệu spike |
| `specs/nn-balance-policy/tasks/task-R4-00-spike-bc-feasibility.md` | Modify | Mục Findings |

## Completion Criteria
- [ ] Bảng Findings có đủ 2 hàng BC (div 1, 5) + 1 hàng PID với số liệu thật.
- [ ] `NN_DIV` được chốt và ghi vào design.md C3 (một giá trị duy nhất).
- [ ] Thông lượng 1 và 10 tiến trình được ghi.
- [ ] Go/no-go cho BC được ghi; nếu no-go đã báo người dùng.

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.spike_bc all --episodes 60 --jobs 10`
  - Expected proof: in bảng kết quả; tạo `runs/spike_<ts>/summary.json`.
- [ ] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/spike_<ts>/summary.json`, mục Findings của file này
  - Expect: số liệu trùng nhau giữa 2 nơi.
- [ ] Contract / negative-path verification
  - Check: chạy eval với mạng khởi tạo ngẫu nhiên (`--random-init`).
  - Expect: ngã ở ≥ 7/8 seed trong < 3 s (chứng minh phép đo "đứng được" không đạt giả).

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Trễ thêm 1 ms do tiêm qua `g_test_duty` làm BC tệ hơn thực tế | Medium | Ghi rõ trong Findings; thiết kế cuối không có trễ này |
| Cả 2 nhịp đều không đứng | Medium | Vẫn dùng BC làm khởi tạo; báo người dùng trước khi đổi phương án |
| Spike vượt 4 h | Low | Dừng ở mức có số liệu BC@1/BC@5; bỏ bước 3.2 |

## Findings

<!-- Spike điền: bảng kết quả, NN_DIV đã chọn, thông lượng, go/no-go. -->

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
