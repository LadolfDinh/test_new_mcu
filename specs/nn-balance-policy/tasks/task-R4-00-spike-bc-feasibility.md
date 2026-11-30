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

- [x] 1. Dữ liệu giáo viên (chế độ 3, PID thật)
  - [x] 1.1 Viết `sim_mujoco/nn/spike_bc.py collect`
    - Mục đích: lấy cặp (quan sát, duty) từ chuỗi PID đang đứng được.
    - Chạy `FwSim(mode=3, seed=k, theta0_deg=U[-3,3], overrides=ngẫu nhiên nhẹ)` 60 episode × 20 s; đẩy ngẫu nhiên qua
      `sim.push` (±[0.5, 2] N, [0.05, 0.3] s, ~0.2 lần/s); bước `g_x_ref_m` ±0.3 m ở một nửa số episode (`schedule` của `run()`).
    - Từ `sim.log` (đã có `angle_est, gyro_est, rpm1, rpm2, duty1, duty2, x_fw, v_fw, x_ref`) tính quan sát C1 với
      `v_cmd = 0`, `g_bal_setpoint_deg = 0`; nhãn `u = clamp(0.5 (duty1 + duty2)/DUTY_MAX_PCT, −1, 1)`; a(t−1), a(t−2) = nhãn
      của 2 bước trước **ở cùng nhịp** `NN_DIV` ∈ {1, 5} (tạo 2 bộ dữ liệu từ cùng log: lấy mẫu mỗi 1 hoặc mỗi 5 ngắt).
    - Song song bằng `multiprocessing.Pool(10)` (start method `spawn`); lưu `runs/spike_<ts>/teacher_div{1,5}.npz`.
    - _Requirements: 4.1_
  - [x] 1.2 Đo thông lượng
    - Ghi: giây mô phỏng / giây thực cho 1 tiến trình và tổng cho 10 tiến trình; thời gian khởi tạo FwSim.
    - _Requirements: 9.4_

- [x] 2. BC nhanh
  - [x] 2.1 `spike_bc.py train --div {1,5}`
    - MLP 8-32-32-1 (tanh, tanh, tuyến tính – đúng Contract C2 `PolicyMLP`), Adam 1e-3, batch 1024, 30 epoch, MSE;
      chia train/val theo episode 90/10; in R² val.
    - _Requirements: 4.2, 4.3, 4.4_

- [x] 3. Chạy mạng trong mô phỏng
  - [x] 3.1 `spike_bc.py eval --div {1,5}`
    - `FwSim(mode=1, overrides={'LIFTED': False}, seed=s)` với s = 0..7, θ0 = 0; đặt `g_test_duty = 0` trước `wait_armed()`.
    - Vòng lặp: `sim.step()`; khi có ngắt mới (`len(sim.log['t'])` tăng) và tới nhịp `NN_DIV`: tính quan sát C1 từ biến
      firmware (`fw.get('g_angle_deg')` …), `u = clamp(net(obs))`, `fw.set('g_test_duty', u * DUTY_MAX_PCT)`.
    - Ngã = |góc thật| > 30° (chế độ 1 không có bảo vệ nghiêng – spike tự dừng). Chạy 20 s.
    - Ghi: số seed đứng hết 20 s, std góc, gyro rms 1–10 Hz; so với PID (chế độ 3) cùng seed.
    - _Requirements: 4.5_
  - [ ]* 3.2 (tuỳ chọn, nếu còn thời gian) Thử 50k bước PPO trên "env spike" (tiêm qua `g_test_duty`) khởi tạo từ BC
    - Chỉ để thấy thưởng có tăng; không cần đạt.
    - _Requirements: 4.5_

- [x] 4. Kết luận (ghi vào mục **Findings** cuối file này)
  - [x] 4.1 Bảng kết quả + quyết định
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
- [x] Bảng Findings có đủ 2 hàng BC (div 1, 5) + 1 hàng PID với số liệu thật.
- [x] `NN_DIV` được chốt và ghi vào design.md C3 (một giá trị duy nhất).
- [x] Thông lượng 1 và 10 tiến trình được ghi.
- [x] Go/no-go cho BC được ghi; nếu no-go đã báo người dùng.

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.spike_bc all --episodes 60 --jobs 10`
  - Expected proof: in bảng kết quả; tạo `runs/spike_<ts>/summary.json`.
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/spike_<ts>/summary.json`, mục Findings của file này
  - Expect: số liệu trùng nhau giữa 2 nơi.
- [x] Contract / negative-path verification
  - Check: chạy eval với mạng khởi tạo ngẫu nhiên (`--random-init`).
  - Expect: ngã ở ≥ 7/8 seed trong < 3 s (chứng minh phép đo "đứng được" không đạt giả).

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Trễ thêm 1 ms do tiêm qua `g_test_duty` làm BC tệ hơn thực tế | Medium | Ghi rõ trong Findings; thiết kế cuối không có trễ này |
| Cả 2 nhịp đều không đứng | Medium | Vẫn dùng BC làm khởi tạo; báo người dùng trước khi đổi phương án |
| Spike vượt 4 h | Low | Dừng ở mức có số liệu BC@1/BC@5; bỏ bước 3.2 |

## Findings

Chạy 30/11/2026 (`runs/spike_20261130_201356/summary.json`, `.venv`, 10 tiến trình). Dữ liệu: 60 episode × 20 s chế độ 3
(PID thật), thông số ngẫu nhiên nhẹ (khối lượng/trọng tâm ±10 %, lệch lắp −0.43 ± 0.5°, pin 11.4–12.6 V, khe gạch), đẩy
Poisson 0.2/s ±[0.5, 2] N × [0.05, 0.3] s, bước x_ref ±0.3 m ở 1/2 số episode. Chạy thử: θ0 = 0, danh định, không nhiễu loạn,
20 s, 8 seed; mạng tiêm qua `g_test_duty` (chế độ 1) → **trễ thêm 1 ms** so với thiết kế cuối.

| Bộ điều khiển | R² val | Đứng 20 s | std góc thật (°) | gyro rms 1–10 Hz (°/s) | \|duty\| TB (%) |
|---|---|---|---|---|---|
| BC, `NN_DIV` = 1 (1 ms) | 0.999 (432 k mẫu) | 8/8 | 2.93 | 51.3 | 22.1 |
| BC, `NN_DIV` = 5 (5 ms) | 0.991 (86 k mẫu) | 8/8 | 2.62 | 46.6 | 19.7 |
| PID (chế độ 3) | – | 8/8 | 0.66 | 13.1 | 5.6 |
| Mạng khởi tạo ngẫu nhiên (ca âm) | – | 0/8 (ngã ~0.3 s) | – | – | – |

- **Quyết định `NN_DIV` = 5** (BC@5 đứng 8/8 ≥ 6/8; R² 0.991; dao động còn nhỏ hơn BC@1 chút). **GO**: BC làm khởi tạo PPO.
- BC đứng được nhưng **dao động gấp ~3.5–4× PID** (góc, gyro) và |duty| gấp ~3.5× → PPO phải kéo xuống (tiêu chí 7.3
  "gyro rms 1–10 Hz ≤ PID"). Một phần do trễ thêm 1 ms của cách tiêm trong spike.
- **Thông lượng**: 512 s mô phỏng trong 94 s thật = **5.5 sim-s/s tổng với 10 tiến trình**, 0.61 sim-s/s mỗi tiến trình
  (gồm khởi tạo + hiệu chuẩn mỗi episode, nhiều episode ngắn vì ngã; máy 12 luồng nên 10 tiến trình chia lõi). Thấp hơn
  mục tiêu 9.4 (≥ 10) → cảnh báo cho R9-01; ước lượng PPO 25 000 s mô phỏng ≈ 76 phút + chi phí PPO → vẫn trong 9.5 (≤ 4 h).
- **Phát hiện ngoài dự kiến – nhiễu loạn quá mạnh**: PID ngã **49/60** episode thu dữ liệu. Chẩn đoán 10 seed mỗi điều kiện:
  chỉ ngẫu nhiên hoá 0/10 ngã, chỉ bước x_ref 0/10, chỉ đẩy **7/10**, đẩy ½ lực 3/10. PID ngã khi xung lực đẩy lớn nhất
  ≥ 0.25 N·s (0.25–0.49), sống khi ≤ 0.18 N·s. Xung 0.3 N·s đổi vận tốc thân 0.72 kg ~0.42 m/s, sát tốc độ bánh tối đa
  (~0.35–0.4 m/s ở 100–115 rpm) → kịch bản S2 hiện tại (1.5 N × 0.2 s = 0.30 N·s, 2 lần) và đẩy train tới 0.6 N·s nhiều khả
  năng **vượt giới hạn vật lý**. Cần người dùng quyết định hiệu chỉnh C5/C7 (thay đổi hợp đồng thiết kế).


## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: `sim_mujoco/nn/spike_bc.py` (collect / train / eval / all, Pool spawn 10 tiến trình). Chạy
  `python -m nn.spike_bc all --episodes 60 --jobs 10` (~4 phút) → bảng Findings. Chẩn đoán thêm (script tạm ở scratchpad):
  PID ngã chỉ do lực đẩy (xung ≥ 0.25 N·s). Người dùng duyệt (Validation Session 2): `NN_DIV` = 5, giảm lực đẩy train
  ±[0.3, 1.5] N × [0.05, 0.2] s, S2 = 1.5 N × 0.1 s, 9.4 hạ xuống ≥ 5 sim-s/s. Đã cập nhật design C3/C5/C7/Performance,
  requirements 9.4, research, task R3-02/R7-01/R9-01.
- Kiểm: ca âm `random` (mạng khởi tạo ngẫu nhiên) ngã 8/8 sau ~0.3 s → phép đo "đứng được" không đạt giả; R² val tách theo
  episode (assert không trùng episode). Bước 3.2 (PPO thử) bỏ qua – không cần cho quyết định.
- Còn lại: không. Lưu ý cho R4-01: BC dao động gấp ~3.5× PID → PPO phải giảm; dữ liệu giáo viên nên dùng lực đẩy mới
  (PID sống được) để có nhiều đoạn hồi phục.
