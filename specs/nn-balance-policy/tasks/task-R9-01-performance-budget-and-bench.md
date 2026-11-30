# Task R9-01 (P): Ngân sách hiệu năng – ước lượng chu kỳ MLP trên Cortex-M4F, đo thông lượng mô phỏng

**Requirement:** R9 — Hiệu năng
**Status:** pending
**Priority:** P2
**Estimated Effort:** 2.5h
**Dependencies:** tasks/task-R3-02-gym-env-randomization-reward.md
**Spec:** specs/nn-balance-policy/

## Objective
Cho số liệu trước khi nạp lên xe: MLP chiếm bao nhiêu chu kỳ/flash/RAM trên STM32F407, và pipeline train mất bao lâu trên
máy này – để biết 9.1–9.5 có khả thi, và người dùng biết cần đo gì trên xe.

## Constraints
- **MUST**: Không build/nạp firmware thật (không có Keil); ước lượng bằng phân tích + biên dịch chéo nếu có công cụ.
- **MUST**: Mặc định chỉ ước lượng **phân tích** (đếm MAC/tanhf từ kích thước mạng); số thật đo trên xe (`g_nn_us_max`).
  Biên dịch chéo bằng ziglang để đếm lệnh là **tuỳ chọn** (red team #7). <!-- Updated: Red team #7 -->
- **MUST NOT**: Thêm phụ thuộc mới ngoài những gì đã có.

## Implementation Steps

- [ ] 1. `sim_mujoco/nn/bench.py`
  - [ ] 1.1 `bench.py mcu`
    - Phân tích: 1 312 MAC × [2, 4] chu kỳ (nạp + VFMA, tốt/xấu) + 65 bias + 64 × [60, 150] chu kỳ `tanhf` + ~10 %
      vòng lặp → in khoảng [tốt, xấu] µs ở 168 MHz; so 150 µs.
    - Tuỳ chọn `--cross`: biên dịch chéo `NN_Forward` bằng `python -m ziglang cc -target thumb-freestanding-eabihf
      -mcpu=cortex_m4 -O2 -S` và đếm `vfma/vldr/bl tanhf`; không hỗ trợ target → in "cross-compile unavailable".
    - Flash: 1 377 × 4 B + mã; RAM: 2 × 32 float stack + static NN (< 512 B) – in số.
    - _Requirements: 9.1, 9.3_
  - [ ] 1.2 `bench.py sim --envs 1,4,8,10 --seconds 20`
    - Chạy `BalanceEnv` (mode "nn", hành động ngẫu nhiên nhỏ) với n tiến trình; in giây mô phỏng / giây thực và bước NN / giây.
    - Ước lượng thời gian: thu dữ liệu BC (200 × 20 s), PPO `total_steps` của `ppo_default.json`; so 9.4 (≥ 5 sim-s/s với 10 env – spike đo 5.5)
      và 9.5 (≤ 4 h).
    - Nếu không đạt → ghi cảnh báo + báo người dùng (tối ưu `_mpu_sample` ngoài phạm vi Hold, cần duyệt).
    - _Requirements: 9.4, 9.5_

- [ ] 2. Hướng dẫn đo trên xe (cho người dùng)
  - [ ] 2.1 Thêm mục "Đo trên xe" ở đầu `bench.py --help`/docstring và Progress Log: trong Keil Watch xem `g_nn_us_max`
    (≤ 150), `g_isr_us_max` (≤ 900), `g_overrun_cnt` (= 0 sau 60 s ở `TEST_NN`); xem `.map` cho kích thước `NN_W*`.
    - _Requirements: 9.1, 9.2, 9.3_

- [ ] 3. Test coverage cho R9-01
  - [ ] 3.1 `bench.py sim --envs 1 --seconds 5` chạy trong `check_nn_all.py --quick` (chỉ kiểm chạy được, không áp ngưỡng).
    - _Requirements: 9.4_
  - [ ] 3.2 `bench.py mcu` với header giữ chỗ chạy được (thoát 0) và in khoảng µs.
    - _Requirements: 9.1_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/bench.py` | Create | Ước lượng MCU + đo thông lượng mô phỏng |

## Completion Criteria
- [ ] Khoảng thời gian MLP ước lượng (µs) và kích thước flash/RAM được ghi; nếu xấu nhất > 150 µs → báo người dùng.
- [ ] Thông lượng 1/4/8/10 env và ước lượng thời gian train được ghi; so với 9.4, 9.5.
- [ ] Hướng dẫn đo trên xe có trong docstring.

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.bench mcu && python -m nn.bench sim --envs 1,10 --seconds 20`
  - Expected proof: in `MLP est: a..b us @168MHz (budget 150)`, `flash ~5.5 KB`, `10 envs: X sim-s/s (target >= 5)`.
- [ ] Artifact / runtime verification
  - Inspect: Progress Log của task này
  - Expect: bảng số liệu thật.
- [ ] Contract / negative-path verification
  - Check: `bench.py mcu --cross` khi zig không hỗ trợ target thumb.
  - Expect: in "cross-compile unavailable, analytic estimate only", vẫn in ước lượng phân tích, thoát 0.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Ước lượng chu kỳ sai lệch nhiều so với thực tế | Medium | Chỉ là khoảng; người dùng đo `g_nn_us_max` ở Rollout pha 1 |
| Thông lượng < 10 sim-s/s | Medium | Báo người dùng; giảm `total_steps` hoặc duyệt tối ưu mô phỏng |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
