# Task R7-01: Bộ đánh giá S1–S5 – NN (MLP C) so với PID

**Requirement:** R7 — Đánh giá trong mô phỏng so với PID
**Status:** pending
**Priority:** P1
**Estimated Effort:** 4h
**Dependencies:** tasks/task-R6-01-export-c-header-and-parity.md, tasks/task-R5-01-ppo-finetune-from-bc.md
**Spec:** specs/nn-balance-policy/

## Objective
Đo NN và PID trên cùng bộ kịch bản Contract C7, cùng seed, bằng **đường triển khai thật** (MLP C trong firmware), xuất
báo cáo số + hình và quyết định đạt/trượt theo 7.3 – là điều kiện để promote mô hình và nạp lên xe.

## Constraints
- **MUST**: NN chạy `TEST_NN` với `nn_ext=False` và header export của mô hình (`lib_tag`, `inc_dir`); PID chạy `TEST_BALANCE`
  với DLL thường; thông số danh định = `params.py` (S1–S4), bảng C5 cho S5; luôn bật độ rơ.
- **MUST**: Ngưỡng đúng 7.3; đổi ngưỡng phải được người dùng duyệt và ghi lý do vào requirements.md.
- **MUST**: Thoát mã ≠ 0 và liệt kê tiêu chí trượt khi không đạt (7.4).
- **SHOULD**: Chạy song song (`multiprocessing`, 10 tiến trình); tái dùng `sim.metrics` và hàm phổ của `fit_real.py` (gyro 1–10 Hz) – không viết lại.

## Implementation Steps

- [ ] 1. `sim_mujoco/nn/evaluate.py`
  - [ ] 1.1 Kịch bản
    - Định nghĩa S1–S5 thành dữ liệu (dict) đúng bảng C7: θ0, seed, thời lượng, lịch đẩy (`sim.push`), lịch `g_x_ref_m` /
      `g_v_cmd_mps` (`run(schedule=...)`), thông số (danh định hoặc `randomize.sample_params(rng(seed))` + nhiễu loạn train).
    - Hàm `run_case(controller: Literal["nn","pid"], scenario, seed, model) -> dict` trả log thu gọn + metric.
    - _Requirements: 7.1_
  - [ ] 1.2 Metric (mỗi lần chạy, rồi gộp theo kịch bản)
    - `fell`, `t_fall`; std góc thật; gyro rms 1–10 Hz (lọc FFT như `fit_real._fft_filter`); x RMS sai số (`x_fw − x_ref`);
      |duty| trung bình; % duty bão hoà (|duty| ≥ 99); Δω rms; riêng S2: |x| tại 10 s và 20 s; S3: max |x − x_ref| khi t ≥ 9 s;
      S4: v̄ trong 4–7 s.
    - _Requirements: 7.2_
  - [ ] 1.3 Tiêu chí 7.3 → danh sách `{id, pass, value, threshold}`
    - S1: 0/24 ngã (NN). S2 (đẩy 1.5 N × 0.1 s – C7 sau Validation 2): không ngã và |x| < 0.10 m tại 10 s và 20 s (mọi seed). S3: max |x − x_ref| < 0.05 m sau 6 s
      (mọi seed). S4: |v̄ − 0.15| ≤ 0.03 m/s (trung bình seed). S5: tỉ lệ ngã NN ≤ 5 % và ≤ tỉ lệ ngã PID.
      Dao động: gyro rms 1–10 Hz S1 của NN ≤ của PID (trung bình seed).
    - _Requirements: 7.3_
  - [ ] 1.4 Báo cáo
    - `runs/eval_<ts>/report.json` (cấu trúc design §Data Models) + `report.md` bảng NN vs PID + PNG: góc/x/duty theo thời gian
      cho 1 seed mỗi kịch bản (NN và PID chồng nhau), cột tỉ lệ ngã S5. Dùng `plot_style.py` sẵn có.
    - Thoát 0 nếu mọi tiêu chí đạt; ngược lại in danh sách trượt, thoát 1.
    - _Requirements: 7.2, 7.4_
  - [ ] 1.5 Chế độ nhanh `--quick` (S1 với 3 seed × θ0 0, S3 2 seed) để dùng trong `check_nn_all.py` và lúc phát triển.
    - _Requirements: 7.1_

- [ ] 2. Đánh giá thật
  - [ ] 2.1 Chạy đầy đủ với `best_policy.pt` của R5-01 (export bằng R6-01) và với `bc_policy.pt` (để thấy PPO cải thiện gì).
    - Ghi bảng tóm tắt vào Progress Log; nếu trượt → không promote, báo người dùng tiêu chí trượt + đề xuất (train tiếp,
      đổi thưởng – cần duyệt).
    - Nếu đạt → hỏi người dùng có promote không (`export_c.py --promote`), vì thao tác này đổi header firmware sẽ nạp lên xe.
    - **Lệch tĩnh** (red team #1, người dùng chọn "báo rồi hỏi lại" – Validation Session 1): nếu S3 trượt mà sai số x đứng
      yên (độ lệch chuẩn x trong 9–12 s < 1 cm, trung bình > 5 cm) → **dừng**, báo số liệu và hỏi người dùng giữa: (a) thêm
      đầu vào thứ 9 ∫(x − x_ref)dt kẹp (mạng 9x32x32x1, train lại – thay đổi phạm vi), (b) bù bằng `g_bal_setpoint_deg`,
      (c) train tiếp với hệ số thưởng x lớn hơn. Không tự đổi kiến trúc. <!-- Updated: Red team #1 + Validation Session 1 -->
    - _Requirements: 7.3, 7.4_

- [ ] 3. Test coverage cho R7-01
  - [ ] 3.1 Ca âm: đánh giá một mô hình trọng số 0 hợp lệ (`NN_MODEL_VALID 1`, u ≡ 0) → S1 ngã → thoát 1 và liệt kê `S1`.
    - _Requirements: 7.4_
  - [ ] 3.2 Ca PID-vs-PID: chạy "NN" = PID ở cả hai cột (tham số `--controllers pid,pid`) → tiêu chí so sánh S5/dao động đạt
    (bằng nhau), chứng minh không lệch seed giữa 2 cột.
    - _Requirements: 7.1_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/evaluate.py` | Create | Kịch bản C7, metric, tiêu chí, báo cáo, `--quick` |
| `sim_mujoco/nn/runs/eval_<ts>/` | Create (sinh ra) | report.json, report.md, PNG |

## Completion Criteria
- [ ] `evaluate.py` chạy đủ S1–S5 cho NN và PID, sinh report + hình.
- [ ] 2 ca kiểm tra (âm, PID-vs-PID) đạt.
- [ ] Kết quả với `best_policy` và `bc_policy` được ghi; quyết định promote được người dùng xác nhận.

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.evaluate --policy nn/runs/ppo_<ts>/best_policy.pt --jobs 10`
  - Expected proof: in bảng NN vs PID, dòng `PASS` (thoát 0) hoặc danh sách tiêu chí trượt (thoát 1).
- [ ] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/eval_<ts>/report.json`, `report.md`, `*.png`
  - Expect: đủ 5 kịch bản × 2 bộ điều khiển; `criteria` có 7 mục với `pass`.
- [ ] Contract / negative-path verification
  - Check: ca 3.1 (mô hình u ≡ 0).
  - Expect: thoát 1, liệt kê `S1`.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| PID baseline tự trượt S2–S4 làm ngưỡng tuyệt đối không hợp lý | Medium | Báo người dùng kèm số PID; chỉ đổi ngưỡng khi được duyệt |
| Đánh giá lâu (S5 50 × 20 s × 2) | Low | Song song 10 tiến trình (~3–4 phút) |
| Seed khác nhau giữa NN và PID làm so sánh lệch | Medium | Ca PID-vs-PID |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
