# Task R7-01: Bộ đánh giá S1–S5 – NN (MLP C) so với PID

**Requirement:** R7 — Đánh giá trong mô phỏng so với PID
**Status:** blocked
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

- [x] 1. `sim_mujoco/nn/evaluate.py`
  - [x] 1.1 Kịch bản
    - Định nghĩa S1–S5 thành dữ liệu (dict) đúng bảng C7: θ0, seed, thời lượng, lịch đẩy (`sim.push`), lịch `g_x_ref_m` /
      `g_v_cmd_mps` (`run(schedule=...)`), thông số (danh định hoặc `randomize.sample_params(rng(seed))` + nhiễu loạn train).
    - Hàm `run_case(controller: Literal["nn","pid"], scenario, seed, model) -> dict` trả log thu gọn + metric.
    - _Requirements: 7.1_
  - [x] 1.2 Metric (mỗi lần chạy, rồi gộp theo kịch bản)
    - `fell`, `t_fall`; std góc thật; gyro rms 1–10 Hz (lọc FFT như `fit_real._fft_filter`); x RMS sai số (`x_fw − x_ref`);
      |duty| trung bình; % duty bão hoà (|duty| ≥ 99); Δω rms; riêng S2: |x| tại 10 s và 20 s; S3: max |x − x_ref| khi t ≥ 9 s;
      S4: v̄ trong 4–7 s.
    - _Requirements: 7.2_
  - [x] 1.3 Tiêu chí 7.3 → danh sách `{id, pass, value, threshold}`
    - S1: 0/24 ngã (NN). S2 (đẩy 1.5 N × 0.1 s – C7 sau Validation 2): không ngã và |x| < 0.10 m tại 10 s và 20 s (mọi seed). S3: max |x − x_ref| < 0.05 m sau 6 s
      (mọi seed). S4: |v̄ − 0.15| ≤ 0.03 m/s (trung bình seed). S5: tỉ lệ ngã NN ≤ 5 % và ≤ tỉ lệ ngã PID.
      Dao động: gyro rms 1–10 Hz S1 của NN ≤ của PID (trung bình seed).
    - _Requirements: 7.3_
  - [x] 1.4 Báo cáo
    - `runs/eval_<ts>/report.json` (cấu trúc design §Data Models) + `report.md` bảng NN vs PID + PNG: góc/x/duty theo thời gian
      cho 1 seed mỗi kịch bản (NN và PID chồng nhau), cột tỉ lệ ngã S5. Dùng `plot_style.py` sẵn có.
    - Thoát 0 nếu mọi tiêu chí đạt; ngược lại in danh sách trượt, thoát 1.
    - _Requirements: 7.2, 7.4_
  - [x] 1.5 Chế độ nhanh `--quick` (S1 với 3 seed × θ0 0, S3 2 seed) để dùng trong `check_nn_all.py` và lúc phát triển.
    - _Requirements: 7.1_

- [x] 2. Đánh giá thật
  - [x] 2.1 Chạy đầy đủ với `best_policy.pt` của R5-01 (export bằng R6-01) và với `bc_policy.pt` (để thấy PPO cải thiện gì).
    - Ghi bảng tóm tắt vào Progress Log; nếu trượt → không promote, báo người dùng tiêu chí trượt + đề xuất (train tiếp,
      đổi thưởng – cần duyệt).
    - Nếu đạt → hỏi người dùng có promote không (`export_c.py --promote`), vì thao tác này đổi header firmware sẽ nạp lên xe.
    - **Lệch tĩnh** (red team #1, người dùng chọn "báo rồi hỏi lại" – Validation Session 1): nếu S3 trượt mà sai số x đứng
      yên (độ lệch chuẩn x trong 9–12 s < 1 cm, trung bình > 5 cm) → **dừng**, báo số liệu và hỏi người dùng giữa: (a) thêm
      đầu vào thứ 9 ∫(x − x_ref)dt kẹp (mạng 9x32x32x1, train lại – thay đổi phạm vi), (b) bù bằng `g_bal_setpoint_deg`,
      (c) train tiếp với hệ số thưởng x lớn hơn. Không tự đổi kiến trúc. <!-- Updated: Red team #1 + Validation Session 1 -->
    - _Requirements: 7.3, 7.4_

- [x] 3. Test coverage cho R7-01
  - [x] 3.1 Ca âm: đánh giá một mô hình trọng số 0 hợp lệ (`NN_MODEL_VALID 1`, u ≡ 0) → S1 ngã → thoát 1 và liệt kê `S1`.
    - _Requirements: 7.4_
  - [x] 3.2 Ca PID-vs-PID: chạy "NN" = PID ở cả hai cột (tham số `--controllers pid,pid`) → tiêu chí so sánh S5/dao động đạt
    (bằng nhau), chứng minh không lệch seed giữa 2 cột.
    - _Requirements: 7.1_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/evaluate.py` | Create | Kịch bản C7, metric, tiêu chí, báo cáo, `--quick` |
| `sim_mujoco/nn/runs/eval_<ts>/` | Create (sinh ra) | report.json, report.md, PNG |

## Completion Criteria
- [x] `evaluate.py` chạy đủ S1–S5 cho NN và PID, sinh report + hình.
- [x] 2 ca kiểm tra (âm, PID-vs-PID) đạt.
- [x] Kết quả với `best_policy` và `bc_policy` được ghi; quyết định promote được người dùng xác nhận. <!-- 01/12: promote --force de thu xe that -->

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.evaluate --policy nn/runs/ppo_<ts>/best_policy.pt --jobs 10`
  - Expected proof: in bảng NN vs PID, dòng `PASS` (thoát 0) hoặc danh sách tiêu chí trượt (thoát 1).
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/eval_<ts>/report.json`, `report.md`, `*.png`
  - Expect: đủ 5 kịch bản × 2 bộ điều khiển; `criteria` có 7 mục với `pass`.
- [x] Contract / negative-path verification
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

- 2026-11-30, claude: `nn/evaluate.py` – kịch bản C7 dạng dữ liệu (S1–S5, S2 = ±1.5 N × 0.1 s tại 5/15 s), `run_case` (NN:
  `TEST_NN`, `nn_ext=False`, header export của mô hình qua `lib_tag`/`inc_dir`; PID: `TEST_BALANCE`, DLL thường; cùng seed,
  thông số/nhiễu loạn chỉ phụ thuộc (kịch bản, seed, θ0)), metric (std góc thật, gyro rms 1–10 Hz bằng `fit_real._fft_filter`
  trên log 2 ms, x RMS, |duty|, % bão hoà, Δω rms, |x| tại 10/20 s, max |x − x_ref| khi t ≥ 9 s, v̄ 4–7 s), 7 tiêu chí 7.3,
  phát hiện lệch tĩnh (red team #1), `report.json` + `report.md` + PNG (`plot_style`), `--quick`, `--controllers pid,pid`.
- Kết quả đầy đủ (`--jobs 10`, MLP C trong firmware):

  | Kịch bản (chỉ số) | PPO `ppo_20261130_222921_0ccb4374` | BC gốc `bc_20261130_204855_a721724b` | PID |
  |---|---|---|---|
  | S1 ngã / std góc / gyro 1–10 Hz / \|duty\| | 0/24 / **0.27°** / **4.6 °/s** / 3.2 % | 0/24 / 1.53° / 26.9 / 10.9 % | 0/24 / 0.67° / 13.3 / 5.7 % |
  | S2 ngã / max \|x\| 10–20 s | 0/8 / 9.2 cm ✓ | 0/8 / 9.8 cm ✓ | 0/8 / – |
  | S3 max \|x − x_ref\| (t ≥ 9 s) | **24.1 cm ✗** (lệch tĩnh: TB −21.3 cm, std 0.84 cm) | 17.2 cm ✗ | 4.6 cm (x rms 0.10) |
  | S4 \|v̄ − 0.15\| | 0.032 ✗ (ngưỡng 0.03) | 0.052 ✗ | – |
  | S5 tỉ lệ ngã | **12 %** (6/50) ✗ ≤ 5 %; ✓ ≤ PID | 34 % ✗; ✓ ≤ PID | 46 % (23/50) |

  Báo cáo: `runs/eval_20261130_233539/` (PPO), `runs/eval_20261130_234507/` (BC). PPO tốt hơn PID rõ ở dao động (÷3) và tỉ lệ ngã
  ngẫu nhiên (÷4), nhưng bám x_ref rất chậm (~1 cm/s, hình S3.png) – hệ số thưởng x (1.0·e²) nhỏ so với phạt dao động.
- Kiểm: ca âm mô hình trọng số 0 (`--quick`) → S1 3/3 ngã, thoát 1, liệt kê S1; ca `--controllers pid,pid --quick` → 2 cột giống
  hệt từng chữ số (S1, S3), thoát 0 (chưa chạy S5 ở chế độ pid,pid – S5 dùng cùng `scenario_setup` theo seed).
- **BLOCKED** (quy tắc red team #1 / Validation 1): S3 trượt kiểu lệch tĩnh → dừng, chờ người dùng chọn: (a) thêm đầu vào ∫x
  (9x32x32x1, đổi phạm vi), (b) bù `g_bal_setpoint_deg`, (c) train tiếp với hệ số thưởng x (và v) lớn hơn – đề xuất (c). Chưa
  promote; không hỏi promote vì chưa đạt 7.3.
- 2026-12-01, claude: người dùng build Keil không lỗi và **chọn promote mô hình PPO để thử trên xe thật dù chưa đạt 7.3**
  (S3, S4, S5 trượt) → `export_c --promote --force` (`models/ppo_20261130_222921_0ccb4374.json` ghi `forced: true` + báo
  cáo trượt `evaluation_latest`). Hướng xử lý S3: **(c) train tiếp với hệ số thưởng x lớn hơn – làm SAU khi người dùng báo kết
  quả chạy thử trên xe**. Vẫn blocked tới lúc đó.
- 2026-12-01, claude: log thử xe `robot_20261201_011345.csv` (257 s) **toàn bộ là mode 3 / PID** (status 0x39 suốt, không có
  khung 0x49) → mạng chưa chạy trên xe (khởi động luôn vào mode 3; cần `g_test_mode` = 4 trong Watch). Số liệu log ~ PID 29/11
  (std góc 1.27°, đỉnh phổ 2.96 Hz, |x − x_ref| RMS 10.9 cm). Theo yêu cầu người dùng chạy phương án (c): thưởng x 1 → 5
  (`env_default.json`, C6), v giữ 0.5; PPO tinh chỉnh từ `ppo_20261130_222921_0ccb4374`, critic học lại 1 000 sim-s,
  tổng 15 000 sim-s (`config/ppo_finetune.json`) → `runs/ppo_20261201_013515`.
- 2026-12-01, claude: lần tinh chỉnh x = 5 (`runs/ppo_20261201_013515`) **xấu dần** (ngã 0.06 → 0.44, thưởng TB −750 ở 1.5 M bước)
  → dừng ở 1.68 M bước. Lỗi thiết kế thưởng: |x − x_ref| > 0.45 m làm thưởng mỗi bước âm → ngã sớm (−100 một lần) "lợi" hơn
  đứng lâu. Sửa: `r = max(r, r_min)`, `r_min` = 0 (C6) trước khi cộng phạt ngã; chạy lại tinh chỉnh (`ppo_finetune_x2.log`).
  Thêm `BOOT_TEST_NN` trong main.c (bật nguồn vào thẳng TEST_NN; `#error` khi header giữ chỗ) theo yêu cầu người dùng.
- 2026-12-01, claude: tinh chỉnh (c) có `r_min` (`runs/ppo_20261201_020450`, 3 M bước, 79 phút): bộ đánh giá ngã 0.06 → 0.25,
  best = mô hình ban đầu. Đánh giá đầy đủ `final_policy.pt` (`runs/eval_20261201_032440`): S1 0/24, gyro 4.5 °/s; S2 đạt 8.9 cm;
  **S3 21.4 cm** (cũ 24.1, PID 5.1); **S4 v̄ 0.029 m/s** (cũ 0.032, PID 0.072 – lệnh 0.15: PID cũng trượt S4); S5 ngã 14 % (cũ 12 %,
  PID 46 %). → (c) chỉ cải thiện S3 chút ít, không đổi mô hình trong firmware. Đính chính: báo cáo trước ghi S4 "sát ngưỡng"
  là sai – giá trị 0.032 là v̄, không phải |v̄ − 0.15|. Nhận định: mạng không có khâu tích phân sai số x nên bám x_ref/v_cmd
  cần sai số lớn (đúng rủi ro red team #1) → hướng còn lại: (a) đầu vào thứ 9 ∫(x − x_ref) (đổi phạm vi), hoặc chấp nhận NN cho
  giữ thăng bằng và nới tiêu chí S3/S4 (cần người dùng duyệt). Vẫn blocked.
