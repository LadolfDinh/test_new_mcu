# Task R10-01: Cổng kiểm tra tổng hợp `check_nn_all.py` + truy nguồn gốc mô hình

**Requirement:** R10 — Bảo mật & độ tin cậy của quy trình
**Status:** pending
**Priority:** P1
**Estimated Effort:** 2.5h
**Dependencies:** tasks/task-R7-01-evaluation-suite-vs-pid.md, tasks/task-R8-01-telemetry-mode-bits.md, tasks/task-R9-01-performance-budget-and-bench.md
**Spec:** specs/nn-balance-policy/

## Objective
Một lệnh duy nhất chạy trước mỗi lần nạp lên xe: xác nhận header trong `Core/Inc` đúng mô hình đã đánh giá, C khớp torch,
giới hạn an toàn không đổi, chế độ PID không đổi, NN đứng được ở kịch bản cơ bản, telemetry đúng – thoát 0 mới được nạp.

## Constraints
- **MUST**: Gọi lại các script đã có (không chép logic): `common.check_safety_defines`, `check_pid_regression`,
  `check_firmware_nn`, `check_c_parity`, `check_telemetry`, `evaluate --quick`, `pc_monitor/selftest.py`, `bench sim` (quick).
- **MUST**: Với header `NN_MODEL_VALID 1`: tìm `sim_mujoco/nn/models/<NN_MODEL_ID>.pt`; thiếu → trượt (mô hình không truy được nguồn gốc).
- **MUST**: Không ghi thông tin cá nhân/bí mật vào output (10.5): quét manifest của mô hình (`models/*.json`) tìm `C:\Users`,
  `secrets`, `password`, `ssid` → trượt nếu có.
- **MUST NOT**: Tự promote/nạp; chỉ báo.

## Implementation Steps

- [ ] 1. `sim_mujoco/nn/check_nn_all.py`
  - [ ] 1.1 Các bước (mỗi bước in `OK`/`FAIL` + thời gian)
    1. Giới hạn an toàn không đổi (`check_safety_defines() == []`).
    2. Hồi quy PID (`check_pid_regression`); trượt → in gợi ý: "neu nguoi dung CHU Y sua chuoi PID: hoi xac nhan roi chay
       `python -m nn.common --rebaseline --user-approved --reason ...`" (red team #5).
    3. Kiểm firmware NN + an toàn (`check_firmware_nn`).
    4. Header: đọc `NN_MODEL_ID`, `NN_MODEL_VALID`; nếu VALID 1 → có `models/<id>.pt` + `.json`, sha256 state_dict khớp đuôi id.
    5. Khớp C–torch (`check_c_parity --policy models/<id>.pt`, dùng header trong `Core/Inc`).
    6. Đánh giá nhanh (`evaluate --quick` với header trong `Core/Inc`) + đọc `models/<id>.json` có `report.pass == true` của bản đầy đủ.
    7. Telemetry (`check_telemetry`) + `pc_monitor/selftest.py`.
    8. Quét bí mật/thông tin cá nhân trong `models/*.json` và manifest.
    - Header giữ chỗ (VALID 0): bước 4–6 in `SKIP (placeholder)` và kết quả tổng vẫn có thể là OK (firmware an toàn để nạp, TEST_NN không arm).
    - _Requirements: 10.4, 10.5, 2.7, 1.8, 6.3, 7.3_
  - [ ] 1.2 Kết thúc: in bảng tóm tắt + nhắc "Build Keil (F7) roi nap (F8); lam theo Rollout pha 1-3 trong design.md"; thoát 0/1.
    - _Requirements: 10.4_

- [ ] 2. Hoàn thiện truy nguồn gốc
  - [ ] 2.1 Kiểm mọi script train/thu dữ liệu/đánh giá gọi `common.write_manifest` (grep trong `check_nn_all.py --audit`);
    `export_c.py --promote` chép manifest gộp (teacher → bc → ppo → eval) vào `models/<id>.json`.
    - _Requirements: 10.2_
  - [ ] 2.2 Kiểm nạp an toàn: grep toàn `sim_mujoco/nn/` – mọi `torch.load` có `weights_only=True`; `PPO.load` chỉ nhận
    đường dẫn trong `sim_mujoco/nn/runs/` hoặc `models/` (assert trong `train_ppo.py --resume`).
    - _Requirements: 10.1_

- [ ] 3. Test coverage cho R10-01
  - [ ] 3.1 Ca âm `safety`: bản sao tạm `main.c` đổi `RPM_REF_MAX` (qua biến môi trường `MAIN_C` trỏ file tạm) → bước 1 FAIL, thoát 1.
    - _Requirements: 10.4, 2.7_
  - [ ] 3.2 Ca âm `untraceable`: header VALID 1 với `NN_MODEL_ID` không có trong `models/` (dùng `inc_dir` tạm) → bước 4 FAIL.
    - _Requirements: 10.4_
  - [ ] 3.3 Ca âm `secret`: manifest tạm chứa chuỗi `C:\Users\x` → bước 8 FAIL.
    - _Requirements: 10.5_
  - [ ] 3.4 Ca dương: trạng thái repo hiện tại (giữ chỗ hoặc mô hình đã promote) → thoát 0.
    - _Requirements: 10.4_
  - [ ] 3.5 Tái lập BC: `train_bc.py` 2 lần cùng seed → `state_dict` bằng nhau (gọi lại ca 4.1 của R4-01).
    - _Requirements: 10.3_

- [ ] 4. Hoàn tất spec
  - [ ] 4.1 Cập nhật `sim_mujoco/README.md` (mục mới "Mạng nơ-ron (sim_mujoco/nn)": lệnh chạy pipeline, nơi lưu, cổng kiểm tra)
    và `CLAUDE.md` mục "Lệnh hay dùng" + "Vấn đề đang mở" (chế độ `TEST_NN`, chờ người dùng thử trên xe).
    - _Requirements: 10.4_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/check_nn_all.py` | Create | Cổng kiểm tra 8 bước + `--audit`, `--quick` |
| `sim_mujoco/nn/export_c.py` | Modify | Gộp manifest khi promote |
| `sim_mujoco/nn/train_ppo.py` | Modify | Assert đường dẫn `--resume` |
| `sim_mujoco/README.md` | Modify | Hướng dẫn pipeline NN |
| `CLAUDE.md` | Modify | Lệnh hay dùng + vấn đề đang mở |

## Completion Criteria
- [ ] `check_nn_all.py` thoát 0 trên repo hiện tại; 3 ca âm thoát 1 đúng bước.
- [ ] Mọi `torch.load` dùng `weights_only=True` (grep 0 vi phạm).
- [ ] README + CLAUDE.md có lệnh chạy pipeline và cổng kiểm tra.

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.check_nn_all`
  - Expected proof: 8 dòng `OK` (hoặc `SKIP (placeholder)` cho 4–6), dòng cuối `GATE PASS`, thoát 0.
- [ ] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/models/<model_id>.json` (nếu đã promote)
  - Expect: có chuỗi manifest teacher → bc → ppo → eval, `report.pass` true, không có đường dẫn tuyệt đối.
- [ ] Contract / negative-path verification
  - Check: ca 3.1, 3.2, 3.3.
  - Expect: mỗi ca `GATE FAIL` tại đúng bước, thoát 1.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Cổng chạy lâu nên bị bỏ qua | Medium | Dùng `--quick` cho đánh giá (~2 phút); bản đầy đủ đã lưu trong `models/<id>.json` |
| Người dùng nạp mà không chạy cổng | Medium | `export_c.py --promote` và README nhắc; không chặn được về kỹ thuật |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
