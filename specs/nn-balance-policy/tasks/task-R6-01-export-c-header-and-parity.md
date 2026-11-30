# Task R6-01 (P): Xuất trọng số sang header C + kiểm tra khớp C ↔ torch

**Requirement:** R6 — Xuất trọng số sang C và kiểm tra khớp
**Status:** pending
**Priority:** P1
**Estimated Effort:** 3h
**Dependencies:** tasks/task-R4-01-bc-teacher-data-and-training.md
**Spec:** specs/nn-balance-policy/

## Objective
Sinh `nn_policy_weights.h` đúng Contract C4 từ một `PolicyMLP` bất kỳ (BC hoặc PPO) và chứng minh MLP chạy bằng C trong
firmware (đường triển khai thật) cho cùng kết quả với torch, cả với vector ngẫu nhiên lẫn trên quỹ đạo vòng kín.

## Constraints
- **MUST**: Định dạng đúng C4 (tên mảng, layout `[out][in]` như `Linear.weight`, `'%.9e' + 'f'`, `NN_MODEL_VALID 1U`,
  `NN_MODEL_ID`, `NN_TRAINED_OBS_VER`/`NN_TRAINED_DIV` lấy từ `common.fw_constants()`).
- **MUST**: Mặc định ghi vào `runs/<run>/export/nn_policy_weights.h`; chỉ ghi đè `testNewBrain/Core/Inc/nn_policy_weights.h`
  khi có `--promote` (và chép mô hình + manifest vào `sim_mujoco/nn/models/<model_id>.pt/.json`).
- **MUST**: Từ chối (không ghi file, thoát 1) nếu shape ≠ 8-32-32-1 hoặc có trọng số không hữu hạn (6.2).
- **SHOULD**: `--promote` chỉ chạy khi `check_c_parity.py` và `evaluate.py` của mô hình đó đã đạt (đọc `report.json`);
  `--force` để bỏ qua phải in cảnh báo đỏ.
- **MUST NOT**: Sửa tay header sinh ra.

## Implementation Steps

- [ ] 1. `sim_mujoco/nn/export_c.py`
  - [ ] 1.1 Sinh header
    - Input `--policy <.pt>`; `model_id = <run_id>_<sha256(state_dict bytes theo thứ tự khoá)[:8]>`.
    - Kiểm shape và `torch.isfinite`; ghi file bằng `newline='\n'`, mã hoá ASCII; comment đầu có model_id, ngày, nguồn `.pt`.
    - _Requirements: 6.1, 6.2_
  - [ ] 1.2 `--promote`
    - Ghi đè header trong `Core/Inc`, chép `.pt` + `.json` (manifest + kết quả đánh giá) vào `models/`, in nhắc:
      "Build Keil (F7) + nap (F8); chay check_nn_all.py truoc khi nap".
    - _Requirements: 6.1_

- [ ] 2. `sim_mujoco/nn/check_c_parity.py`
  - [ ] 2.1 Khớp từng vector (6.3)
    - Dựng DLL với `build(tag='parity_<model_id[:8]>', inc_dir=<thư mục header export>)`; gọi `sim_nn_forward` trên
      10 000 vector: 8 000 đều trong ±5 (C1 clip) + 2 000 lấy từ `teacher.npz` hoặc log mô phỏng; so với `PolicyMLP.forward`
      (float32) → max |Δy| ≤ 1e-5; in phân vị.
    - _Requirements: 6.3_
  - [ ] 2.2 Khớp vòng kín (6.4)
    - `FwSim(mode=4, nn_ext=False, lib_tag=..., inc_dir=...)` danh định, seed 0, 10 s; ở mỗi bước NN ghi `g_nn_obs`, `g_nn_u`;
      phát lại `obs` qua torch → max |clamp(y) − g_nn_u| ≤ 1e-5. (`g_nn_us` luôn 0 trong mô phỏng vì DWT chỉ chạy theo thời gian mô phỏng, không trôi trong 1 ngắt – thời gian thật đo trên xe, R9-01.)
    - _Requirements: 6.4_
  - [ ] 2.3 Header giữ chỗ (6.5)
    - Kiểm header trong `Core/Inc` tồn tại và firmware dựng được với nó (`NN_MODEL_VALID` 0 hoặc mô hình đã promote).
    - _Requirements: 6.5_

- [ ] 3. Test coverage cho R6-01
  - [ ] 3.1 Từ chối: `.pt` có `l1.weight` shape [16, 8] → thoát 1, không tạo file; `.pt` có NaN → thoát 1.
    - _Requirements: 6.2_
  - [ ] 3.2 Khứ hồi: đọc ngược header sinh ra (regex) → mảng float32 bằng đúng từng bit `state_dict` gốc.
    - _Requirements: 6.1_
  - [ ] 3.3 Chạy `check_c_parity.py` với `bc_policy.pt` của R4-01 (chưa cần PPO).
    - _Requirements: 6.3, 6.4_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/export_c.py` | Create | Sinh header C4, `--promote` |
| `sim_mujoco/nn/check_c_parity.py` | Create | Khớp vector + khớp vòng kín |
| `testNewBrain/Core/Inc/nn_policy_weights.h` | Modify (chỉ khi `--promote`) | Header trọng số triển khai |
| `sim_mujoco/nn/models/` | Create (khi promote) | `<model_id>.pt` + `.json` |

## Completion Criteria
- [ ] Header export của `bc_policy.pt` đạt 6.3 và 6.4 (in max |Δ| thật).
- [ ] Khứ hồi header ↔ state_dict bằng từng bit.
- [ ] 2 ca từ chối đạt.
- [ ] Chưa promote ở task này (promote là bước của người dùng/R10-01 sau khi đánh giá đạt).

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.export_c --policy nn/runs/bc_<ts>/bc_policy.pt && python -m nn.check_c_parity --policy nn/runs/bc_<ts>/bc_policy.pt`
  - Expected proof: in `vector parity max|dy|=…e-0x <= 1e-5` và `closed-loop parity max|du|=… <= 1e-5`, thoát 0.
- [ ] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/bc_<ts>/export/nn_policy_weights.h`
  - Expect: đúng khung C4, 1 377 số, `NN_TRAINED_DIV` = `NN_DIV` của main.c.
- [ ] Contract / negative-path verification
  - Check: ca 3.1; sửa tay 1 số trong header export rồi chạy parity.
  - Expect: thoát 1 (export); parity trượt với max |Δ| > 1e-5 (chứng minh phép kiểm có tác dụng).

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| ARMCLANG gộp FMA, lệch số với gcc `-ffp-contract=off` | Low | Lệch ~1e-6 < ngưỡng 1e-5; người dùng có thể so `g_nn_u` trên xe với log |
| Promote nhầm mô hình chưa đánh giá | High | `--promote` đòi report đạt; `check_nn_all.py` chạy lại trước khi nạp |
| Header CRLF làm đổi mã băm DLL | Low | Ghi `newline='\n'`; `_key` đã chuẩn hoá CRLF |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
