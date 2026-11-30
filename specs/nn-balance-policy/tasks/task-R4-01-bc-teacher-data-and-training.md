# Task R4-01: Thu dữ liệu giáo viên (chuỗi PID) + train BC

**Requirement:** R4 — Học bắt chước (BC) từ chuỗi PID
**Status:** done
**Priority:** P1
**Estimated Effort:** 4h (+ ~10 phút máy chạy)
**Dependencies:** tasks/task-R3-02-gym-env-randomization-reward.md
**Spec:** specs/nn-balance-policy/

## Objective
Tạo chính sách BC – MLP 8-32-32-1 bắt chước duty trung bình của chuỗi PID trên dữ liệu do **firmware** sinh ra
(`g_nn_obs`, `g_nn_teacher_u` ở `TEST_BALANCE`) với vật lý ngẫu nhiên hoá + nhiễu loạn – để làm điểm khởi đầu cho PPO.

## Constraints
- **MUST**: Dữ liệu lấy qua `BalanceEnv(mode="teacher")` (quan sát = firmware, nhịp `NN_DIV`) – không tính lại bằng Python.
- **MUST**: Kiến trúc `PolicyMLP` đúng Contract C2 (khoá `l1`, `l2`, `out`), dùng chung cho BC, PPO, exporter.
- **MUST**: Chia train/val theo episode (4.2); `seed_everything` + `torch.use_deterministic_algorithms(True)` (10.3).
- **MUST**: Ghi manifest (10.2); lưu `state_dict` bằng `torch.save`, nạp bằng `torch.load(weights_only=True)` (10.1).
- **SHOULD**: Episode giáo viên bị ngã (PID đôi khi ngã với thông số cực đoan) vẫn giữ dữ liệu **trước** lúc ngã 0.5 s, bỏ phần cuối.

## Implementation Steps

- [x] 1. `sim_mujoco/nn/policy.py`
  - [x] 1.1 `class PolicyMLP(nn.Module)`: `l1 = Linear(8, 32)`, `l2 = Linear(32, 32)`, `out = Linear(32, 1)`, tanh, tanh;
    `forward(obs) -> y` (chưa clamp); `act(obs) -> clamp(y, −1, 1)`.
    - `load_policy(path) -> PolicyMLP` (weights_only), `save_policy(model, path, meta: dict)` (ghi kèm `.json` cạnh `.pt`).
    - `from_sb3(ppo_model) -> PolicyMLP` (map `mlp_extractor.policy_net[0]`, `[2]`, `action_net` → `l1`, `l2`, `out`) – dùng ở R5-01.
    - _Requirements: 4.3_

- [x] 2. Thu dữ liệu (`sim_mujoco/nn/collect_teacher.py`)
  - [x] 2.1 CLI `--episodes 200 --episode-s 20 --jobs 10 --seed 0`
    - Mỗi worker (`multiprocessing`, spawn) chạy `BalanceEnv(mode="teacher", cfg với episode_s=20)` với seed `seed + ep`;
      ghi mỗi bước: `obs[8]`, `info["teacher_u"]`, `episode`, `t`.
    - Tổng ≥ 200 × 20 s × (1000 / `NN_DIV`) mẫu (vd 800 k ở 5 ms).
    - Lưu `runs/teacher_<ts>/teacher.npz` + `manifest.json` (bảng C5, cấu hình nhiễu loạn, số episode ngã).
    - _Requirements: 4.1_
  - [x] 2.2 Thống kê in ra: phân bố từng thành phần quan sát (min/max/p1/p99), tỉ lệ episode PID ngã, thời gian chạy.
    - _Requirements: 4.1_

- [x] 3. Train (`sim_mujoco/nn/train_bc.py`)
  - [x] 3.1 CLI `--data <npz> --epochs 50 --lr 1e-3 --batch 1024 --seed 0`
    - Chia 90/10 theo `episode`; Adam, MSE trên `y` so với `teacher_u`; giảm lr theo cosine; early stopping theo val (patience 8).
    - Báo R² val = 1 − MSE/Var(teacher_u). Đạt khi ≥ 0.90.
    - Lưu `runs/bc_<ts>/bc_policy.pt` (+ `.json` có R², số mẫu, sha256 dữ liệu) và `manifest.json`.
    - _Requirements: 4.2, 4.3, 4.4_
  - [x] 3.2 Chạy thử chính sách BC trong vòng kín
    - `BalanceEnv(mode="nn", nominal=True, disturb=False, episode_s=20)` seed 0–7, hành động = `PolicyMLP.act(obs)`.
    - Ghi số episode đứng hết 20 s, std góc thật; in bảng; lưu vào `bc_policy.json`.
    - _Requirements: 4.5_

- [x] 4. Test coverage cho R4-01
  - [x] 4.1 Tái lập: chạy `train_bc.py` 2 lần cùng seed trên 1 npz nhỏ (`--episodes 10` trước đó) → `state_dict` bằng nhau từng phần tử.
    - _Requirements: 4.3_
  - [x] 4.2 Chia theo episode: kiểm tập episode của train ∩ val = ∅ (assert trong code + in ra).
    - _Requirements: 4.2_
  - [x] 4.3 `from_sb3` → `PolicyMLP` cho cùng đầu ra với `ppo.policy` (mean, deterministic) trên 1 000 obs ngẫu nhiên (≤ 1e-6).
    - _Requirements: 4.3_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/policy.py` | Create | `PolicyMLP`, nạp/lưu an toàn, `from_sb3` |
| `sim_mujoco/nn/collect_teacher.py` | Create | Thu dữ liệu giáo viên song song |
| `sim_mujoco/nn/train_bc.py` | Create | Train BC + chạy thử vòng kín |

## Completion Criteria
- [x] `teacher.npz` ≥ 200 episode, manifest đầy đủ.
- [x] `bc_policy.pt` có R² val ≥ 0.90 (ghi số thật vào Progress Log; nếu < 0.90 → ghi lý do, vẫn chuyển R5-01 nhưng báo người dùng).
- [x] Kết quả chạy thử vòng kín 8 seed được ghi (so với spike R4-00).
- [x] Ca tái lập và chia episode đạt.

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.collect_teacher --episodes 200 --jobs 10 && python -m nn.train_bc --data nn/runs/teacher_<ts>/teacher.npz`
  - Expected proof: in `R2_val=0.9x` và `closed-loop: k/8 survived 20 s`.
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/bc_<ts>/bc_policy.pt`, `bc_policy.json`, `manifest.json`
  - Expect: `.pt` nạp được bằng `torch.load(weights_only=True)`; manifest có sha256 main.c và bảng C5.
- [x] Contract / negative-path verification
  - Check: `load_policy` trên file `.pt` chứa object pickle tuỳ ý (tạo trong test).
  - Expect: bị từ chối (`weights_only=True` ném lỗi), không thực thi code.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Nhãn giáo viên 1 kHz bị lấy mẫu ở 5 ms gây nhiễu nhãn | Medium | Đã đánh giá ở spike; R² và vòng kín cho biết |
| BC đứng được trên dữ liệu nhưng ngã vòng kín (lệch phân bố) | Medium | Nhiễu loạn vật lý trong dữ liệu; PPO sửa tiếp |
| Dữ liệu lớn (~800 k × 8 float = 26 MB) | Low | npz nén, trong `runs/` (gitignored) |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: tạo `nn/policy.py` (PolicyMLP C2, `save_policy`/`load_policy` weights_only, `state_sha256`,
  `from_sb3`/`to_sb3`), `nn/collect_teacher.py` (Pool spawn, `BalanceEnv(mode="teacher")`, bỏ 0.5 s cuối khi ngã, npz +
  manifest có bảng C5 + thống kê), `nn/train_bc.py` (chia 90/10 theo episode, Adam + cosine + dừng sớm, R², vòng kín 8 seed;
  manifest chép bảng C5 từ manifest teacher – thêm sau lần chạy dưới, lần này bảng C5 nằm ở manifest teacher, nối qua
  `data_sha256`), `nn/check_bc.py` 4/4 (tái lập từng bit, chia episode không giao, SB3 ↔ PolicyMLP lệch 0, pickle độc bị từ chối).
- Dữ liệu `runs/teacher_20261130_204218`: 200 episode × 20 s, **616 262 mẫu** (< 800 k dự kiến vì PID ngã 84/200, đã cắt
  0.5 s cuối), 3 125 sim-s trong 369 s (8.5 sim-s/s, 10 tiến trình). Chẩn đoán (script tạm): chạy lại 84 seed ngã cùng vật lý
  nhưng không nhiễu loạn → 0/84 ngã; xung lực lớn nhất nhóm ngã p50 0.22 N·s (nhóm đứng 0.14) → PID chỉ ngã do cú đẩy mạnh
  ở đầu trên dải train (1.5 N × 0.2 s = 0.3 N·s), vật lý ngẫu nhiên hoá không gây ngã.
- BC `runs/bc_20261130_204855`: **R² val 0.9921** (MSE 3.1e-4; 551 583 mẫu train / 64 679 val, 20 episode val), dừng sớm
  epoch 46, 613 s. Vòng kín danh định 20 s seed 0–7: **đứng 8/8, std góc 1.29–1.49° (TB 1.40°)** – spike R4-00 BC@5: 8/8,
  2.62°; PID 0.66°. Ghi chú ngoài Related Files: sửa `nn/env.py` (race `_cleanup_stale_dlls` xoá DLL của tiến trình khác
  giữa chép → nạp, lộ ra khi chạy song song) – commit riêng `fix(R3-02)`. Còn lại: không.
