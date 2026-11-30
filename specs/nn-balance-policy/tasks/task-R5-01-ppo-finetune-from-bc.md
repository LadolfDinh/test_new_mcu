# Task R5-01: Tinh chỉnh PPO từ chính sách BC

**Requirement:** R5 — Tinh chỉnh bằng PPO
**Status:** pending
**Priority:** P1
**Estimated Effort:** 5h code + 1–3 h máy chạy
**Dependencies:** tasks/task-R4-01-bc-teacher-data-and-training.md
**Spec:** specs/nn-balance-policy/

## Objective
Train PPO (stable-baselines3) trên `BalanceEnv` ngẫu nhiên hoá, actor khởi tạo từ BC, critic học trước, để có chính sách
tốt hơn PID trong mô phỏng; xuất actor tốt nhất thành `best_policy.pt` cùng định dạng `PolicyMLP`.

## Constraints
- **MUST**: Actor đúng 8→[32 tanh]→[32 tanh]→Linear 1 (`net_arch=dict(pi=[32, 32], vf=[64, 64])`, `activation_fn=nn.Tanh`,
  `ortho_init=False` khi nạp BC); `action_space = Box(-1, 1, (1,))`.
- **MUST**: Siêu tham số đọc từ `sim_mujoco/nn/config/ppo_default.json`; mọi lần chạy ghi manifest (10.2).
- **MUST**: Chọn mô hình tốt nhất theo (tỉ lệ ngã thấp nhất, rồi thưởng trung bình cao nhất) trên bộ đánh giá cố định.
- **SHOULD**: Mặc định 10 env (`SubprocVecEnv`, spawn), `device="cpu"`.
- **MUST NOT**: Dùng `VecNormalize` (chuẩn hoá đã cố định trong firmware – Contract C1).

## Implementation Steps

- [ ] 1. Cấu hình
  - [ ] 1.1 `config/ppo_default.json`
    - `n_envs 10, horizon_s 2.0, rollout_s 5.12, batch_size 2048, n_epochs 10, learning_rate 3e-4 (giảm tuyến tính về 3e-5),
      gae_lambda 0.95, clip_range 0.2, ent_coef 0.0, vf_coef 0.5, max_grad_norm 0.5, target_kl 0.02, log_std_init -2.0,
      total_sim_s 25_000, critic_warmup_sim_s 1_000, eval_every_sim_s 500, eval_episodes 8, ckpt_every_sim_s 1_250, seed 0`.
    - **Đại lượng theo thời gian, không theo bước** (red team #2): `train_ppo.py` đổi sang bước từ `dt_nn = NN_DIV × tick_s`
      (đọc `common.fw_constants()`): `gamma = 1 − dt_nn / horizon_s` (5 ms → 0.9975; 1 ms → 0.9995),
      `n_steps = round(rollout_s / dt_nn)` (5 ms → 1024), `total_steps = total_sim_s / dt_nn` (5 ms → 5 M), tương tự warmup/eval/ckpt.
      In các giá trị đã suy ra lúc khởi động và ghi vào manifest.
    - <!-- Updated: Red team #2 — gamma, n_steps tinh tu NN_DIV -->
    - Tham chiếu `env_default.json` (thưởng C6, episode 15 s).
    - _Requirements: 5.4_

- [ ] 2. `sim_mujoco/nn/train_ppo.py`
  - [ ] 2.1 Dựng mô hình + nạp BC
    - `PPO("MlpPolicy", vec_env, policy_kwargs=..., device="cpu", seed=cfg.seed)`; chép `l1`, `l2`, `out` của
      `bc_policy.pt` vào `mlp_extractor.policy_net[0]`, `[2]`, `action_net`; kiểm sau khi chép: đầu ra mean của PPO = BC
      trên 1 000 obs (≤ 1e-6).
    - `--bc none` cho phép chạy PPO từ đầu (chỉ dùng khi spike/BC no-go và người dùng đã đồng ý).
    - _Requirements: 5.1, 5.2_
  - [ ] 2.2 Học trước critic
    - Đóng băng `mlp_extractor.policy_net`, `action_net`, `log_std` (`requires_grad=False`) trong số bước ứng với `critic_warmup_sim_s`
      (`model.learn(warmup_steps, reset_num_timesteps=False)`), rồi mở băng và học tiếp phần còn lại.
    - Kiểm: sau giai đoạn này trọng số actor không đổi (so tổng tuyệt đối chênh = 0).
    - _Requirements: 5.3_
  - [ ] 2.3 Callback
    - `CheckpointCallback` mỗi `ckpt_every_sim_s` (đổi ra bước); `EvalCallback` tự viết: mỗi `eval_every_sim_s` chạy `eval_episodes` episode
      `BalanceEnv(nominal=False, disturb=True)` với seed cố định 5000–5007, hành động deterministic; ghi `fall_rate`, `mean_return`
      vào `eval_log.csv`; lưu `best_policy.pt` (qua `from_sb3`) khi tốt hơn theo thứ tự (fall_rate, −mean_return).
    - Log SB3 ra CSV (`configure(folder, ["stdout", "csv"])`) – không bắt buộc tensorboard.
    - _Requirements: 5.4, 5.5_
  - [ ] 2.4 Tiếp tục từ checkpoint
    - `--resume <ckpt.zip>` nạp `PPO.load` (file do chính pipeline tạo – 10.1) và chạy tiếp tới `total_steps`.
    - _Requirements: 5.4_
  - [ ] 2.5 Kết thúc
    - Ghi `runs/ppo_<ts>/best_policy.pt` + `.json` (bước đạt, fall_rate, mean_return, model_id dự kiến) + manifest; in đường dẫn.
    - _Requirements: 5.5_

- [ ] 3. Chạy train thật
  - [ ] 3.1 Chạy thử 200 k bước (≈ 5 phút) kiểm tra pipeline; rồi chạy đủ `total_steps` (chạy nền, `run_in_background`).
    - Theo dõi `eval_log.csv`; nếu fall_rate trên bộ đánh giá không giảm sau 2 M bước so với BC → dừng, báo người dùng
      kèm đồ thị (đổi thưởng/siêu tham số cần duyệt vì thay đổi kết quả đã thống nhất).
    - _Requirements: 5.4, 5.5_

- [ ] 4. Test coverage cho R5-01
  - [ ] 4.1 Ca `arch`: in `model.policy` – actor có đúng 3 lớp Linear (8×32, 32×32, 32×1) + tanh; tổng tham số actor = 1 377.
    - _Requirements: 5.1_
  - [ ] 4.2 Ca `bc_load`: mean PPO = BC sau khi nạp (≤ 1e-6).
    - _Requirements: 5.2_
  - [ ] 4.3 Ca `warmup_freeze`: chạy 20 k bước với warmup = 20 k bước (2 env) → actor không đổi, critic đổi.
    - _Requirements: 5.3_
  - [ ] 4.4 Ca `best_selection`: hàm chọn mô hình tốt nhất với dãy (fall, return) giả → đúng thứ tự ưu tiên.
    - _Requirements: 5.5_
  - [ ] 4.5 Ca `time_based_hparams`: với `NN_DIV` = 5 → gamma 0.9975, n_steps 1024, total_steps 5 000 000; với `NN_DIV` = 1
    (hằng giả) → gamma 0.9995, n_steps 5120, total_steps 25 000 000.
    - _Requirements: 5.4_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/config/ppo_default.json` | Create | Siêu tham số PPO |
| `sim_mujoco/nn/train_ppo.py` | Create | PPO + nạp BC + học trước critic + callback + resume |
| `sim_mujoco/nn/check_ppo.py` | Create | 5 ca kiểm tra nhanh (không train dài) |

## Completion Criteria
- [ ] `check_ppo.py` thoát 0 (5/5 ca).
- [ ] Một lần train đủ `total_steps` hoàn tất; `best_policy.pt` + `eval_log.csv` + manifest tồn tại.
- [ ] Đồ thị/bảng fall_rate và mean_return theo bước được ghi vào Progress Log (so với BC ở bước 0).
- [ ] Thời gian train thực tế ghi vào Progress Log (so mục tiêu 9.5).

## Verification & Evidence
- [ ] Automated verification
  - Command(s): `cd sim_mujoco && python -m nn.check_ppo && python -m nn.train_ppo --bc nn/runs/bc_<ts>/bc_policy.pt --config nn/config/ppo_default.json`
  - Expected proof: `check_ppo` thoát 0; train in `best: step=…, fall_rate=…, mean_return=…`.
- [ ] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/runs/ppo_<ts>/best_policy.pt`, `eval_log.csv`, `manifest.json`
  - Expect: `best_policy.pt` nạp được bằng `policy.load_policy`; manifest có hệ số thưởng C6 và bảng C5.
- [ ] Contract / negative-path verification
  - Check: `--resume` với file không tồn tại; config thiếu khoá `total_sim_s`.
  - Expect: thoát mã ≠ 0 với thông báo rõ, không bắt đầu train.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Cập nhật PPO đầu tiên phá chính sách BC | High | Học trước critic, `log_std` −2, `target_kl` 0.02 |
| Chính sách học "rung" (đổi lệnh nhanh) để thắng thưởng | Medium | Phạt `(u − u_prev)²` hệ số 2.0; đánh giá gyro 1–10 Hz ở R7-01 |
| Train quá 4 h | Medium | Bắt đầu 200 k bước kiểm tra; giảm `total_steps` hoặc báo người dùng |
| Rò bộ nhớ khi tạo FwSim mỗi episode | Low | `close()` giải phóng; theo dõi RAM khi chạy dài |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->
