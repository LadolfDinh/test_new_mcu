# Lich su phien ban mang no-ron

## bc_20261130_214335 (2026-12-02T14:34:06+07:00)

- Ghi chu: Bo sung 02/12 (train 30/11). BC bat chuoc chuoi PID (teacher_20261130_204218), DART hist_noise 0.1. Khoi tao cho PPO ppo_20261130_222921.
- R2 val 0.945
- Ban luu: `sim_mujoco/nn/models/archive/bc_20261130_214335`

## ppo_20261130_222921 (2026-12-02T14:34:06+07:00)

- Ghi chu: Bo sung 02/12 (train 30/11). PPO tinh chinh tu BC, env_default cu (x = 1). Model id 0ccb4374. DANG NAP TREN XE (promote --force 01/12, BOOT_TEST_NN = 1). Xe that 02/12 (nguoi dung): chay 1 chieu muot, giu vi tri / goc 0 thi RUNG (nghi do ro hop so).
- eval_20261130_233539: S1 0/24 nga, S1_osc 4.6 vs PID 13.3 do/s; S2 dat; S3 TRUOT 0.241 m; S4 TRUOT; S5 nga 0.12 (PID 0.46). Chan doan 02/12: o mo phong danh dinh rung it, nhung vung chet dong co < 60 % (bu firmware du) -> rang qua khe 13 lan/s, rung ~7 Hz.
- Ban luu: `sim_mujoco/nn/models/archive/ppo_20261130_222921`

## ppo_20261201_020450 (2026-12-02T14:34:06+07:00)

- Ghi chu: Bo sung 02/12 (train 01/12). Phuong an (c): tinh chinh tu ppo_20261130_222921, thuong x 1 -> 5, r_min = 0. Model id 96d6f906. KHONG promote.
- eval_20261201_032440: S3 TRUOT 0.214 m (chi tot hon chut), S4 TRUOT, S5 nga 0.14; S1_osc 4.5.
- Ban luu: `sim_mujoco/nn/models/archive/ppo_20261201_020450`
