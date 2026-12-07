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

## ppo_20261202_143429 (2026-12-02T15:10:13+07:00)

- Ghi chu: Chong rung khi giu vi tri (xe that 02/12: chay 1 chieu muot, dung yen rung). Tinh chinh tu ppo_20261130_222921 (dang nap tren xe) voi env_vib.json: vung chiu dung goc +-1.5 do / x +-10 cm (phat x0.2), phat osc/gap/flip, do ro 1-2 do, vung chet dong co 44-61 %, rung gyro x0.7-2.
- goc: sim_mujoco/nn/models/archive/ppo_20261130_222921/best_policy.pt; env: sim_mujoco/nn/config/env_vib.json; thuong: {"alive": 1.0, "theta": 1.0, "omega": 0.05, "x": 5.0, "v": 0.5, "u": 0.05, "du": 2.0, "dw": 0.05, "r_fall": -100.0, "r_min": 0.0, "theta_tol_deg": 1.5, "x_tol_m": 0.1, "tol_scale": 0.2, "flip": 0.1, "osc": 0.3, "gap": 1.0}; best step 0: nga 0.0625, return 1936.9711216431738
- Ban luu: `sim_mujoco/nn/models/archive/ppo_20261202_143429`
- KET QUA: THAT BAI - mo actor (buoc 200k) la nga tang 6 -> 25-50 % (env_vib, 16 episode), cuoi 44 %; best = buoc 0 (= mo hinh
  goc, khong co gi moi de nap). Nguyen nhan: nhieu tham do sigma 0.05 lam duty doi dau ngau nhien (+-60 % PWM) -> phat osc x5.4,
  gap x3.4 o thong so chuan, mang ne bang cach tranh u ~ 0; them nua x = 5 + r_min = 0 lam thuong cham san khi tre xa.
  Rut kinh nghiem cho env_band: sigma 0.018, bo flip, phat co tran.
- final_policy (eval_20261202_151045, S3 tieu chi moi): S1 0/24 nga nhung x RMS 0.48 m (TROI khoi diem dat), gyro 7.9 do/s (goc 4.6);
  S2/S3/S4 TRUOT (S3 lech TB 0.65 m, S4 v ~ 0), S5 nga 0.42. Mang hoc cach troi 1 chieu cho rang ty 1 phia -> KHONG nap.

## ppo_20261202_151044 (2026-12-02T15:47:23+07:00)

- Ghi chu: Lan train sau env_vib (env_vib suy giam: nga 6 -> 44 %, best = buoc 0). Yeu cau nguoi dung 02/12: sai so x 5 cm tinh tren vi tri trung binh; dao dong +-10 cm / +-1.5 do duoc phep (khong phat). env_band.json: lech trung binh EMA 1 s (xm, vm), x xa phat co tran, osc/gap chong rung, bo flip; ppo_finetune_band.json: sigma tham do 0.018 (sigma 0.05 lam phat rung x5 do nhieu), lr 5e-5, target_kl 0.01. Tinh chinh tu ppo_20261130_222921 (dang nap tren xe).
- goc: sim_mujoco/nn/models/archive/ppo_20261130_222921/best_policy.pt; env: sim_mujoco/nn/config/env_band.json; thuong: {"alive": 1.0, "theta": 1.0, "omega": 0.05, "x": 0.5, "v": 0.1, "u": 0.05, "du": 2.0, "dw": 0.05, "r_fall": -100.0, "r_min": 0.0, "theta_tol_deg": 1.5, "x_tol_m": 0.1, "tol_scale": 0.0, "flip": 0.0, "osc": 0.3, "gap": 0.5, "x_sat_m": 0.3, "xm": 0.3, "xm_tau_s": 1.0, "xm_sc_m": 0.05, "vm": 0.2, "vm_tau_s": 1.0, "vm_sc_mps": 0.05}; best step 300000: nga 0.0625, return 1661.1438579594208
- Ban luu: `sim_mujoco/nn/models/archive/ppo_20261202_151044`
- KET QUA: cung suy giam (cham hon env_vib): nga 6 % toi buoc 300k, 19-25 % tu 400k, 44 % cuoi; thuong TB (muc tieu PPO) cung
  giam 1661 -> 1283 -> PPO tinh chinh bat on, khong phai danh doi. best = buoc 300k (~ mo hinh goc).
  final_policy: rang qua khe 11.3 -> 5.9 lan/s (phat rung CO tac dung) nhung nga 7/16 o moi muc vung chet (co lan nga 0.9-2.9 s
  khong nhieu loan), S1 x RMS 0.23 m, S3 dung lech ~0.49 m (quick eval_20261202_154758_2) -> KHONG nap.
- best_policy (buoc 300k, eval_20261202_155358): ~ mo hinh goc (S1 gyro 4.48, S5 nga 0.12, S3 lech TB 0.22 m) -> khong nap.

## Firmware NN_COAST_PCT 4 % (02/12, khong train lai)

- main.c che do NN: |duty| < 4 % -> tha troi (truoc 0.5 % roi nhay len 60 %). Mo hinh van la 0ccb4374.
- Mo phong giu vi tri (do ro 1.5 do + vung chet that 44 %): rung 16.5 -> 9.7 do/s, f 7.4 -> 0.6 Hz, rang qua khe 12.8 -> 4.8 /s.
  Thong so chuan: gan nhu khong doi. eval_20261202_155907: S1 gyro 4.74, S2 |x| 0.115 m (truoc 0.092), S5 nga 0.14 (truoc 0.12).
- check_nn_all: PID giong het tung bit, an toan NN 18/18; truot S3 (co tu truoc) + selftest thieu pyqtgraph (moi truong).

## bc_20261207_141113 (2026-12-07T14:13:33+07:00)

- Ghi chu: 07/12, nguoi dung yeu cau: BC tu PID trong mo phong KHONG do ro hop so (env_nobl.json), khoi luong +-10 %, trong tam +-20 %. Khoi tao cho PPO.
- du lieu: sim_mujoco/nn/runs/teacher_20261207_140326/teacher.npz; R2 val 0.9403; hist_noise 0.1
- Ban luu: `sim_mujoco/nn/models/archive/bc_20261207_141113`

## ppo_20261207_141352 (2026-12-07T17:56:42+07:00)

- Ghi chu: 07/12, nguoi dung yeu cau: train mang moi voi mo phong KHONG do ro hop so (env_nobl.json), khoi luong +-10 %, trong tam +-20 %. PPO tinh chinh tu BC bc_20261207_141113 (giao vien PID cung dieu kien); thuong nhu env_default (x = 5, r_min = 0).
- goc: sim_mujoco/nn/runs/bc_20261207_141113/bc_policy.pt; env: sim_mujoco/nn/config/env_nobl.json; thuong: {"alive": 1.0, "theta": 1.0, "omega": 0.05, "x": 5.0, "v": 0.5, "u": 0.05, "du": 2.0, "dw": 0.05, "r_fall": -100.0, "r_min": 0.0}; best step 5007360: nga 0.0, return 2759.025960909636
- Ban luu: `sim_mujoco/nn/models/archive/ppo_20261207_141352`
- KET QUA khong do ro (eval_20261207_175705, env_nobl): DAT tat ca tru S4 (v 0.096 m/s, can 0.12-0.18). S1 0/24 nga, S2 0.038 m,
  S3 lech TB 1.4 cm, S5 nga 2/50. Mo hinh dang nap 0ccb4374 cung dieu kien (eval_20261207_134346): S2 0.142 m, S3 19.6 cm, S4 0.034, S5 6/50.
- Co do ro (eval_20261207_175942, env_default): S3 1.3 cm, S5 nga 3/50 nhung RUNG: S1_osc bao DAT 6.2 do/s vi chi do 1-10 Hz,
  rung that o ~11 Hz. Do giu vi tri 8 seed (gyro std, do/s; moi / 0ccb4374): ro 0 -> 3.6 / 4.1; 0.4 do -> 5.1 / 4.8;
  0.6 -> 6.0 / 5.0; 0.8 -> 9.2 / 5.3; 1.0 -> 21.9 / 5.3; ro 1.5 + vung chet that 44 % -> 69.7 / 10.3 (|duty| 48 %, rang qua khe 45 lan/s).
  -> KHONG nap khi hop so con ro >= 0.8 do; chi hop khi do ro <= ~0.6 do. Chua promote.
