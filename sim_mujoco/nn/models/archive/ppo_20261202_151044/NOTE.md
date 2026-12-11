# ppo_20261202_151044

2026-12-02T15:47:23+07:00

Lan train sau env_vib (env_vib suy giam: nga 6 -> 44 %, best = buoc 0). Yeu cau nguoi dung 02/12: sai so x 5 cm tinh tren vi tri trung binh; dao dong +-10 cm / +-1.5 do duoc phep (khong phat). env_band.json: lech trung binh EMA 1 s (xm, vm), x xa phat co tran, osc/gap chong rung, bo flip; ppo_finetune_band.json: sigma tham do 0.018 (sigma 0.05 lam phat rung x5 do nhieu), lr 5e-5, target_kl 0.01. Tinh chinh tu ppo_20261130_222921 (dang nap tren xe).

goc: sim_mujoco/nn/models/archive/ppo_20261130_222921/best_policy.pt; env: sim_mujoco/nn/config/env_band.json; thuong: {"alive": 1.0, "theta": 1.0, "omega": 0.05, "x": 0.5, "v": 0.1, "u": 0.05, "du": 2.0, "dw": 0.05, "r_fall": -100.0, "r_min": 0.0, "theta_tol_deg": 1.5, "x_tol_m": 0.1, "tol_scale": 0.0, "flip": 0.0, "osc": 0.3, "gap": 0.5, "x_sat_m": 0.3, "xm": 0.3, "xm_tau_s": 1.0, "xm_sc_m": 0.05, "vm": 0.2, "vm_tau_s": 1.0, "vm_sc_mps": 0.05}; best step 300000: nga 0.0625, return 1661.1438579594208
