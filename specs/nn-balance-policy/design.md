# Design – nn-balance-policy

## Overview
**Purpose**: Thay chuỗi 4 PID (vị trí → góc → 2 động cơ) của xe hai bánh bằng một MLP 8→32→32→1 chạy trong ngắt TIM6 của
STM32F407, xuất duty PWM chung cho 2 động cơ (thêm PI lệch hướng nhỏ). Mạng được train hoàn toàn trong MuJoCo chạy
**code C thật** của `main.c`, với vật lý đã khớp log xe thật (30/11/2026) và độ rơ hộp số luôn bật.

**Users**: Người làm xe (bật chế độ NN bằng `g_test_mode` = 4 trong Keil Watch, xem trên app PC); người train mạng
(chạy pipeline trong `sim_mujoco/nn/`).

**Impact**: Firmware thêm chế độ `TEST_NN` (4), không đổi hành vi `TEST_BALANCE` khi `g_v_cmd_mps` = 0. Mô phỏng thêm móc
hành động ngoài (chỉ trong bản `SIM_BUILD`). Telemetry mở rộng trường mode lên 3 bit (khung vẫn 51 byte).

### Goals
- Một nguồn sự thật cho quan sát: firmware tính `g_nn_obs[8]`, mô phỏng đọc lại → train = triển khai.
- Pipeline tái lập: thu dữ liệu giáo viên → BC → PPO → xuất header C → kiểm tra khớp → đánh giá so với PID.
- Đạt tiêu chí 7.3 trong mô phỏng trước khi người dùng nạp lên xe.

### Non-Goals
- Lệnh PC đặt v_cmd, nút bật NN trên app (để sau, theo skill `robot-protocol-change`).
- RNN, int8, CMSIS-NN; so sánh nhiều kiến trúc; tăng tốc mô phỏng; điều khiển hướng theo lệnh.
- Nạp/chạy thử trên xe thật (người dùng làm bằng Keil, theo mục Rollout).

## Requirements Traceability

| Requirement | Summary | Components | Interfaces | Flows |
|---|---|---|---|---|
| 1.1–1.5, 1.10 | Chế độ TEST_NN, quan sát, MLP, PI lệch hướng, lịch sử | NN Controller (main.c) | C1, C2, C3, C10 | F2 |
| 1.6 | Tích phân v_cmd vào x_ref | NN Controller | C1, C10 | F2 |
| 1.7, 1.8 | Quan sát + nhãn giáo viên ở TEST_BALANCE, PID không đổi | NN Controller | C1, C2 | F2 |
| 1.9 | Móc hành động ngoài SIM_BUILD | NN Controller, fw_build | C3 | F1 |
| 2.1–2.9 | Bảo vệ | NN Controller | C8, C10 | F2 |
| 3.1–3.9 | Sim Env, ngẫu nhiên hoá, thưởng | Sim Env, FwSim | C5, C6 | F1 |
| 3.10 | DLL biên dịch lại khi đổi trọng số | fw_build | C4 | F3 |
| 4.1–4.5 | BC | BC Trainer | C1, C2, C9 | F3 |
| 5.1–5.5 | PPO | PPO Trainer | C6, C9 | F3 |
| 6.1–6.5 | Xuất + khớp C/torch | Exporter, Parity Checker | C4 | F3 |
| 7.1–7.4 | Đánh giá | Evaluator | C7 | F3 |
| 8.1–8.4 | Telemetry mode 3 bit | Telemetry_Send, PC Monitor | C8 | – |
| 9.1–9.5 | Hiệu năng | NN Controller, Bench | C3 | – |
| 10.1–10.5 | Tái lập, cổng kiểm tra | common.py, Gate | C9 | F3 |

## Architecture

### Existing Architecture Analysis
- Toàn bộ điều khiển trong ngắt TIM6 1 ms (`Control_Tick` → `Mpu6050_Update` → `Control_Step` → `Telemetry_Send`).
  `Control_Step` có `switch (mode)`; thêm `case TEST_NN` là điểm mở rộng tự nhiên.
- `Motor_Set(id, duty)` là lớp phần cứng duy nhất (kẹp `DUTY_MAX_PCT`, bù vùng chết 60 %) → NN đi qua nó, cùng miền
  duty với PID.
- `fw_build.py` ghép khối USER CODE → DLL; `FwSim` mô phỏng MPU6050 (thanh ghi), encoder (xung A/B + EXTI), L298N,
  độ trễ ISR 0.5 ms, độ rơ, khe gạch, nhiễu. Các hằng điều khiển lấy từ `main.c`, vật lý từ `params.py`.
- Ràng buộc: chỉ sửa trong USER CODE; giới hạn an toàn không nới; mô phỏng luôn bật độ rơ; comment C tiếng Việt không dấu.

### Architecture Pattern & Boundary Map

```mermaid
graph TB
    subgraph Firmware_main_c
        Sensors[Mpu6050 Kalman Encoder] --> CtrlStep[Control_Step]
        CtrlStep --> PIDChain[PID chain TEST_BALANCE]
        CtrlStep --> NNObs[NN_ComputeObs]
        NNObs --> NNFwd[NN_Forward MLP C]
        NNFwd --> NNCommit[NN_Commit]
        NNCommit --> Yaw[Yaw PI and split]
        Yaw --> MotorSet[Motor_Set]
        PIDChain --> MotorSet
        Weights[nn_policy_weights h] --> NNFwd
    end
    subgraph Sim_mujoco
        FwBuild[fw_build py] --> DLL[fw_sim dll SIM_BUILD]
        DLL --> FwSim[FwSim sim_fw py]
        FwSim --> Env[BalanceEnv gymnasium]
        Rand[randomize py] --> Env
    end
    subgraph Pipeline_sim_mujoco_nn
        Collect[collect_teacher py] --> BC[train_bc py]
        BC --> PPO[train_ppo py]
        PPO --> Export[export_c py]
        BC --> Export
        Export --> Weights
        Export --> Parity[check_c_parity py]
        Export --> Eval[evaluate py]
        Gate[check_nn_all py] --> Parity
        Gate --> Eval
    end
    Env --> Collect
    Env --> PPO
    FwSim --> Eval
```

**Architecture Integration**:
- Pattern: "firmware là môi trường" – quan sát và hậu xử lý hành động chỉ viết một lần bằng C; Python chỉ cấp `u` (lúc train)
  và đọc kết quả. Lý do: tránh hai bản công thức lệch nhau (đã gặp với `controller.py`).
- Ranh giới: firmware không biết gì về Python ngoài 2 biến `#ifdef SIM_BUILD`; pipeline không chạm `main.c` trừ header
  trọng số sinh tự động.
- Giữ nguyên: `Motor_Set`, `PID_Update`, Kalman, encoder, `FwSim` API (`run`, `log`, `fell`, `push`) cho các script cũ.

### Technology Stack

| Layer | Choice / Version | Role in Feature | Notes |
|---|---|---|---|
| Firmware | C99, ARMCLANG 6 (Keil), CubeMX 6.18 | `TEST_NN`, MLP float32, `tanhf` | Không thư viện mới |
| Sim build | gcc hoặc `python -m ziglang cc` | DLL `-DSIM_BUILD` | Thêm `-I Core/Inc` |
| Physics | mujoco 4.0.1 (có sẵn) | FwSim | Không đổi |
| RL / BC | torch ≥ 2.8 (CPU), gymnasium ≥ 1.0 < 2.0, stable-baselines3 2.9.x, ziglang | BC, PPO, VecEnv | **Mới – cài vào `.venv` trong repo** (người dùng chọn 30/11); `python` trong lệnh của spec = `.venv/Scripts/python` |
| Numerics | numpy (có sẵn), matplotlib (có sẵn) | Dữ liệu, hình đánh giá | |
| PC app | PyQt6 (có sẵn) | Hiển thị mode 4 | Chỉ sửa bảng tên + mặt nạ bit |

## Canonical Contracts & Invariants

| Contract Area | Canonical Decision | Applies To | Must Stay Consistent In |
|---|---|---|---|
| Auth / session | Không áp dụng (không có mạng/người dùng mới) | – | – |
| Transport / entrypoints | Khung `0x01` giữ 51 byte; `status` bit 4–6 = mode, bit 1–2 = fault (C8) | main.c, protocol.py, sim_esp32.py, app.py | R8-01 |
| Data / persistence | Quan sát C1, hành động C2, artifact C9 | main.c, env.py, train_*.py | R1-01, R3-02, R4-01, R5-01 |
| Deletion / retention policy | Không có dữ liệu cá nhân; `runs/` cục bộ, gitignored, người dùng tự xoá | sim_mujoco/nn/runs | R0-01 |
| Generated artifacts / runtime outputs | Header trọng số C4; mô hình triển khai `models/<model_id>.pt` + `.json` | export_c.py, main.c, fw_build.py | R1-02, R3-01, R6-01 |

### C1 – Vector quan sát `g_nn_obs[8]` (`NN_OBS_VER` = 1)
Float32, mỗi phần tử kẹp ±`NN_OBS_CLIP` (5.0) sau chuẩn hoá. Tính trong `NN_ComputeObs()` sau bước 1/1b của
`Control_Step` (rpm, x, v đã cập nhật) và sau tích phân v_cmd (1.6).

| idx | Tên | Công thức (đơn vị firmware) | Hằng chuẩn hoá |
|---|---|---|---|
| 0 | θ | `(g_angle_deg − g_bal_setpoint_deg) / NN_SC_ANGLE_DEG` | 10.0 ° |
| 1 | dθ/dt | `g_gyro_dps / NN_SC_GYRO_DPS` | 200.0 °/s |
| 2 | v | `g_v_mps / NN_SC_V_MPS` | 0.5 m/s |
| 3 | x | `clamp(g_x_m − g_x_ref_m, ±NN_X_CLAMP_M) / NN_X_CLAMP_M` | 1.0 m |
| 4 | Δω | `(g_rpm1 − g_rpm2) / NN_SC_DW_RPM` | 50.0 rpm |
| 5 | v_cmd | `v_cmd_eff / NN_SC_V_MPS` | 0.5 m/s |
| 6 | a(t−1) | `s_nn_a1` (lệnh đã áp ở bước NN trước, −1..1) | 1 |
| 7 | a(t−2) | `s_nn_a2` | 1 |

- `v_cmd_eff = clamp(g_v_cmd_mps, ±NN_V_CMD_MAX_MPS)`; bằng 0 nếu `g_x_ref_m` đã ở ±`POS_REF_MAX_M` cùng chiều.
- Tích phân `g_x_ref_m += v_cmd_eff × CTRL_TS` mỗi ngắt khi armed ở `TEST_BALANCE`/`TEST_NN`, sau đó kẹp ±`POS_REF_MAX_M`.
- Đổi bất kỳ dòng nào của bảng → tăng `NN_OBS_VER` → header cũ bị `#error` → phải train lại.

### C2 – Hành động
- `y = NN_Forward(g_nn_obs)` (MLP C3-arch); nếu không hữu hạn (`!((y == y) && (fabsf(y) < 1e30f))`) → lỗi `FAULT_NN` (2.4).
- `u = clamp(y, −1, 1)`; `NN_Commit(u)`: `s_nn_a2 = s_nn_a1; s_nn_a1 = u; g_nn_u = u; s_nn_duty = u × DUTY_MAX_PCT`.
- Mỗi ngắt (kể cả không phải bước NN): `u_yaw = PID_Update(&g_pid_yaw, −(g_rpm1 − g_rpm2), 0, CTRL_TS)` kẹp
  ±`NN_YAW_DUTY_MAX`; `d1 = s_nn_duty + u_yaw`, `d2 = s_nn_duty − u_yaw` → `Motor_Set` (tự kẹp ±`DUTY_MAX_PCT`).
- Ở `TEST_BALANCE`, nhãn giáo viên `g_nn_teacher_u = clamp(0.5 (g_duty1 + g_duty2) / DUTY_MAX_PCT, −1, 1)` lấy sau
  `Motor_Set`, rồi `s_nn_a2 = s_nn_a1; s_nn_a1 = g_nn_teacher_u` (cùng nhịp `NN_DIV`).
- Kiến trúc MLP: `h1 = tanh(W1·obs + b1)` (32), `h2 = tanh(W2·h1 + b2)` (32), `y = W3·h2 + b3` (1). Python: module
  `PolicyMLP` với khoá `l1.weight [32,8]`, `l1.bias`, `l2.weight [32,32]`, `l2.bias`, `out.weight [1,32]`, `out.bias [1]`.
  SB3: `mlp_extractor.policy_net[0]` → `l1`, `[2]` → `l2`, `action_net` → `out`.

### C3 – Nhịp, thứ tự và móc mô phỏng
- `s_nn_div` đếm 0..`NN_DIV`−1 mỗi ngắt khi armed; bước NN khi `s_nn_div == 0`; đặt 0 khi đổi armed/mode (ngắt armed
  đầu tiên luôn là bước NN). `NN_DIV` = **5** (chốt bởi spike R4-00 ngày 30/11: BC@5 ms đứng 8/8, R² 0.991). <!-- Updated: Validation Session 2 (spike R4-00) -->
- Thứ tự trong ngắt (TEST_NN): cảm biến (1, 1b) → v_cmd/x_ref → bảo vệ (2) → reset khi đổi trạng thái (3) → [bước NN:
  `NN_ComputeObs` → `NN_Forward` (đo `g_nn_us`) → `NN_Commit`] → PI lệch hướng → `Motor_Set`.
- `#ifdef SIM_BUILD` và `g_nn_ext` = 1: ở bước NN, sau `NN_ComputeObs` đặt `g_nn_wait` = 1 và **thoát `Control_Step`
  trước `Motor_Set`**. Máy chủ gọi `sim_nn_apply(u)` → hàm firmware `NN_SimApply(u)` (trong `#ifdef SIM_BUILD` của
  `main.c`) = `NN_Commit(clamp(u))` (kể cả kiểm NaN) + PI lệch hướng + `Motor_Set` + `g_nn_wait = 0`. Wrapper trong
  `fw_build.py` chỉ chuyển tiếp. Mỗi ngắt gọi `Motor_Set` đúng 1 lần.
- `sim_nn_forward(const float *obs)` trả `NN_Forward(obs)` (dùng cho kiểm tra khớp 6.3).
- `#ifdef SIM_BUILD` và `g_nn_ext` = 1: bỏ qua chặn `NN_MODEL_VALID` (Python cấp hành động, không dùng trọng số C) → train
  được khi header còn là bản giữ chỗ. Bản Keil luôn chặn.

### C4 – Header trọng số `testNewBrain/Core/Inc/nn_policy_weights.h`
```c
/* TU SINH boi sim_mujoco/nn/export_c.py - KHONG SUA TAY */
#ifndef NN_POLICY_WEIGHTS_H
#define NN_POLICY_WEIGHTS_H
#define NN_MODEL_VALID      1U                       /* 0 = header giu cho, khong cho chay TEST_NN */
#define NN_MODEL_ID         "ppo_20261201_153000_ab12cd34"
#define NN_TRAINED_OBS_VER  1U
#define NN_TRAINED_DIV      5U
#define NN_IN  8
#define NN_H1  32
#define NN_H2  32
static const float NN_W1[NN_H1][NN_IN] = { ... };   /* = l1.weight (hang = noron ra) */
static const float NN_B1[NN_H1] = { ... };
static const float NN_W2[NN_H2][NN_H1] = { ... };
static const float NN_B2[NN_H2] = { ... };
static const float NN_W3[NN_H2] = { ... };          /* = out.weight[0] */
static const float NN_B3[1] = { ... };
#endif
```
- Số in bằng `'%.9e' + 'f'` (float32 khứ hồi chính xác). Include trong khối `USER CODE BEGIN Includes`.
- `main.c` kiểm lúc biên dịch: `#if (NN_TRAINED_OBS_VER != NN_OBS_VER) || (NN_TRAINED_DIV != NN_DIV)` → `#error`.
- Header giữ chỗ (commit sẵn): `NN_MODEL_VALID 0U`, `NN_MODEL_ID "placeholder"`, ver/div = giá trị hiện tại, trọng số 0.

### C5 – Bảng ngẫu nhiên hoá (mỗi `reset()`, phân bố đều)
Danh định = `params.py` (bộ khớp 30/11). "×" = nhân với giá trị danh định.

| Thông số | Khoảng | Thông số | Khoảng |
|---|---|---|---|
| `BODY_MASS` | × [0.9, 1.1] | `V_BATT` | [11.4, 12.6] V |
| `COM_HEIGHT` | × [0.9, 1.1] | `BACKLASH_DEG` | [0.8, 1.5] ° (không bao giờ 0) |
| `BODY_IYY` | × [0.9, 1.3] | `ROLL_FRICTION` | × [0.5, 1.5] |
| `MOTOR_R` | × [0.9, 1.1] | `TORQUE_NOISE_NM` | × [0.5, 1.5] |
| `MOTOR_L` | × [0.8, 1.2] | `VIB_GYRO_NOISE_DPS`, `VIB_ACC_NOISE_G` | × [0.7, 1.3] |
| `MOTOR_KE` | × [0.95, 1.05] | `GYRO_BIAS_DPS` | [−3, 3] °/s |
| `GEAR_FRICTION` | × [0.7, 1.3] | `MOUNT_ERR_DEG` | −0.43 + [−1, 1] ° |
| `ROTOR_INERTIA_OUT` | × [0.8, 1.2] | `SEAM_OFFSET_M` | [0, 0.3] m |
| `WHEEL_TORQUE_SCALE_L`, `_R` | [0.9, 1.1] mỗi bánh | `ISR_DELAY_STEPS` | {1, 2} |
| `theta0_deg` | [−3, 3] ° | | |

Nhiễu loạn khi train (seed episode): đẩy thân xe theo Poisson 0.2 lần/s, lực ±[0.3, 1.5] N trong [0.05, 0.2] s (xung
≤ 0.3 N·s – spike: PID ngã khi ≥ 0.25 N·s, 0.6 N·s cũ vượt giới hạn vật lý; người dùng duyệt 30/11 <!-- Updated: Validation Session 2 (spike R4-00) -->); xác suất
0.5 một bước `g_x_ref_m` += [−0.3, 0.3] m tại t ∈ [2, 8] s; xác suất 0.3 lịch `g_v_cmd_mps` = [−0.2, 0.2] m/s trong
[2, 5] s rồi về 0. Episode train 15 s (3 000 bước NN ở 5 ms).

### C6 – Thưởng (mỗi bước NN)
`θ` = góc thật (MuJoCo, °), `ω` = tốc độ góc thật (°/s); `x, x_ref, v, v_cmd_eff, Δω` = biến firmware; `u, u_prev` = lệnh NN.
```
r = 1.0
    - 1.00 * (θ/10)^2
    - 0.05 * (ω/200)^2
    - 5.00 * clip(x - x_ref, -1, 1)^2      (1.00 toi 30/11; 5.00 tu 01/12 - phuong an (c), nguoi dung duyet)
    - 0.50 * ((v - v_cmd_eff)/0.5)^2
    - 0.05 * u^2
    - 2.00 * (u - u_prev)^2
    - 0.05 * (Δω/50)^2
r = max(r, R_MIN)                      (R_MIN = 0 tu 01/12: khong de thuong moi buoc am -> nga som khong "loi" hon dung lau)
kết thúc (ngã / firmware tắt): r += R_FALL = -100, terminated = True
hết 15 s: truncated = True
```
Hệ số nằm trong `sim_mujoco/nn/config/env_default.json` và được chép vào manifest. <!-- Updated: 01/12 he so x 1 -> 5 (S3 bam x_ref ~1 cm/s); v giu 0.5 vi thanh phan v phat moi chuyen dong khi v_cmd = 0, can xe di toi x_ref -->

### C7 – Bộ kịch bản đánh giá
Danh định = `params.py`, hệ số bánh = 1, `ISR_DELAY_STEPS` = 1. NN chạy `TEST_NN` với **MLP C** (`g_nn_ext` = 0, đúng
đường triển khai); PID chạy `TEST_BALANCE`; cùng seed.

| Kịch bản | Thiết lập | Thời gian | Đo |
|---|---|---|---|
| S1 đứng yên | θ0 ∈ {−3, 0, 3}°, seed 0–7 (24 lần) | 30 s | ngã, std góc, gyro rms 1–10 Hz, \|duty\|, Δω rms |
| S2 đẩy | +1.5 N 0.1 s tại 5 s, −1.5 N 0.1 s tại 15 s (0.15 N·s mỗi lần, như `run_sim.py`; Validation 2), seed 0–7 | 25 s | ngã, \|x\| tại 10 s và 20 s |
| S3 bước x | `g_x_ref_m` 0 → 0.3 m tại 3 s, seed 0–7 | 12 s | \|x − x_ref\| khi t ≥ 9 s |
| S4 v_cmd | `g_v_cmd_mps` 0.15 m/s trong 3–7 s, seed 0–7 | 15 s | v̄ trong 4–7 s |
| S5 ngẫu nhiên | bảng C5 + nhiễu loạn train, seed 1000–1049 | 20 s | tỉ lệ ngã |

### C8 – Mã chế độ, lỗi, bit trạng thái
- `TEST_NN` = 4U; `FAULT_NN` = 3U.
- `status` = bit0 armed | bit1–2 fault | bit3 auto_arm | **bit4–6 mode** | bit7 = 0.
- PC: `mode = (s >> 4) & 0x07`; `MODE_NAMES[4] = "NN"`; `FAULT_NAMES[3] = "NN"`.

### C9 – Artifact và đường dẫn
- Code: `sim_mujoco/nn/` (`common.py`, `policy.py`, `randomize.py`, `env.py`, `collect_teacher.py`, `train_bc.py`, `train_ppo.py`,
  `export_c.py`, `check_c_parity.py`, `check_firmware_nn.py`, `check_pid_regression.py`, `check_env.py`, `check_ppo.py`,
  `check_telemetry.py`, `evaluate.py`, `bench.py`, `check_nn_all.py`, `spike_bc.py`, `config/*.json`, `requirements.txt`).
- Lần chạy: `sim_mujoco/nn/runs/<run_id>/` (**gitignored**): `manifest.json`, `config.json`, `teacher_*.npz`,
  `bc_policy.pt`, `ppo/ckpt_*.zip`, `best_policy.pt`, `eval/report.json`, `eval/*.png`.
- `run_id` = `<loai>_<YYYYmmdd_HHMMSS>` (loai ∈ teacher, bc, ppo, eval); `model_id` = `<run_id>_<sha256(state_dict)[:8]>`.
- Mô hình đã triển khai (commit): `sim_mujoco/nn/models/<model_id>.pt` (state_dict khoá C2) + `<model_id>.json` (manifest).
- Mốc hồi quy (commit): `sim_mujoco/nn/baseline/main_baseline.c` (bản `main.c` trước thay đổi),
  `sim_mujoco/nn/baseline/safety_defines.json`.

### C10 – Hằng và biến firmware mới
- Khối PD: `TEST_NN 4U`, `FAULT_NN 3U`, `NN_DIV 5U`, `NN_OBS_VER 1U`, `NN_OBS_CLIP 5.0f`, `NN_SC_ANGLE_DEG 10.0f`,
  `NN_SC_GYRO_DPS 200.0f`, `NN_SC_V_MPS 0.5f`, `NN_X_CLAMP_M 1.0f`, `NN_SC_DW_RPM 50.0f`, `NN_V_CMD_MAX_MPS 0.20f`,
  `NN_YAW_KP 1.0f`, `NN_YAW_KI 10.0f`, `NN_YAW_DUTY_MAX 15.0f`, `NN_RPM_TRIP 110.0f`, `NN_TRIP_MS 200U`,
  `NN_X_TRIP_M 1.5f` (red team #3: xe chạy xa quá vùng mạng nhìn thấy).
- Khối PV: `volatile float g_v_cmd_mps`, `volatile float g_nn_obs[8]`, `volatile float g_nn_u`, `volatile float g_nn_teacher_u`,
  `volatile uint32_t g_nn_us, g_nn_us_max`, `PID_t g_pid_yaw`; `#ifdef SIM_BUILD`: `volatile uint8_t g_nn_ext, g_nn_wait`.
- Static: `s_nn_a1`, `s_nn_a2`, `s_nn_duty`, `s_nn_div`, `s_nn_trip_ms`.
- Chặn nhầm cấu hình (red team #4): `#if defined(SIM_BUILD) && defined(__ARMCC_VERSION)` → `#error "SIM_BUILD chi dung cho mo phong"`.

## System Flows

### F1 – Một bước môi trường khi train (`g_nn_ext` = 1)
```mermaid
sequenceDiagram
    participant PPO as SB3 PPO
    participant Env as BalanceEnv
    participant Sim as FwSim
    participant FW as main c DLL
    PPO->>Env: step u
    Env->>FW: sim_nn_apply u
    FW->>FW: NN_Commit yaw PI Motor_Set
    Env->>Sim: finish_tick read PWM
    loop moi 0.5 ms cho toi buoc NN ke
        Sim->>Sim: mj_step encoder MPU
        Sim->>FW: sim_tim6_irq moi 1 ms
        FW->>FW: Control_Step khong phai buoc NN thi yaw PI Motor_Set
    end
    FW-->>Sim: buoc NN g_nn_wait 1
    Sim-->>Env: nn_pending
    Env->>FW: doc g_nn_obs g_armed
    Env-->>PPO: obs reward terminated truncated
```
- Không phải bước NN: ngắt chạy đủ (PI lệch hướng + `Motor_Set` với `s_nn_duty` giữ nguyên).
- `reset()` tạo `FwSim` mới (0.2–0.4 s), giữ xe tới khi Auto-Arm, chạy tới bước NN đầu tiên rồi trả `obs`.

### F2 – Trạng thái firmware ở TEST_NN
```mermaid
stateDiagram-v2
    Disarmed --> Armed: Auto_Arm hoac K1 va Can_Arm ok va NN_MODEL_VALID
    Armed --> Disarmed: nga hon 30 do FAULT_FALL
    Armed --> Disarmed: mat MPU FAULT_MPU
    Armed --> Disarmed: rpm qua NN_RPM_TRIP 200 ms FAULT_NN
    Armed --> Disarmed: dau ra NaN FAULT_NN
    Armed --> Disarmed: lech x qua 1.5 m FAULT_NN
    Armed --> Disarmed: nhan K1
    Disarmed --> Disarmed: Can_Arm sai hoac model placeholder
```
Khi vào Armed: reset `s_nn_a1/a2`, `s_nn_div`, `g_pid_yaw`, `s_nn_trip_ms` (cùng chỗ `PID_Reset` hiện có).

### F3 – Pipeline
```mermaid
graph LR
    Spike[Spike R4-00 chon NN_DIV] --> FW[Firmware TEST_NN]
    FW --> Env[BalanceEnv]
    Env --> Teacher[collect_teacher TEST_BALANCE]
    Teacher --> BC[train_bc]
    BC --> PPO[train_ppo]
    PPO --> Exp[export_c header]
    Exp --> Par[check_c_parity]
    Par --> Ev[evaluate S1 to S5]
    Ev --> Gate[check_nn_all]
    Gate --> Keil[Nguoi dung build Keil va nap]
```

## Components and Interfaces

| Component | Domain/Layer | Intent | Req Coverage | Key Dependencies | Contracts |
|---|---|---|---|---|---|
| NN Controller | Firmware | Quan sát, MLP, PI lệch hướng, bảo vệ | 1, 2, 9.1–9.3 | `Motor_Set`, `PID_Update` (P0) | State |
| Telemetry status | Firmware + PC | Mode 3 bit, FAULT_NN | 8 | protocol.py (P0) | API |
| fw_build / FwSim hooks | Sim | Include header, SIM_BUILD, tách bước, bất đối xứng | 1.9, 3.1, 3.3, 3.10 | mujoco, compiler (P0) | Service |
| BalanceEnv + randomize | Sim | gymnasium env | 3 | FwSim (P0), gymnasium (P0) | Service |
| BC Trainer | Pipeline | Dữ liệu giáo viên + BC | 4 | BalanceEnv (P0), torch (P0) | Batch |
| PPO Trainer | Pipeline | PPO từ BC | 5 | SB3 (P0), BalanceEnv (P0) | Batch |
| Exporter + Parity | Pipeline | Header C + khớp | 6 | DLL (P0) | Batch |
| Evaluator | Pipeline | S1–S5 NN vs PID | 7 | FwSim (P0) | Batch |
| Bench | Pipeline | Thông lượng + ước lượng chu kỳ | 9 | FwSim (P1) | Batch |
| common + Gate | Pipeline | Manifest, cổng tổng hợp | 10 | tất cả (P1) | Batch |

### NN Controller (main.c)
| Field | Detail |
|---|---|
| Intent | Chạy MLP thay chuỗi PID ở `TEST_NN`, giữ PID nguyên vẹn ở `TEST_BALANCE` |
| Requirements | 1.1–1.10, 2.1–2.8, 9.1–9.3 |

**Responsibilities & Constraints**
- Hàm mới trong khối USER CODE 0: `NN_ComputeObs(float v_cmd_eff)`, `NN_Forward(const float *obs)`, `NN_Commit(float u)`
  (trả 0 nếu NaN), `NN_YawSplit(float *d1, float *d2)`, `NN_SimApply(float u)` (chỉ trong `#ifdef SIM_BUILD`);
  sửa `Control_Step`, `Can_Arm`, `Telemetry_Send`.
- `Can_Arm()`: `TEST_BALANCE` và `TEST_NN` cùng kiểm MPU + góc; `TEST_NN` thêm `NN_MODEL_VALID != 0`.
- Bảo vệ bước 2 của `Control_Step` áp cho cả `TEST_BALANCE` và `TEST_NN`; trip rpm chỉ ở `TEST_NN`.
- Không thêm I/O, không đổi CubeMX/.ioc. Comment tiếng Việt không dấu.

**Contracts**: State [x]
- State model: C1–C3, C10; reset theo F2. Concurrency: chỉ chạy trong ngắt TIM6 (không tranh chấp); biến Watch `volatile`.

**Implementation Notes**
- Integration: chèn `case TEST_NN` + nhánh `d1/d2` trước `Motor_Set` chung; telemetry dùng `g_test_mode & 0x07`.
- Validation: `check_firmware_nn.py` (mô phỏng) + build Keil của người dùng.
- Risks: bù vùng chết làm ±u_yaw nhỏ thành ±60 % thật khi u ≈ 0 → giới hạn `NN_YAW_DUTY_MAX`, đo Δω rms.

### fw_build / FwSim hooks
| Field | Detail |
|---|---|
| Intent | Cho mô phỏng biên dịch header trọng số, móc hành động ngoài, bất đối xứng bánh |
| Requirements | 1.9, 3.1, 3.3, 3.10 |

**Contracts**: Service [x]
```python
# fw_build.py
def build(main_c=None, main_h=None, quiet=False, target=None, tag: str = "", inc_dir: str | None = None) -> str: ...
#   tag != "" -> thu vien rieng build/fw_sim_<tag>.dll (de dung ban baseline song song)
#   inc_dir    -> -I inc_dir truoc Core/Inc (header trong so cho test/danh gia); bat buoc kem tag
#   them khoi 'Includes', -DSIM_BUILD, -I testNewBrain/Core/Inc; ma bam gom Core/Inc/nn_*.h
# DLL xuat them: void sim_nn_apply(float u); float sim_nn_forward(const float *obs)

# sim_fw.py
class FwSim:
    def __init__(self, overrides=None, seed=0, theta0_deg=3.0, mode=3, test_rpm=40.0,
                 main_c=None, main_h=None, nn_ext: bool = False, lib_tag: str = "", inc_dir: str | None = None): ...
    nn_pending: bool                     # True khi firmware dung o buoc NN cho sim_nn_apply
    def apply_nn(self, u: float) -> None # goi sim_nn_apply roi hoan tat ngat (doc PWM, log)
    def step_to_nn(self, t_max_s: float) -> bool  # chay toi khi nn_pending; False neu het gio/nga
    def nn_obs(self) -> "np.ndarray"    # copy g_nn_obs[8] (float32)
```
- Overrides mới: `WHEEL_TORQUE_SCALE_L`, `WHEEL_TORQUE_SCALE_R` (mặc định 1.0) nhân vào mômen động cơ từng bánh.
- `fell` xét cả mode 4. Hành vi cũ không đổi khi `nn_ext=False` (các script `run_sim.py`, `fit_real.py` chạy như trước).

### BalanceEnv (`sim_mujoco/nn/env.py`)
**Contracts**: Service [x]
```python
class BalanceEnv(gymnasium.Env):
    observation_space = Box(-5.0, 5.0, (8,), float32)
    action_space = Box(-1.0, 1.0, (1,), float32)
    def __init__(self, cfg: EnvConfig, mode: Literal["nn", "teacher"] = "nn", nominal: bool = False): ...
    def reset(self, *, seed: int | None = None, options: dict | None = None) -> tuple[np.ndarray, dict]: ...
    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict]: ...
    # info: theta_true_deg, x_err_m, v_mps, dw_rpm, u, fault, params (chi o reset), teacher_u (mode teacher)
```
- `mode="teacher"`: chạy `TEST_BALANCE`, bỏ qua `action`, trả `info["teacher_u"]` (dùng cho thu dữ liệu BC và PID baseline).
- Preconditions: DLL biên dịch được; `NN_DIV` đọc từ `main.c`. Invariant: `BACKLASH_DEG > 0`.

### Batch jobs (pipeline)
| Job | Trigger | Input | Output | Idempotency |
|---|---|---|---|---|
| `collect_teacher.py --episodes 200 --seed S` | tay | config | `runs/teacher_*/teacher.npz` (obs[N,8], u[N], episode_id[N]) | seed cố định → giống hệt |
| `train_bc.py --data …` | tay | npz | `runs/bc_*/bc_policy.pt`, R², số đứng 20 s | deterministic CPU |
| `train_ppo.py --bc … --config …` | tay | bc_policy.pt, json | `runs/ppo_*/best_policy.pt`, ckpt | resume từ ckpt |
| `export_c.py --policy … [--promote]` | tay | .pt | header C4; `--promote` chép vào `models/` | ghi đè header |
| `check_c_parity.py` | tay/gate | header + .pt | mã thoát | thuần |
| `evaluate.py --policy …` | tay/gate | header | `runs/eval_*/report.json`, png, mã thoát | seed cố định |
| `check_nn_all.py` | trước khi nạp | tất cả | mã thoát | thuần |

## Data Models
- `teacher.npz`: `obs float32[N,8]`, `u float32[N]`, `episode int32[N]`, `t float32[N]`; kèm `manifest.json`.
- `*.pt`: `state_dict` khoá C2 (`torch.save`), nạp bằng `torch.load(weights_only=True)`.
- `manifest.json`: `{run_id, kind, created_at, git_commit, git_dirty, sha256: {main_c, params_py, nn_header}, seed,
  versions: {python, torch, sb3, gymnasium, mujoco, numpy}, nn_div, nn_obs_ver, randomization: C5, reward: C6, config}`.
- `report.json`: `{model_id, scenarios: {S1..S5: {nn: metrics, pid: metrics}}, criteria: [{id, pass, value, threshold}], pass}`.

## Error Handling
- Firmware: NaN → `FAULT_NN`; rpm quá ngưỡng → `FAULT_NN`; nghiêng/mất MPU như cũ; mô hình giữ chỗ → không arm; sai
  phiên bản quan sát/nhịp → `#error` lúc build.
- Pipeline: thiếu thư viện → thông báo `pip install -r sim_mujoco/nn/requirements.txt` rồi thoát 2; DLL không biên dịch
  được → in lỗi biên dịch (không lùi về `controller.py`); exporter sai kích thước/NaN → không ghi header, thoát 1;
  evaluator trượt tiêu chí → thoát 1 + danh sách.
- Env: firmware không arm sau 5 s mô phỏng → `RuntimeError` có `params` của episode (để tái hiện).

## Testing Strategy
Theo kiểu sẵn có của dự án: script `check_*.py` trả mã thoát (không thêm pytest).
- **Đơn vị (mô phỏng)**: `check_firmware_nn.py` – công thức C1 so với biến firmware, nhịp `NN_DIV`, dịch lịch sử, reset khi
  arm, dấu PI lệch hướng, tích phân + kẹp v_cmd, 2.1–2.5 (ép điều kiện: nghiêng, nhấc bánh chạy u=1 để trip rpm,
  `sim_nn_apply(NaN)`, header giữ chỗ).
- **Tích hợp**: `check_env.py` (gymnasium `check_env`, tất định theo seed, SubprocVecEnv 8 env); `check_c_parity.py` (6.3, 6.4);
  `check_pid_regression.py` (1.8: DLL `main_baseline.c` vs DLL hiện tại, `TEST_BALANCE`, 3 seed, so từng bit `g_duty1/2`).
- **Hệ thống**: `evaluate.py` (S1–S5); `pc_monitor/selftest.py` (8.4); `check_nn_all.py` (10.4).
- **Hiệu năng**: `bench.py` (9.4, ước lượng 9.1); người dùng đo 9.1/9.2 trên xe.

## Security Considerations
- Không mạng, không xác thực mới. Mô hình chỉ nạp từ repo (`weights_only=True`); file `.zip` SB3 chỉ do pipeline tạo
  (pickle không tin cậy → không nạp file tải về).
- Manifest không chứa nội dung `secrets.h`, tên người dùng hay đường dẫn chứa tên máy ngoài repo (ghi đường dẫn tương đối).
- An toàn vật lý là rủi ro chính: bảo vệ R2 + giữ nguyên giới hạn + quy trình Rollout.

## Performance & Scalability
- MLP: ≈ 1 312 MAC + 64 `tanhf` ≲ 15 k chu kỳ ≈ 90 µs (ước lượng) → mục tiêu ≤ 150 µs; chạy mỗi `NN_DIV` ms.
- Mô phỏng: đo ở spike 5.5 s mô phỏng/s với 10 tiến trình (0.6/tiến trình, gồm khởi tạo mỗi episode; máy 12 luồng) →
  PPO 25 000 s mô phỏng ≈ 76 phút + chi phí PPO; thu dữ liệu BC 200 × 20 s ≈ 12 phút. Người dùng chấp nhận (Validation 2).
- Nếu < 5 s mô phỏng/s (9.4): báo người dùng; tối ưu `_mpu_sample` cần duyệt riêng (ngoài phạm vi Hold).

## Rollout trên xe thật (người dùng thực hiện) & Rollback
1. **Pha 0 – hồi quy**: build Keil với header giữ chỗ; xe chạy `TEST_BALANCE` như trước (log 60 s, so `fit_real.py`
   features với log cũ); đặt `g_test_mode` = 4 → xe **không** arm (mô hình giữ chỗ).
2. **Pha 1 – bàn thử**: nạp mô hình đã qua `check_nn_all.py`; giữ xe thẳng trên tay, `g_test_mode` = 4; nghiêng nhẹ tới →
   bánh phải chạy tới; đọc `g_nn_us_max` ≤ 150 µs, `g_isr_us_max` ≤ 900 µs, `g_overrun_cnt` = 0.
3. **Pha 2 – sàn, có tay đỡ**: các lần 10 s, sẵn sàng nhấn K1; ghi log bằng `pc_monitor`.
4. **Pha 3 – tự đứng 60 s**, bước x_ref 0.3 m (lệnh 0x14); so với S1/S3 mô phỏng.
- **Rollback**: `g_test_mode` = 3 trong Watch (PID không đổi) hoặc nạp lại bản trước; xoá NN = nạp header giữ chỗ.
- Nếu xe thật dao động/khác mô phỏng: ghi log → `fit_real.py` khớp lại `params.py` → train lại (vòng lặp sim-to-real).

## Open Questions / Risks
- `NN_DIV` cuối cùng (spike R4-00). Hệ số PI lệch hướng chỉnh trong R1-02 bằng mô phỏng.
- Lệch tĩnh vị trí (red team #1): mạng 8 đầu vào không có tích phân sai số x; chỉ a(t−1), a(t−2) cho phép dạng "gia số".
  (30/11) BC thuần dùng đúng dạng "gia số" đó (a1 + a2 = 0.96) và trở nên quá nhạy cho PPO → BC train với nhiễu σ 0.1 trên
  a(t−1), a(t−2) (`--hist-noise 0.1`, người dùng duyệt); PPO: `log_std_init` −3, `reward_scale` 0.01 (chỉ phía bộ học),
  lr 1e-4 → 1e-5, đánh giá 16 episode – xem research.md và task R5-01. <!-- Updated: chay thu R5-01 30/11 -->
  Với lệch lắp MPU ±1° có thể còn sai số x cố định. Quy trình đã chốt (Validation 1): R7-01 phát hiện → dừng, hỏi người dùng
  (thêm đầu vào ∫x – đổi phạm vi; bù góc đặt; hoặc tăng hệ số thưởng x).
- Ngưỡng 7.3 S2–S4 có thể phải điều chỉnh sau khi đo PID baseline (ghi lại lý do trong task R7-01 nếu đổi, cần người dùng duyệt).
- Mô phỏng chưa tái tạo hiện tượng "dính" của xe thật (README) → khoảng cách sim–thật còn lại phải xử lý ở Rollout.
