## Red Team Review — 2026-11-30
**Findings:** 11 (8 accepted, 3 rejected)
**Severity breakdown:** 0 Critical, 3 High, 8 Medium
**Cách chạy:** 4 góc nhìn (Security Adversary, Failure Mode Analyst, Assumption Destroyer, Scope & Complexity Critic) do
Claude tự thực hiện trong phiên (không tạo subagent – người dùng không yêu cầu). Người dùng chọn "Áp dụng 8 điểm".

| # | Finding | Severity | Disposition | Applied To |
|---|---------|----------|-------------|------------|
| 1 | Không có tích phân sai số x → lệch tĩnh | High | Accept | task-R7-01 (bước 2.1), design.md Open Questions, research.md Risks |
| 2 | gamma / n_steps PPO cố định theo bước | High | Accept | task-R5-01 (1.1, 4.5), requirements.md 5.3–5.4, research.md |
| 3 | Thiếu bảo vệ xe chạy xa ngoài vùng x mạng thấy | High | Accept | requirements.md 2.9, design.md C10/F2/Traceability, task-R2-01 (2.4, 3.9) |
| 4 | Lỡ định nghĩa `SIM_BUILD` trong Keil | Medium | Accept | task-R1-02 Constraints, design.md C10 |
| 5 | Mốc hồi quy PID cũ đi khi người dùng chủ ý sửa PID | Medium | Accept | task-R0-01 (3.3), task-R10-01 (bước 2 của cổng) |
| 6 | DLL tạm `inst_*` tích tụ khi train dài | Medium | Accept | task-R3-02 (2.4, 3.6) |
| 7 | Biên dịch chéo đếm chu kỳ ARM là thừa | Medium | Accept | task-R9-01 Constraints, 1.1, Verification |
| 8 | MicroLIB có thể thiếu `isfinite` | Medium | Accept | task-R1-02 (2.2), design.md C2 |
| 9 | Nạp checkpoint SB3 (pickle) | Medium | Reject | – |
| 10 | Bắt khung TX trong `hal_stub.h` là hạ tầng thừa | Medium | Reject | – |
| 11 | ±u_yaw nhỏ thành ±60 % do bù vùng chết | Medium | Reject | – |

## Finding 1: Không có tích phân sai số vị trí → lệch tĩnh
- **Severity:** High
- **Location:** design.md Contract C1; Task R7-01, section "Implementation Steps"
- **Flaw:** 8 đầu vào không có ∫(x − x_ref); chỉ a(t−1), a(t−2) cho phép mạng học dạng gia số. Lệch lắp MPU (±1° trong bảng C5) và lệch trọng tâm đòi hỏi tác động tích phân để x về đúng điểm đặt.
- **Failure scenario:** Mạng đứng được nhưng dừng cách x_ref 6–10 cm; S3 trượt; người implement tự thêm đầu vào thứ 9 → phá hợp đồng 8x32x32x1 người dùng đã đặt.
- **Evidence:** C1 chỉ có 8 dòng; PID gốc có `POS_KI 0.5`, `BAL_KI 600`.
- **Suggested fix:** Ghi rủi ro; R7-01 phát hiện lệch tĩnh thì dừng và hỏi người dùng (không tự đổi kiến trúc).
- **Disposition:** Accept
- **Rationale:** Rủi ro thật, hệ quả là đổi phạm vi → phải do người dùng quyết; người dùng chọn "báo rồi hỏi lại".

## Finding 2: Siêu tham số PPO tính theo bước, không theo thời gian
- **Severity:** High
- **Location:** Task R5-01, section "1.1 config/ppo_default.json"
- **Flaw:** `gamma 0.997`, `n_steps 1024`, `total_steps 5 M` chỉ hợp với `NN_DIV` = 5; spike có thể chọn 1 ms.
- **Failure scenario:** Spike chọn 1 ms → tầm nhìn 1/(1−0.997) × 1 ms = 0.33 s, ngắn hơn chu kỳ dao động (0.25 s) chút ít và rất ngắn so với vòng vị trí (~5 s) → PPO không học được giữ vị trí; 5 M bước chỉ còn 5 000 s mô phỏng.
- **Evidence:** "gamma 0.997 ... total_steps 5_000_000" (bản trước).
- **Suggested fix:** Cấu hình theo giây (`horizon_s`, `rollout_s`, `total_sim_s`…) và suy ra bước từ `NN_DIV × tick_s`.
- **Disposition:** Accept
- **Rationale:** Rẻ, loại bỏ một lỗi chắc chắn xảy ra nếu spike chọn 1 ms.

## Finding 3: Không có bảo vệ khi xe trôi xa
- **Severity:** High
- **Location:** requirements.md Requirement 2; Task R2-01
- **Flaw:** x quan sát bị kẹp ±1 m; ngoài 1 m mạng không còn thông tin để quay về. Chỉ có trip nghiêng 30° và rpm 110.
- **Failure scenario:** Chính sách lỗi cho xe chạy đều 0.3 m/s (≈ 87 rpm < 110) vẫn thẳng đứng → đâm tường/rơi bàn, không bảo vệ nào kích hoạt.
- **Evidence:** 2.1–2.8 không có điều kiện vị trí.
- **Suggested fix:** `NN_X_TRIP_M` 1.5 m: |x − x_ref| vượt → tắt, `FAULT_NN`.
- **Disposition:** Accept
- **Rationale:** Bộ điều khiển học được cần hàng rào ngoài vùng train; chi phí 3 dòng C.

## Finding 4: `SIM_BUILD` lỡ bật trong Keil
- **Severity:** Medium
- **Location:** Task R1-02, section "Constraints"; design.md C3
- **Flaw:** Nếu ai đó thêm `SIM_BUILD` vào Define của Keil, `g_nn_ext` tồn tại; ghi nó = 1 trong Watch → firmware chờ Python ở mỗi bước NN, động cơ giữ duty cũ.
- **Failure scenario:** Xe giữ duty cuối cho tới khi nghiêng 30°.
- **Evidence:** Chỉ dựa vào việc "Keil không định nghĩa SIM_BUILD".
- **Suggested fix:** `#if defined(SIM_BUILD) && defined(__ARMCC_VERSION)` → `#error`.
- **Disposition:** Accept
- **Rationale:** Một dòng, chặn hẳn ở lúc biên dịch.

## Finding 5: Mốc hồi quy PID không có cách cập nhật hợp lệ
- **Severity:** Medium
- **Location:** Task R0-01 (3.1, 3.2); Task R10-01 (cổng bước 2)
- **Flaw:** `main_baseline.c` chụp một lần; khi người dùng chủ ý chỉnh PID sau này, cổng trượt mãi hoặc agent tự chép đè mốc (che mất thay đổi giới hạn an toàn).
- **Failure scenario:** Agent sau "sửa" cổng bằng cách chụp lại mốc mà không hỏi, kéo theo thay đổi giới hạn an toàn không ai duyệt.
- **Evidence:** Không có quy trình cập nhật mốc.
- **Suggested fix:** `common --rebaseline --user-approved --reason`, có log; cổng in hướng dẫn.
- **Disposition:** Accept
- **Rationale:** Giữ đúng quy tắc "không nới giới hạn mà không hỏi".

## Finding 6: DLL tạm tích tụ khi train dài
- **Severity:** Medium
- **Location:** Task R3-02, section "2.4"
- **Flaw:** Mỗi `FwSim` chép DLL thành `build/inst_<pid>_<n>.dll`; ~1 700 episode × 10 tiến trình. `__del__` chỉ chạy khi GC thu hồi; tiến trình con bị kill để lại file.
- **Failure scenario:** Hàng nghìn file trong `build/`, FreeLibrary thất bại vì tham chiếu còn sống → rò handle, chậm dần.
- **Evidence:** `Firmware.__init__` chép file mới mỗi lần (fw_build.py).
- **Suggested fix:** `del` + `gc.collect()` trước khi tạo FwSim mới; dọn file của PID đã chết; test đếm file.
- **Disposition:** Accept
- **Rationale:** Rẻ và chặn lỗi khó tìm khi train nhiều giờ.

## Finding 7: Biên dịch chéo đếm chu kỳ là thừa
- **Severity:** Medium
- **Location:** Task R9-01, section "1.1"
- **Flaw:** Đếm lệnh ARM bằng zig không cho số chu kỳ thật (pipeline, wait state flash); số tin được là `g_nn_us_max` trên xe.
- **Failure scenario:** Mất 1–2 h làm công cụ cho con số vẫn phải đo lại.
- **Evidence:** "SHOULD: Dùng python -m ziglang cc -target thumb…".
- **Suggested fix:** Mặc định phân tích; biên dịch chéo là tuỳ chọn.
- **Disposition:** Accept
- **Rationale:** YAGNI.

## Finding 8: `isfinite` có thể không có trong MicroLIB
- **Severity:** Medium
- **Location:** Task R1-02, section "2.2"; design.md C2
- **Flaw:** Phụ thuộc macro thư viện chưa kiểm trên cấu hình Keil của người dùng.
- **Failure scenario:** Build Keil lỗi hoặc `isfinite` luôn trả 1 khi bật `-ffast-math`.
- **Evidence:** "Nếu `!isfinite(y)`" (bản trước).
- **Suggested fix:** `(y == y) && (fabsf(y) < 1e30f)`; nhắc kiểm `-ffast-math` tắt.
- **Disposition:** Accept
- **Rationale:** Không tốn gì, bớt một rủi ro build.

## Finding 9: Nạp checkpoint SB3 dùng pickle
- **Severity:** Medium
- **Location:** Task R5-01 (2.4 resume)
- **Flaw:** `PPO.load` giải pickle → thực thi code nếu file bị thay.
- **Failure scenario:** File `.zip` lạ được đặt vào `runs/`.
- **Evidence:** `--resume <ckpt.zip>`.
- **Suggested fix:** Chỉ nạp file trong `runs/`/`models/` do pipeline tạo.
- **Disposition:** Reject
- **Rationale:** Đã có trong 10.1 và task R10-01 (2.2 assert đường dẫn); không cần thêm.

## Finding 10: Bắt khung TX trong stub là hạ tầng thừa
- **Severity:** Medium
- **Location:** Task R8-01 (3.2)
- **Flaw:** Thêm biến vào `hal_stub.h` + `fw_build.py` chỉ để test telemetry.
- **Failure scenario:** Thêm bề mặt bảo trì.
- **Evidence:** `sim_tx_buf[128]`.
- **Suggested fix:** Chỉ grep code sinh ra.
- **Disposition:** Reject
- **Rationale:** Grep không chứng minh khung thật đúng (CRC, độ dài, giải mã bằng protocol.py); ~10 dòng, đáng giá.

## Finding 11: ±u_yaw nhỏ thành ±60 % do bù vùng chết
- **Severity:** Medium
- **Location:** design.md C2; Task R1-02 Risk
- **Flaw:** Khi u ≈ 0, `Motor_Set` biến ±0.6 % thành ±60 % thật → rung.
- **Failure scenario:** Xe rung tại chỗ, Δω dao động.
- **Evidence:** `mag = deadzone + mag * (DUTY_MAX_PCT - deadzone) / DUTY_MAX_PCT`.
- **Suggested fix:** Vùng chết nhỏ cho u_yaw.
- **Disposition:** Reject
- **Rationale:** Chuỗi PID hiện tại có cùng hành vi (2 PID động cơ quanh 0 rpm); đã đo bằng Δω rms và |duty| ở R7-01; thêm vùng chết là thay đổi chưa có bằng chứng cần.
