# Task R8-01 (P): Telemetry – trường mode 3 bit, `FAULT_NN`, hiển thị trên app PC

**Requirement:** R8 — Telemetry hiển thị chế độ NN
**Status:** done
**Priority:** P2
**Estimated Effort:** 1.5h
**Dependencies:** tasks/task-R2-01-firmware-nn-safety-guards.md
**Spec:** specs/nn-balance-policy/

## Objective
Cho app PC biết xe đang chạy chế độ NN (mode 4) và lỗi NN (fault 3) mà không đổi độ dài khung `0x01` (51 byte).

## Constraints
- **MUST**: Làm theo skill `robot-protocol-change` (sửa đồng thời `main.c`, `protocol.py`, `sim_esp32.py`, `app.py`; ESP32 không cần nạp lại).
- **MUST**: Contract C8: `status` bit 4–6 = mode, bit 7 = 0, bit 1–2 = fault; khung 51 byte, `<IffffhhBB5f>` không đổi.
- **MUST NOT**: Đổi `TELEM_DIV`, `CTRL_TS` của `protocol.py` hay thứ tự trường.

## Implementation Steps

- [x] 1. Firmware
  - [x] 1.1 `Telemetry_Send`: `(uint8_t)(g_test_mode & 0x07U) << 4`; cập nhật comment `status` trong `TelemFrame_t`
    ("bit4-6 mode, bit7 = 0").
    - Mode 0–3 cho đúng byte như trước (bit 6 = 0) → app cũ vẫn hiểu.
    - _Requirements: 8.1_

- [x] 2. PC Monitor
  - [x] 2.1 `pc_monitor/protocol.py`: giải mã `"mode": (s >> 4) & 0x07`; `MODE_NAMES[4] = "NN"`; `FAULT_NAMES[3] = "NN"`.
    - _Requirements: 8.2_
  - [x] 2.2 `pc_monitor/sim_esp32.py`: cho phép mô phỏng mode 4 (tham số dòng lệnh hoặc hằng) và mã hoá status giống firmware.
    - _Requirements: 8.3_
  - [x] 2.3 `pc_monitor/app.py`: kiểm chỗ dùng `s["mode"]` (dòng ~531 bộ tự chỉnh PID yêu cầu mode 3; dòng ~724 hiển thị tên)
    – bộ tự chỉnh PID phải báo "đang ở chế độ NN, chuyển về mode 3" khi mode = 4 thay vì chạy.
    - _Requirements: 8.2_

- [x] 3. Test coverage cho R8-01
  - [x] 3.1 `pc_monitor/selftest.py`: thêm ca giải mã status có mode 4 + fault 3; chạy toàn bộ selftest.
    - _Requirements: 8.4_
  - [x] 3.2 Bắt khung TX thật từ firmware mô phỏng
    - `sim_mujoco/firmware/hal_stub.h`: `HAL_UART_Transmit_DMA` hiện bỏ dữ liệu → chép `n` byte (tối đa 128) vào
      `sim_tx_buf[128]`, ghi `sim_tx_len` (khai báo `extern` trong stub, định nghĩa `SIM_API` trong code sinh của `fw_build.py`).
    - Test `sim_mujoco/nn/check_telemetry.py`: `FwSim(mode=4, lib_tag='safetytest', inc_dir=<header test R2-01>)`, θ0 = 0,
      chạy tới khi armed; đọc `sim_tx_buf` bằng `(c_uint8*128).in_dll`, giải mã bằng `pc_monitor/protocol.py` → `mode == 4`,
      `armed == 1`, khung dài 51 byte, CRC đúng. Ép NaN (`nn_ext`) → khung sau có `fault == 3`.
    - _Requirements: 8.1, 8.3_

## Related Files

| Path | Action | Description |
|---|---|---|
| `testNewBrain/Core/Src/main.c` | Modify | `Telemetry_Send`, comment `TelemFrame_t` |
| `pc_monitor/protocol.py` | Modify | Mặt nạ mode 3 bit, `MODE_NAMES[4]`, `FAULT_NAMES[3]` |
| `pc_monitor/sim_esp32.py` | Modify | Phát được mode 4 |
| `pc_monitor/app.py` | Modify | Bộ tự chỉnh PID từ chối khi mode 4 |
| `pc_monitor/selftest.py` | Modify | Ca giải mã mode 4 / fault 3 |
| `sim_mujoco/firmware/hal_stub.h` | Modify | Giữ lại khung TX cuối (`sim_tx_buf`, `sim_tx_len`) |
| `sim_mujoco/fw_build.py` | Modify | Định nghĩa `SIM_API uint8_t sim_tx_buf[128]; SIM_API uint16_t sim_tx_len;` |
| `sim_mujoco/nn/check_telemetry.py` | Create | Giải mã khung TX của firmware mô phỏng bằng protocol.py |

## Completion Criteria
- [x] `selftest.py` thoát 0, có ca mode 4.
- [x] Khung vẫn 51 byte (`TelemFrame_size_check` còn đúng; `struct.calcsize` bên Python không đổi).
- [x] App hiển thị "NN" khi chạy `sim_esp32.py` ở mode 4 (người dùng nhìn hoặc ảnh chụp). <!-- anh selftest --mode 4: "NN | ĐANG CHẠY | lỗi: OK" -->

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd pc_monitor && PYTHONIOENCODING=utf-8 python selftest.py` và `cd sim_mujoco && python -m nn.check_telemetry`
  - Expected proof: cả hai thoát 0; `check_telemetry` in `mode=4 armed=1 len=51 crc=ok` và `fault=3` sau NaN.
- [x] Artifact / runtime verification
  - Inspect: `pc_monitor/protocol.py` `MODE_NAMES`, `FAULT_NAMES`; `sim_mujoco/build/fw_sim.c` dòng `status`
  - Expect: đúng Contract C8.
- [x] Contract / negative-path verification
  - Check: khung có status bit 7 = 1 (giả) → giải mã không lỗi, mode vẫn 3 bit.
  - Expect: không ném ngoại lệ; mode = `(s >> 4) & 7`.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| App cũ (chưa cập nhật) hiểu mode 4 thành 0 "Dừng" | Low | Cập nhật đồng thời; ghi trong README pc_monitor |
| Bộ tự chỉnh PID chạy khi xe đang ở NN | Medium | Bước 2.3 chặn |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: firmware `Telemetry_Send` đóng gói mode `(g_test_mode & 0x07) << 4`, comment `TelemFrame_t`
  "bit4-6 mode, bit7 = 0" (khối USER CODE PTD / 0); `protocol.py` mode 3 bit, `MODE_NAMES[4] = "NN"`, `FAULT_NAMES[3] = "NN"`;
  `sim_esp32.py --mode 4`; `app.py` tự chỉnh PID từ chối khi mode 4; `selftest.py` thêm ca giải mã + `--mode 4` (giao diện
  phải hiện "NN"); `hal_stub.h` giữ khung TX cuối (`sim_tx_buf[128]`, `sim_tx_len`, khai báo `extern SIM_API` – clang không
  cho thêm dllexport sau extern thường), `fw_build.py` định nghĩa; `nn/check_telemetry.py` 4 ca. Ngoài Related Files:
  `pc_monitor/README.md` (ghi mode 4 / lỗi NN, app cũ hiện mode 4 thành "Dừng").
- Kiểm: `check_telemetry` 4/4 – TEST_NN sau arm: `mode=4 armed=1`, khung 51 byte (payload 46 = `<IffffhhBB5f>`), CRC đúng,
  status 0x49; NaN → `fault=3 armed=0` (0x4e); TEST_BALANCE status 0x39 đúng byte cũ. `selftest.py` thoát 0 cả mode 3 và
  `--mode 4` (dòng trạng thái "NN | ĐANG CHẠY", ảnh `pc_monitor/logs/test_giaodien.png`). Hồi quy sau khi đổi main.c/stub:
  `check_pid_regression` 3/3 seed giống từng bit, `check_fwsim_hooks` 4/4, `check_firmware_nn` 17/17.
- Còn lại: người dùng build Keil (F7) để kiểm `TelemFrame_size_check` trên ARMCLANG và xem app với xe thật ở mode 4.
