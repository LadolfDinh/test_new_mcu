# Task R0-01: Thư viện Python + khung thư mục `sim_mujoco/nn/` + mốc hồi quy

**Requirement:** R10 — Bảo mật & độ tin cậy của quy trình (nền tảng dùng chung cho R3–R9)
**Status:** pending
**Priority:** P1
**Estimated Effort:** 2h
**Dependencies:** none
**Spec:** specs/nn-balance-policy/

## Objective
Chuẩn bị môi trường Python (torch CPU, gymnasium, stable-baselines3), khung gói `sim_mujoco/nn/` với tiện ích dùng chung
(đường dẫn, đọc hằng firmware, manifest, seed), và chụp mốc hồi quy của `main.c` + giới hạn an toàn **trước** mọi thay đổi firmware.

## Constraints
- **MUST**: Cài vào `.venv` trong repo (người dùng đã chọn 30/11 – Validation Session 1); **không** `pip install` vào Python toàn cục.
  <!-- Updated: Validation Session 1 — cai vao .venv trong repo -->
- **MUST**: Mọi lệnh pipeline chạy bằng `.venv/Scripts/python` (Windows); ghi điều này vào README ở R10-01.
- **MUST**: Chụp `main_baseline.c` từ `testNewBrain/Core/Src/main.c` hiện tại **trước** khi task R1-01 sửa file.
- **MUST**: Đọc hằng điều khiển từ `main.c` qua `fw_build.read_defines` / `read_cubemx` (không lấy mục "DIEU KHIEN" của `params.py`).
- **SHOULD**: Cài torch bản CPU (`--index-url https://download.pytorch.org/whl/cpu`) – mạng nhỏ, GPU không giúp.
- **MUST NOT**: Ghi nội dung `esp32/*/secrets.h`, tên người dùng hay đường dẫn tuyệt đối chứa tên máy vào manifest.

## Implementation Steps

- [x] 1. Thư viện
  - [x] 1.1 Tạo `sim_mujoco/nn/requirements.txt`
    - Mục đích: một lệnh cài đủ cho cả pipeline, ghi phiên bản để tái lập.
    - Nội dung: `torch>=2.8`, `gymnasium>=1.0,<2.0`, `stable-baselines3>=2.9,<2.10`, `numpy>=2.5`, `matplotlib>=3.11`,
      `mujoco>=4.0`, `ziglang` (máy không có gcc – `fw_build.py` biên dịch DLL bằng `python -m ziglang cc`).
    - Ghi chú đầu file: cài torch CPU bằng `pip install torch --index-url https://download.pytorch.org/whl/cpu` trước, rồi `-r`.
    - _Requirements: 10.2_
  - [x] 1.2 Tạo `.venv` và cài (đã được người dùng duyệt – Validation Session 1)
    - `python -m venv .venv` ở gốc repo (`.venv/` đã có trong `.gitignore`); `.venv/Scripts/python -m pip install torch --index-url https://download.pytorch.org/whl/cpu`;
      `.venv/Scripts/python -m pip install -r sim_mujoco/nn/requirements.txt`.
    - Kiểm tra: `.venv/Scripts/python -c "import torch, gymnasium, stable_baselines3, mujoco, ziglang; print(torch.__version__, gymnasium.__version__, stable_baselines3.__version__, mujoco.__version__)"`.
    - Kiểm DLL dựng được bằng ziglang của `.venv`: `cd sim_mujoco && ../.venv/Scripts/python run_sim.py --t 2`.
    - Lỗi mạng/cài đặt: đặt task `blocked`, ghi `blocker` + lỗi nguyên văn, dừng.
    - _Requirements: 10.2_

- [x] 2. Khung gói `sim_mujoco/nn/`
  - [x] 2.1 Tạo `sim_mujoco/nn/__init__.py` (rỗng) và `sim_mujoco/nn/common.py`
    - Mục đích: một chỗ duy nhất cho đường dẫn, hằng firmware, manifest, seed – các script sau import từ đây (DRY).
    - `REPO`, `SIM_DIR`, `NN_DIR`, `RUNS_DIR = NN_DIR/'runs'`, `MODELS_DIR = NN_DIR/'models'`, `BASELINE_DIR = NN_DIR/'baseline'`,
      `MAIN_C`, `MAIN_H` (lấy từ `fw_build.find_main_c()` để tôn trọng biến môi trường `MAIN_C` như mô phỏng),
      `NN_HEADER = testNewBrain/Core/Inc/nn_policy_weights.h` (dùng `pathlib`).
    - `sys.path` thêm `SIM_DIR` để import `fw_build`, `sim_fw`, `params`.
    - `fw_constants() -> dict[str, float]`: `fw_build.read_defines(MAIN_C)` + `tick_s` từ `read_cubemx`; ném `KeyError`
      rõ ràng nếu thiếu khoá được yêu cầu (`require(keys)`).
    - `new_run_dir(kind: str) -> Path`: `runs/<kind>_<YYYYmmdd_HHMMSS>/`, tạo thư mục.
    - `write_manifest(run_dir, kind, seed, config: dict, extra: dict) -> dict`: các trường theo design §Data Models
      (git commit qua `git rev-parse HEAD`, `git_dirty` qua `git status --porcelain`, sha256 của main.c / params.py / header
      nếu có, phiên bản python/torch/sb3/gymnasium/mujoco/numpy – thư viện thiếu ghi `null`), đường dẫn ghi **tương đối** repo.
    - `seed_everything(seed: int)`: `random`, `numpy`, `torch.manual_seed`, `torch.use_deterministic_algorithms(True)`.
    - Type hints cho mọi hàm public.
    - _Requirements: 10.2, 10.3, 10.5_
  - [x] 2.2 Thêm `sim_mujoco/nn/runs/` vào `.gitignore` (mục MuJoCo), tạo `sim_mujoco/nn/models/.gitkeep`
    - `models/` được commit (mô hình đã triển khai), `runs/` không.
    - _Requirements: 10.2_

- [x] 3. Mốc hồi quy (trước khi sửa firmware)
  - [x] 3.1 Chép `testNewBrain/Core/Src/main.c` → `sim_mujoco/nn/baseline/main_baseline.c`
    - Mục đích: task R1-01 chứng minh `TEST_BALANCE` không đổi (1.8) bằng cách so DLL bản cũ với bản mới.
    - Thêm dòng comment đầu file: nguồn, ngày chụp, sha256 của bản gốc. Không sửa gì khác.
    - _Requirements: 10.4_
  - [x] 3.2 Tạo `sim_mujoco/nn/baseline/safety_defines.json`
    - Giá trị hiện tại (đọc bằng `read_defines`) của: `BAL_KP_MAX, BAL_KI_MAX, BAL_KD_MAX, BAL_SP_MAX_DEG, RPM_REF_MAX,
      DUTY_MAX_PCT, POS_ANGLE_MAX_DEG, POS_ERR_MAX_M, POS_REF_MAX_M, FALL_ANGLE_DEG, ARM_ANGLE_DEG, MOTOR1_DEADZONE_PCT,
      MOTOR2_DEADZONE_PCT`.
    - Hàm `check_safety_defines() -> list[str]` trong `common.py` trả danh sách khoá bị đổi (rỗng = đạt).
    - _Requirements: 10.4_
  - [x] 3.3 Chụp lại mốc khi người dùng **chủ ý** sửa chuỗi PID / giới hạn (red team #5)
    - `python -m nn.common --rebaseline --user-approved`: chép lại `main_baseline.c` + `safety_defines.json`, ghi lý do
      (`--reason "..."`) và sha256 cũ/mới vào `sim_mujoco/nn/baseline/REBASELINE_LOG.md`. Thiếu `--user-approved` → thoát 2.
    - Agent chỉ chạy lệnh này sau khi hỏi và được người dùng xác nhận (giới hạn an toàn không được nới mà không hỏi).
    - <!-- Updated: Red team #5 — them --rebaseline co xac nhan -->
    - _Requirements: 10.4_

- [x] 4. Test coverage cho R0
  - [x] 4.1 Tự kiểm `common.py`
    - `python -c "from sim_mujoco.nn import common"` không lỗi (hoặc chạy từ `sim_mujoco/`: `python -m nn.common --selftest`).
    - `--selftest`: in `fw_constants()['CTRL_TS']` = 0.001, `tick_s` = 0.001, `check_safety_defines()` = [] , tạo 1 run dir
      tạm + manifest rồi xoá; thoát 0.
    - _Requirements: 10.2, 10.4_

## Related Files

| Path | Action | Description |
|---|---|---|
| `sim_mujoco/nn/requirements.txt` | Create | Phiên bản thư viện |
| `sim_mujoco/nn/__init__.py` | Create | Gói |
| `sim_mujoco/nn/common.py` | Create | Đường dẫn, hằng firmware, manifest, seed, kiểm giới hạn an toàn |
| `sim_mujoco/nn/baseline/main_baseline.c` | Create | Mốc `main.c` trước thay đổi |
| `sim_mujoco/nn/baseline/safety_defines.json` | Create | Mốc giới hạn an toàn |
| `sim_mujoco/nn/models/.gitkeep` | Create | Thư mục mô hình triển khai |
| `.gitignore` | Modify | Bỏ qua `sim_mujoco/nn/runs/` |

## Completion Criteria
- [x] `import torch, gymnasium, stable_baselines3` chạy được (hoặc task `blocked` có lý do).
- [x] `common.py --selftest` thoát 0, in `CTRL_TS` 0.001 và danh sách giới hạn đổi rỗng.
- [x] `main_baseline.c` có sha256 trùng `main.c` tại thời điểm chụp (ghi trong Progress Log).
- [x] `git status` không hiện file trong `sim_mujoco/nn/runs/`.

## Verification & Evidence
- [x] Automated verification
  - Command(s): `cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.common --selftest`
  - Expected proof: thoát 0; dòng `CTRL_TS=0.001 tick_s=0.001 safety_changed=[]`.
- [x] Artifact / runtime verification
  - Inspect: `sim_mujoco/nn/baseline/main_baseline.c`, `sim_mujoco/nn/baseline/safety_defines.json`
  - Expect: 13 khoá giới hạn với giá trị đúng như `main.c` hiện tại (vd `DUTY_MAX_PCT` 99.9, `RPM_REF_MAX` 100).
- [x] Contract / negative-path verification
  - Check: sửa tạm một bản sao `safety_defines.json` đổi `RPM_REF_MAX` → `check_safety_defines()` trả `['RPM_REF_MAX']`.
  - Expect: phát hiện đúng khoá đổi; manifest không chứa chuỗi `C:\Users`.

## Risk Assessment

| Risk | Severity | Mitigation |
|---|---|---|
| Cài `.venv` lỗi (mạng, phiên bản torch cho Python 3.12) | Medium | Ghi lỗi nguyên văn → `blocked`, báo người dùng |
| torch bản CUDA nặng (~2 GB) bị cài nhầm | Low | Chỉ định index CPU trong requirements.txt |
| Chụp mốc sau khi đã sửa main.c | High | Task R1-01 phụ thuộc task này; ghi sha256 vào Progress Log |

## Progress Log

<!-- One entry per work session: date, agent (claude/codex/gemini), what changed, how verified, what is left. -->

- 2026-11-30, claude: tạo `.venv` (torch 2.15.0+cpu, gymnasium 1.4.0, stable-baselines3 2.9.2, mujoco 4.0.1, numpy 2.5.5,
  ziglang), `sim_mujoco/nn/` (`__init__.py`, `common.py`, `requirements.txt`, `models/.gitkeep`), mốc
  `baseline/main_baseline.c` + `safety_defines.json` (sha256 main.c LF = 590e2222…cd7fd, khớp `sha256sum` file gốc),
  `.gitignore` bỏ qua `sim_mujoco/nn/runs/`. Thêm `--snapshot` (chụp mốc lần đầu, lỗi nếu đã có) ngoài `--rebaseline`.
  Kiểm: `python -m nn.common --selftest` → `SELFTEST OK` (CTRL_TS 0.001, tick_s 0.001, safety_changed [], phát hiện đúng
  RPM_REF_MAX đổi, manifest không có đường dẫn tuyệt đối) bằng cả Python toàn cục và `.venv`; `--rebaseline` thiếu
  `--user-approved` → thoát 2; `.venv/Scripts/python run_sim.py --t 2` chạy được (DLL dùng ziglang của .venv).
  Còn lại: không.
