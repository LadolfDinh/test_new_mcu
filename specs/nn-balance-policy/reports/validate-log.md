## Validation Log — Session 1 — 2026-11-30
**Trigger:** Spec có 14 task file (≥ 5) → Red Team rồi Validate (review.md). Câu hỏi validate hỏi cùng lượt với quyết định red team.
**Questions asked:** 4 (+ 4 câu chọn phạm vi ở bước Scope Inquiry trước đó)

### Questions & Answers

1. **[Scope]** Áp dụng 11 phát hiện red team thế nào (đề xuất nhận 8, bỏ 3)?
   - Options: Áp dụng 8 điểm (Recommended) | Xem từng điểm | Bỏ hết
   - **Answer:** Áp dụng 8 điểm
   - **Rationale:** Quyết định các sửa ở `reports/red-team-report.md`.

2. **[Risks]** Nếu đánh giá thấy lệch x cố định > 5 cm (mạng không có tích phân sai số) thì xử lý sao?
   - Options: Báo rồi hỏi lại (Recommended) | Cho thêm đầu vào thứ 9 | Chấp nhận lệch
   - **Answer:** Báo rồi hỏi lại
   - **Rationale:** Giữ đúng kiến trúc 8x32x32x1; mọi thay đổi kiến trúc phải người dùng duyệt.

3. **[Assumptions]** Giữ bộ tiêu chí đạt 7.3 (S1 0/24 ngã; S2 |x| < 10 cm; S3 < 5 cm sau 6 s; S4 ±0.03 m/s; S5 ≤ 5 % và ≤ PID; dao động ≤ PID)?
   - Options: Giữ nguyên (Recommended) | Chỉ so với PID | Chặt hơn
   - **Answer:** Giữ nguyên
   - **Rationale:** requirements.md 7.3 không đổi; đổi ngưỡng sau này phải hỏi.

4. **[Architecture]** Cài torch/gymnasium/SB3 vào đâu?
   - Options: .venv trong repo (Recommended) | Python toàn cục | Hỏi lại lúc làm R0-01
   - **Answer:** .venv trong repo
   - **Rationale:** Không đụng Python toàn cục; mọi lệnh pipeline dùng `.venv/Scripts/python`; cần thêm `ziglang` (máy không có gcc).

### Confirmed Decisions
- Phạm vi: Hold; BC → PPO; PI lệch hướng ngoài mạng; v_cmd là biến Watch (Scope Inquiry).
- Red team: áp dụng 8 phát hiện (#1–#8).
- Lệch tĩnh: dừng và hỏi người dùng, không tự đổi kiến trúc.
- Ngưỡng 7.3: giữ nguyên.
- Thư viện: `.venv` trong repo.

### Action Items
- [x] task-R0-01: cài vào `.venv`, thêm `ziglang`, bỏ bước hỏi cài đặt.
- [x] task-R7-01: quy trình phát hiện lệch tĩnh → hỏi người dùng.
- [x] design.md Technology Stack: ghi `.venv`.

### Impact on Tasks
- Task R0-01: Constraints + bước 1.1/1.2 dùng `.venv`, requirements.txt có `ziglang`.
- Task R7-01: bước 2.1 thêm nhánh lệch tĩnh.
- Các task khác: lệnh `python` hiểu là `.venv/Scripts/python` (design.md Technology Stack).
