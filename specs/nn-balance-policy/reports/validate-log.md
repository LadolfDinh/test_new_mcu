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

## Validation Log — Session 2 — 2026-11-30
**Trigger:** Kết quả spike `task-R4-00` (NN_DIV, BC, thông lượng) đổi hợp đồng thiết kế C5/C7 và NFR 9.4.
**Questions asked:** 2

### Questions & Answers

1. **[Risks]** PID ngã 49/60 vì lực đẩy (ngã khi xung ≥ 0.25 N·s, sống khi ≤ 0.18 N·s); S2 0.30 N·s × 2 và đẩy train tới
   0.6 N·s có thể vượt giới hạn vật lý. Hiệu chỉnh thế nào?
   - Options: Giảm về mức cứu được (Recommended) | Giữ nguyên | Giảm train, S2 đo bậc thang
   - **Answer:** Giảm về mức cứu được
   - **Rationale:** Episode không cứu được làm PPO học chậm và S2 trượt vì vật lý, không vì bộ điều khiển.

2. **[Assumptions]** Mô phỏng 5.5 sim-s/s (mục tiêu 9.4 là ≥ 10); PPO ước ~1.5–2.5 h (≤ 4 h).
   - Options: Chấp nhận (Recommended) | Cho tối ưu mô phỏng
   - **Answer:** Chấp nhận
   - **Rationale:** Giữ phạm vi Hold; 9.5 vẫn đạt.

### Confirmed Decisions
- `NN_DIV` = 5 (spike: BC@5 ms đứng 8/8, R² 0.991). BC GO làm khởi tạo PPO.
- C5: đẩy train ±[0.3, 1.5] N × [0.05, 0.2] s. C7 S2: 1.5 N × 0.1 s tại 5 s và 15 s; ngưỡng 7.3 giữ nguyên.
- 9.4: ≥ 5 sim-s/s.

### Impact on Tasks
- design.md C3, C5, C7, Performance; requirements.md 9.4 + Open Questions; research.md Decision NN_DIV.
- Task R3-02 (1.2), R7-01 (1.3), R9-01 (1.2, Verification).
