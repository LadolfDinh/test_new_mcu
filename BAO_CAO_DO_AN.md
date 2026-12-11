# Xe hai bánh tự cân bằng – Tư liệu báo cáo và nhật ký thực hiện

Cập nhật lần cuối: **11/12/2026**

- **Phần A** là nội dung để viết báo cáo, luôn phản ánh trạng thái mới nhất.
- **Phần B** là nhật ký theo ngày. Mỗi buổi làm thêm một mục ở cuối, không sửa mục cũ.
- Số liệu nào cũng ghi rõ là đo trên **xe thật** hay chạy **mô phỏng**.

## Hiện trạng (11/12/2026)

| Hạng mục | Trạng thái |
|---|---|
| Cân bằng bằng PID | Chạy được trên xe thật, đã có log |
| Giữ và đổi vị trí bằng PID | Chạy được trên xe thật, sai lệch còn lại khoảng 0–10 cm |
| Mạng nơ-ron trên xe | Đã nạp mạng ngày 30/11. Theo quan sát, chạy một chiều thì mượt, đứng giữ vị trí thì rung. **Chưa có log số liệu** |
| Bản sửa giảm rung `NN_COAST_PCT` (02/12) | Có trong `main.c`, **chưa nạp**: bản build Keil gần nhất trên máy là 01/12 lúc 03:41 |
| Mạng train ngày 07/12 | Tốt nhất trong mô phỏng không độ rơ, **chưa nạp** vì rung mạnh khi hộp số còn rơ từ 0.8° |

---

# PHẦN A – NỘI DUNG BÁO CÁO

## A1. Tổng quan

### A1.1 Đề tài và mục tiêu
Xe hai bánh tự cân bằng có cấu trúc như con lắc ngược: không có điều khiển thì chắc chắn đổ. Giai đoạn này tiếp nối đồ án trước
(`Đinh_Bộ_Lập_báo_cáo_rev2.docx`). Báo cáo đó kết luận động cơ bước tốn dòng, chuyển động còn giật, và nên chuyển sang động cơ DC có hộp giảm tốc.

Mục tiêu của giai đoạn này:
1. Làm lại phần điện và firmware với động cơ DC có encoder và vi điều khiển mạnh hơn.
2. Giữ được cả góc nghiêng lẫn vị trí xe.
3. Theo dõi và chỉnh bộ điều khiển từ máy tính qua WiFi.
4. Xây dựng mô phỏng khớp với xe thật, rồi dùng nó để huấn luyện mạng nơ-ron thay cho PID.

### A1.2 So với đồ án trước

| | Đồ án trước (07/2026) | Giai đoạn này |
|---|---|---|
| Vi điều khiển | STM32F103C8T6 | STM32F407VET6, 168 MHz |
| Động cơ | Động cơ bước + DRV8825, vòng hở | DC GA25-370 có encoder + L298N, vòng kín tốc độ |
| Ước lượng góc | Lọc bù, α = 0.98 | Kalman 2 trạng thái, tự ước lượng độ trôi gyro |
| Bộ điều khiển | 1 PID góc | PID vị trí → PID góc → 2 PID tốc độ; thêm mạng nơ-ron |
| Giám sát | Vẽ đồ thị trên PC | Vẽ đồ thị, ghi CSV, đổi PID, đặt góc và vị trí, tự chỉnh PID |
| Mô phỏng | Simulink, mô hình tuyến tính | MuJoCo chạy chính code C của firmware, khớp với log xe thật |
| Góc khi cân bằng (xe thật) | Dao động từ −4° đến 4° | Độ lệch chuẩn 0.6°, trong khoảng −2.2° đến 1.9° (log 29/11, đứng yên 74 s) |

### A1.3 Sơ đồ hệ thống

```
 MPU6050 ──I2C 400 kHz──┐                     UART 921600              WiFi UDP
 2 encoder ──ngắt x4────┤  STM32F407VET6  ◄──────────────────►  ESP32  ◄──────────►  Máy tính
 L298N + 2 động cơ DC ──┘  (điều khiển 1 ms)                 (cầu nối)               (pc_monitor)
```

Mã nguồn: thư mục `code/test_new_mcu` (GitHub, kho công khai: `LadolfDinh/test_new_mcu`).

## A2. Phần cứng

### A2.1 Linh kiện

| Khối | Linh kiện | Ghi chú |
|---|---|---|
| Vi điều khiển | Kit DevEBox STM32F407VET6 | Lập trình bằng CubeMX 6.18 + Keil MDK-ARM |
| Cầu nối WiFi | ESP32 DevKit | Arduino, lõi esp32 3.x |
| Cảm biến góc | MPU6050 | ±500 °/s, ±4 g, lọc phần cứng 44 Hz, lấy mẫu 1 kHz |
| Động cơ | 2 × GA25-370, 12 V, hộp số 1:45, encoder 11 xung/vòng | |
| Mạch công suất | L298N | PWM 10 kHz |
| Bánh xe | Bán kính 33 mm | |

### A2.2 Nối dây

| Chức năng | Chân STM32 | Chức năng | Chân STM32 |
|---|---|---|---|
| UART → ESP32 GPIO16 | PA9 | UART ← ESP32 GPIO17 | PA10 |
| MPU6050 SCL / SDA | PB6 / PB7 | Nút K1 / LED D2 | PA0 / PA1 |
| Encoder 1 A / B | PE2 / PE3 | Encoder 2 A / B | PE4 / PE5 |
| PWM động cơ 1 (TIM1_CH1) | PE9 | PWM động cơ 2 (TIM1_CH2) | PE11 |
| Chiều động cơ 1 (IN1 / IN2) | PE7 / PE8 | Chiều động cơ 2 (IN3 / IN4) | PE10 / PE12 |

STM32, ESP32 và L298N nối chung GND.

### A2.3 Thông số đo trên xe thật

| Đại lượng | Giá trị | Ngày đo |
|---|---|---|
| Khối lượng cả xe | 720 g (sai số khoảng 10 %) | 30/11 |
| Trọng tâm so với trục bánh | 2.5 cm (sai số khoảng 10 %) | 30/11 |
| Tốc độ tối đa, nhấc bánh, duty 99 % | Động cơ 1: +120 / −115 rpm; động cơ 2: +115 / −118 rpm | 26/11 |
| Vùng chết của động cơ | Bánh bắt đầu quay ở duty khoảng 60 % | trước 29/11 |
| Độ rơ hộp số | Khoảng 1° ở trục ra | 29/11 |

## A3. Mô hình toán

Dùng mô hình xe – con lắc ngược (CTMS, Đại học Michigan), đã kiểm tra lại bằng sympy theo cả Newton–Euler và Lagrange.
Với $M$ là khối lượng xe, $m$ khối lượng con lắc, $l$ khoảng cách tới trọng tâm, $I$ mô men quán tính, $b$ ma sát, $\theta = \pi + \phi$:

$$(M+m)\ddot{x} + b\dot{x} + ml\ddot{\theta}\cos\theta - ml\dot{\theta}^2\sin\theta = F$$

$$(I+ml^2)\ddot{\theta} + mgl\sin\theta = -ml\ddot{x}\cos\theta$$

Tuyến tính hoá quanh vị trí thẳng đứng rồi lấy Laplace, với $q = (M+m)(I+ml^2) - (ml)^2$:

$$\frac{\Phi(s)}{U(s)} = \frac{\frac{ml}{q}s}{s^3 + \frac{b(I+ml^2)}{q}s^2 - \frac{(M+m)mgl}{q}s - \frac{bmgl}{q}}$$

Với bộ thông số mẫu của CTMS, hệ hở có các cực −5.60, −0.14, 0 và **+5.57**. Cực dương cho thấy hệ không ổn định.

> **Lưu ý khi viết báo cáo:** các con số trên là của ví dụ CTMS, chưa phải của xe. Mô hình này có đầu vào là lực, còn xe thật có đầu vào là
> mô men động cơ, nên cần thay thông số thật trước khi đưa vào báo cáo.

Phần suy dẫn đầy đủ và code: `inverted_pendulum_model/README.md`.

## A4. Firmware STM32

### A4.1 Cấu trúc điều khiển
Toàn bộ vòng điều khiển chạy trong ngắt TIM6 **mỗi 1 ms**: đọc lệnh từ PC → đọc MPU6050 và lọc Kalman → tính điều khiển → xuất PWM → gửi số liệu.

```
 vị trí đặt ─(+)─► [PID vị trí] ─► góc đặt ─(+)─► [PID góc] ─► tốc độ đặt ─┬─► [PID động cơ 1] ─► bánh 1
             (−)                           (−)                             └─► [PID động cơ 2] ─► bánh 2
          vị trí đo                      góc đo
```

| Chế độ (`g_test_mode`) | Ý nghĩa |
|---|---|
| 0 | Dừng |
| 1 | Duty cố định (dùng để đo vùng chết) |
| 2 | Chỉ 2 PID động cơ (dùng để chỉnh PID tốc độ) |
| 3 | Cân bằng bằng PID |
| 4 | Cân bằng bằng mạng nơ-ron |

Từ 01/12, xe bật nguồn là vào chế độ 4 (`BOOT_TEST_NN 1U`).

### A4.2 Ước lượng góc bằng Kalman
Trạng thái gồm góc nghiêng và độ trôi của gyro. Bước dự đoán tích phân gyro, bước hiệu chỉnh kéo góc về phía góc tính từ gia tốc kế.
Hai hằng số thời gian được chọn trước, hệ số nhiễu suy ra từ đó:

$$q_{góc} = \frac{T_s\,r}{\tau^2},\quad q_{bias} = \frac{q_{góc}}{\tau_b^2},\qquad \tau = 0.4\ \text{s},\ \tau_b = 20\ \text{s}$$

- $r$ là phương sai góc gia tốc kế, đo tự động trong 1 giây hiệu chuẩn lúc khởi động rồi nhân hệ số an toàn 4.
- Mẫu gia tốc kế lệch quá 15° bị loại, tối đa 50 ms liên tiếp.

Ưu điểm so với lọc bù: độ trôi gyro được ước lượng liên tục, nên dùng được hằng số thời gian dài mà góc không trôi. Nhờ đó gia tốc của xe ít làm sai góc.

### A4.3 Bộ PID rời rạc

$$u_P = K_p e,\quad u_I[k] = u_I[k-1] + K_i T_s e,\quad u = \mathrm{bão\ hoà}(u_{ff} + u_P + u_I + u_D)$$

Khâu tích phân có chống bão hoà kiểu back-calculation. Khâu D của PID góc lấy thẳng từ gyro, của PID vị trí lấy từ tốc độ xe, nên không phải vi phân tín hiệu nhiễu.

| Vòng | Vào → ra | Kp | Ki | Kd | Giới hạn |
|---|---|---|---|---|---|
| Vị trí | m → độ | 8 | 0.5 | 20 | Góc thêm ±5°, sai số kẹp ±0.30 m |
| Góc | rad → rad/s | 40 | 600 | 0 | ±100 rpm |
| Tốc độ động cơ | rpm → % duty | 2 | 25 | 0 | ±99.9 %, feedforward 0.99 %/rpm |

### A4.4 Encoder và động cơ
- **Encoder giải mã x4:** ngắt ở cả hai sườn của kênh A và B, dùng bảng 16 trạng thái. Được 11 × 4 × 45 = 1980 xung/vòng bánh, tức 0.105 mm/xung.
- **Tốc độ** tính trên cửa sổ 10 ms, chia cho thời gian thực đo bằng bộ đếm chu kỳ CPU, nên không bị vọt khi ngắt trễ.
- **Bù vùng chết:** duty từ 0–99.9 % được ánh xạ lên 60–99.9 %:

$$PWM = 60 + |d|\,\frac{99.9 - 60}{99.9}$$

### A4.5 Bảo vệ an toàn
- Chỉ cho động cơ chạy khi xe lệch dưới 10° và được giữ thẳng liên tục 0.5 s.
- Tắt động cơ khi nghiêng quá 30°, khi mất cảm biến 20 ms, hoặc khi nhấn K1.
- Tự giải phóng bus I2C khi bị treo.
- Riêng chế độ mạng nơ-ron: tắt khi bánh quá 110 rpm trong 200 ms, khi lệch vị trí quá 1.5 m, hoặc khi đầu ra không hợp lệ.

## A5. Truyền thông và phần mềm máy tính

### A5.1 Giao thức
Khung: `AA 55 | type | len | payload | CRC-8`. ESP32 chỉ kiểm CRC rồi chuyển nguyên khung, nên thêm trường dữ liệu không phải nạp lại ESP32.

| Chiều | Mã | Nội dung |
|---|---|---|
| STM32 → PC | `0x01` | Trạng thái, 51 byte, 500 khung/s: góc, tốc độ, duty, vị trí, góc đặt, gyro… |
| | `0x02` | Tham số PID đang dùng (gửi khi được hỏi hoặc khi PID đổi) |
| PC → STM32 | `0x10` / `0x11` / `0x12` | Đặt rpm / đặt PID góc / hỏi tham số |
| | `0x13` / `0x14` / `0x15` | Đặt góc / đặt vị trí / lấy vị trí hiện tại làm mốc 0 |

Một khung mất 0.55 ms, gửi bằng DMA nên không chặn vòng điều khiển. Dùng UDP thay cho TCP, mất gói thì bỏ qua để giữ độ trễ thấp.
Cả 6 log cân bằng phân tích ở mục A8 đều **không mất khung nào**.

### A5.2 Ứng dụng `pc_monitor` (PyQt6)
- Ba đồ thị thời gian thực: tốc độ bánh, góc nghiêng và góc đặt, vị trí và vị trí đặt.
- Thanh kéo đặt góc (±3°) và vị trí (±1 m), nút đặt mốc 0.
- Đổi PID góc trực tiếp, tự chỉnh PID, ghi CSV.

![Giao diện pc_monitor](pc_monitor/logs/test_giaodien.png)

*Hình A5.1 – Giao diện pc_monitor. Ảnh chụp với bộ giả lập, không phải dữ liệu xe thật.*

## A6. Mô phỏng MuJoCo

### A6.1 Ý tưởng
Mô phỏng **biên dịch thẳng `main.c` của firmware** thành thư viện chạy trên máy tính, chỉ thay lớp phần cứng (HAL) bằng bản giả lập.
Nhờ vậy bộ điều khiển trong mô phỏng luôn giống hệt trên xe. Mô phỏng có cả xung encoder, thanh ghi MPU6050, L298N, trễ ngắt 0.5 ms, độ rơ hộp số, ma sát lăn, khe gạch và nhiễu.

### A6.2 Nhận dạng thông số vật lý
Dao động của xe là hỗn loạn nên không so từng điểm theo thời gian được. Thay vào đó, so các đặc trưng thống kê giữa log thật và mô phỏng
(tần số, độ lớn dao động, nhiễu, sai số vị trí…), rồi tối ưu bằng phương pháp cross-entropy.
Khớp trên đoạn 5–75 s của log `robot_20261129_210551.csv`, kiểm tra trên cả 154 s. Khối lượng và trọng tâm chỉ được chạy ±10 % quanh số đo.

| Thông số | Giá trị | Nguồn |
|---|---|---|
| Thân xe (trừ bánh) | 0.648 kg, trọng tâm cách trục 2.74 cm | khớp, gần trùng số đo |
| Quán tính thân xe | 0.00086 kg·m² | khớp |
| Động cơ | R = 12.9 Ω, L = 4.5 mH, Ke = 0.0185 V·s/rad | R, L khớp |
| Quán tính rotor quy về trục bánh | 1.2 × 10⁻³ kg·m² mỗi bánh | khớp |
| Ma sát hộp số / ma sát lăn | 0.040 N·m / 1.7 mm | khớp |
| Độ rơ hộp số | 1° | đo, giữ cố định |

| Đặc trưng (cả log 154 s) | Xe thật | Mô phỏng |
|---|---|---|
| Tần số trung bình của dao động (gyro 1–10 Hz) | 3.95 Hz | 3.57 Hz |
| Độ lớn dao động gyro | 19.4 °/s | 16.2 °/s |
| Độ lớn dao động góc quanh góc đặt | 0.84° | 0.68° |
| Nhiễu gyro 25–250 Hz | 3.18 °/s | 3.13 °/s |
| Sai số vị trí trung bình | 12.2 cm | 10.2 cm |

![So sánh xe thật và mô phỏng](sim_mujoco/results/fit_robot_20261129_210551_check_0_153.842.png)

*Hình A6.1 – So sánh xe thật (xanh) và mô phỏng (đỏ) trên log 29/11.*

### A6.3 Nhận xét
- **Vùng chết 60 %:** theo mô hình, nguyên nhân chính là điện cảm động cơ kết hợp cách xả dòng của L298N, không phải ma sát.
- **Độ rơ là nguyên nhân chính của dao động khi dùng PID:** trong mô phỏng, bỏ độ rơ thì rung giảm từ 13.3 xuống 4.3 °/s.
- **Hạn chế:** tần số dao động còn thấp hơn xe thật khoảng 10 %. Mô phỏng chưa tái tạo được hiện tượng xe "dính" nhiều giây ở một số vị trí
  (x ≈ −0.34, −0.16, +0.05, +0.21 m). Hai vị trí hay dính nhất cách nhau đúng một chu vi bánh, nên nghi trong hộp số có điểm nặng lặp lại mỗi vòng.

## A7. Bộ điều khiển mạng nơ-ron

### A7.1 Cấu trúc
Mạng **8 → 32 → 32 → 1** (hàm kích hoạt tanh, đầu ra tuyến tính, 1377 tham số) thay cho cả chuỗi PID, chạy mỗi 5 ms.

| # | Đầu vào | Chia cho |
|---|---|---|
| 1 | θ – góc nghiêng (Kalman) | 10° |
| 2 | dθ/dt – tốc độ nghiêng (gyro) | 200 °/s |
| 3 | v – tốc độ xe | 0.5 m/s |
| 4 | x − x đặt, kẹp ±1 m | 1 m |
| 5 | Δω – chênh lệch tốc độ hai bánh | 50 rpm |
| 6 | v_cmd – tốc độ muốn chạy (0 khi đứng yên) | 0.5 m/s |
| 7, 8 | a(t−1), a(t−2) – hai lệnh ra gần nhất | 1 |

Đầu ra u ∈ [−1, 1] là duty chung của hai bánh. Một bộ PI nhỏ bên ngoài mạng kéo Δω về 0:
duty₁ = u + u_yaw, duty₂ = u − u_yaw.

Tám đầu vào do firmware tính, mô phỏng chỉ đọc lại. Vì vậy lúc huấn luyện và lúc chạy trên xe dùng chung một công thức.

### A7.2 Quy trình huấn luyện

```
 thu dữ liệu từ PID ─► học bắt chước (BC) ─► tinh chỉnh bằng PPO ─► xuất trọng số sang C
                                             ─► kiểm tra C khớp PyTorch ─► đánh giá S1–S5 ─► nạp xe
```

1. **Học bắt chước (BC):** 200 lượt chạy PID × 20 s trong mô phỏng, khoảng 616 nghìn mẫu. Mạng bắt chước PID với R² = 0.992 và đứng được 8/8 lần.
   Tuy nhiên, mạng này dựa quá nhiều vào hai lệnh cũ (tổng hệ số 0.96), tức tự dựng một khâu tích phân rất nhạy, khiến PPO làm hỏng ngay.
   Cộng nhiễu σ = 0.1 vào hai đầu vào đó khi huấn luyện thì tổng hệ số giảm còn 0.44, R² = 0.945, vẫn đứng 8/8.
2. **PPO:** 5 triệu bước (25 000 s mô phỏng), 10 môi trường song song, tốc độ học 10⁻⁴ → 10⁻⁵. Trong 1000 s mô phỏng đầu chỉ huấn luyện mạng giá trị.
3. **Ngẫu nhiên hoá mỗi lượt chạy** để mạng chịu được sai lệch giữa mô phỏng và xe: khối lượng và trọng tâm ±10 %, động cơ, pin 11.4–12.6 V,
   độ rơ 0.8–1.5°, nhiễu cảm biến, trễ ngắt, hai bánh lệch nhau ±10 %, và bị đẩy ngẫu nhiên 0.3–1.5 N.

Hàm thưởng mỗi bước:

$$r = 1 - \left(\tfrac{\theta}{10}\right)^2 - 0.05\left(\tfrac{\omega}{200}\right)^2 - k_x (x-x_{ref})^2 - 0.5\left(\tfrac{v-v_{cmd}}{0.5}\right)^2 - 0.05u^2 - 2(\Delta u)^2 - 0.05\left(\tfrac{\Delta\omega}{50}\right)^2$$

Ngã bị phạt −100. Ngày 30/11 dùng $k_x = 1$. Từ 01/12 dùng $k_x = 5$ và chặn $r \ge 0$.

### A7.3 Đưa lên STM32
- Trọng số nằm trong `nn_policy_weights.h`, do script sinh tự động. Kết quả tính bằng C lệch PyTorch tối đa khoảng 10⁻⁶.
- Thời gian chạy ước tính 43–98 µs (ngân sách 150 µs). **Chưa đo trên xe.**
- Firmware có mạng vượt giới hạn 32 KB của Keil bản miễn phí (35 980 byte). Đổi mức tối ưu từ `-O3` sang `-Oz` thì còn 26 536 byte.

### A7.4 Các bài đánh giá (mô phỏng)

| Bài | Nội dung | Tiêu chí đạt |
|---|---|---|
| S1 | Đứng yên 30 s, 24 lần | 0 lần ngã; rung không hơn PID |
| S2 | Bị đẩy 1.5 N trong 0.1 s | Không ngã, lệch dưới 10 cm sau 5 s |
| S3 | Đi tới điểm đặt cách 30 cm | Lệch trung bình dưới 5 cm, không lúc nào quá 10 cm |
| S4 | Chạy theo lệnh 0.15 m/s | Sai không quá 0.03 m/s |
| S5 | Thông số ngẫu nhiên + bị đẩy, 50 lần | Ngã tối đa 5 % và không hơn PID |

"Rung" là giá trị hiệu dụng của tốc độ nghiêng trong dải 1–10 Hz.

### A7.5 Kết quả

**Có độ rơ hộp số, như xe thật:**

| | PID | Mạng 30/11 (đang trên xe) | Mạng 07/12 |
|---|---|---|---|
| S1 – số lần ngã | 0/24 | 0/24 | 0/24 |
| S1 – rung 1–10 Hz | 13.3 °/s | **4.6 °/s** | 6.2 °/s ⚠ |
| S2 – lệch sau khi bị đẩy | – | 9.2 cm | 6.2 cm |
| S3 – lệch so với điểm đặt | 4 cm | 24.1 cm | **1.3 cm** |
| S4 – tốc độ khi lệnh 0.15 m/s | 0.072 m/s | 0.032 m/s | 0.095 m/s |
| S5 – tỉ lệ ngã | 46 % | 12 % | **6 %** |

⚠ Mạng 07/12 còn rung mạnh ở khoảng 11 Hz mà chỉ số 1–10 Hz không thấy, xem bảng cuối mục này.
Mạng 30/11 chấm theo cách tính S3 cũ (lệch tuyệt đối); theo cách mới, sau khi thêm `NN_COAST_PCT`, là 20.8 cm.

**Không có độ rơ (điều kiện train của mạng 07/12):**

| | PID | Mạng 30/11 | Mạng 07/12 |
|---|---|---|---|
| S1 – rung 1–10 Hz | 4.6 °/s | 3.5 °/s | **2.2 °/s** |
| S2 – lệch sau khi bị đẩy | – | 14.2 cm | **3.8 cm** |
| S3 – lệch trung bình | – | 19.6 cm | **1.4 cm** |
| S4 – tốc độ khi lệnh 0.15 m/s | – | 0.034 m/s | 0.096 m/s |
| S5 – tỉ lệ ngã | 46 % | 12 % | **4 %** |

**Rung khi đứng yên theo độ rơ** (độ lệch chuẩn gyro toàn dải, 8 lần chạy):

| Độ rơ | Mạng 30/11 | Mạng 07/12 |
|---|---|---|
| 0° | 4.1 °/s | 3.6 °/s |
| 0.6° | 5.0 °/s | 6.0 °/s |
| 0.8° | 5.3 °/s | 9.2 °/s |
| 1.0° | 5.3 °/s | **21.9 °/s** |
| 1.5°, vùng chết thật 44 % | 10.3 °/s | **69.7 °/s** |

![S3 mạng 30/11](sim_mujoco/nn/runs/eval_20261130_233539/S3.png)

*Hình A7.1 – Bài S3 với mạng 30/11, có độ rơ (mô phỏng). Mạng đứng êm hơn PID nhưng đi tới điểm đặt rất chậm.*

![S3 mạng 07/12](sim_mujoco/nn/runs/eval_20261207_175705/S3.png)

*Hình A7.2 – Bài S3 với mạng 07/12, không độ rơ (mô phỏng). Mạng bám điểm đặt tốt ngang PID và ít dao động hơn.*

**Nhận xét:**
- Trong mô phỏng, mạng nơ-ron giữ thăng bằng và chịu đẩy tốt hơn PID rõ rệt. Điểm yếu là bám vị trí và tốc độ. Mạng không có khâu tích phân sai số vị trí, nên khó triệt sai lệch tĩnh.
- Chất lượng hộp số quyết định nhiều: mạng train không độ rơ bám vị trí tốt hơn hẳn, nhưng lại rất nhạy khi có độ rơ. So sánh này chưa tách bạch hoàn toàn, vì hai lần train còn khác $k_x$ và dải trọng tâm.
- Cả PID và mạng đều chưa đạt S4.

### A7.6 Các phiên bản mạng đã train

| Ngày | Phiên bản | Thay đổi | Kết quả (mô phỏng) | Dùng? |
|---|---|---|---|---|
| 30/11 | `ppo_20261130_222921` (0ccb4374) | BC → PPO lần đầu | Tốt hơn PID về rung và ngã; trượt S3, S4, S5 | **Đang trên xe** |
| 01/12 | `ppo_20261201_013515` | $k_x$ = 1 → 5 | Dừng giữa chừng: thưởng âm làm mạng "thích" ngã sớm | Không |
| 01/12 | `ppo_20261201_020450` (96d6f906) | $k_x$ = 5, $r \ge 0$ | S3 chỉ tốt hơn chút (21.4 cm), ngã 14 % | Không |
| 02/12 | `ppo_20261202_143429` | Thưởng chống rung `env_vib` | Suy giảm, ngã 6 % → 44 % | Không |
| 02/12 | `ppo_20261202_151044` | Thưởng `env_band`, giảm nhiễu thăm dò | Số lần răng va qua khe giảm một nửa, nhưng mất ổn định, ngã 44 % | Không |
| 07/12 | `ppo_20261207_141352` (25cfeb66) | Không độ rơ, trọng tâm ±20 % | Đạt hết trừ S4 khi không có độ rơ | Chờ xử lý độ rơ |

Ghi chú đầy đủ: `sim_mujoco/nn/models/HISTORY.md`.

## A8. Kết quả trên xe thật

### A8.1 PID
Tính trên đoạn xe chạy liên tục dài nhất của mỗi log, bỏ 2 s đầu và 1 s cuối.

| Log | Thời gian | Điều kiện | Độ lệch chuẩn góc | Lệch lớn nhất so với góc đặt |
|---|---|---|---|---|
| 27/11, 19:36 | 88 s | Chỉ PID góc, chưa có vòng vị trí | 1.33° | 6.8° |
| 29/11, 20:33 | 189 s | Có vòng vị trí, điểm đặt 0 | 1.48° | 8.0° |
| **29/11, 20:40** | 74 s | Có vòng vị trí, đứng yên | **0.60°** | **1.8°** |
| 29/11, 20:44 | 161 s | Đổi vị trí đặt 8 lần trong ±0.4 m | 1.45° | 3.5° |
| 29/11, 21:05 | 154 s | Đổi vị trí đặt 7 lần trong ±0.4 m | 1.35° | 4.3° |
| 01/12, 01:13 | 257 s | Đổi vị trí đặt 4 lần trong ±0.3 m | 1.27° | 3.4° |

- **Giữ vị trí tốt nhất** (29/11, 20:40): xe ở trong khoảng −2.1 đến +4.0 cm suốt 74 s, sai số hiệu dụng 1.2 cm.
- **Đổi vị trí** (29/11, 21:05): sau 6 s kể từ lúc đổi, sai lệch trung bình từng lần từ 0 đến 9.9 cm, trung bình 5.0 cm. Có lúc xe dính ở một chỗ rồi mới chạy tiếp.
- Khi đứng, xe tự dao động ở khoảng 3 Hz.

### A8.2 Tự chỉnh PID góc
Chương trình thử tăng/giảm từng hệ số, mỗi bộ đo 4 s, giữ bộ nào xe ít rung hơn.

| Ngày | Bộ đầu (Kp / Ki / Kd) | Độ lệch chuẩn góc | Bộ tốt nhất | Độ lệch chuẩn góc |
|---|---|---|---|---|
| 26/11, 22:31 | 20 / 300 / 0.1 | 3.96° | 28.8 / 300 / 0.105 | 0.68° |
| 27/11, 20:41 | 36 / 336 / 0 | 0.70° | 62.2 / 336 / 0.005 | 0.22° |
| 29/11, 20:37 | 40 / 600 / 0.1 | 0.90° | 57.6 / 500 / 0.083 | 0.46° |

Đo lại cùng một bộ có thể lệch tới gần 2 lần, tức 4 s là quá ngắn để so các bộ gần nhau. Firmware hiện dùng 40 / 600 / 0.

### A8.3 Mạng nơ-ron
- **02/12 (quan sát, không có log):** xe chạy về một chiều rất mượt, nhưng đứng giữ vị trí thì rung.
- Lần thử 01/12 ban đầu tưởng là chạy mạng. Kiểm tra log cho thấy xe ở chế độ PID suốt 257 s, nên **không dùng làm kết quả của mạng**.
- Chưa có log CSV nào ở chế độ mạng nơ-ron, nên **chưa thể so sánh định lượng mạng với PID trên xe thật**.

## A9. Sự cố và bài học

| Vấn đề | Nguyên nhân | Cách xử lý |
|---|---|---|
| Xe dễ ngã lúc khởi động (trong mô phỏng) | Lúc bật nguồn, thời gian giữ 0.5 s bị bỏ qua. Động cơ chạy khi Kalman còn tin gia tốc kế (K₀ = 0.5) | Đếm 0.5 s từ sau hiệu chuẩn. Ngã giảm từ 6/8 lần (thả ở 0° hoặc 3°) xuống 0/32 |
| Thông số mô phỏng ban đầu sai xa | Đoán khối lượng và trọng tâm | Cân, đo xe thật rồi khớp với log |
| Mạng bắt chước PID bị PPO làm hỏng ngay | Mạng dựa quá nhiều vào hai lệnh cũ | Thêm nhiễu vào hai đầu vào đó khi huấn luyện |
| PPO làm xe ngã nhiều hơn khi tăng $k_x$ | Thưởng mỗi bước âm, ngã sớm lại "lợi" hơn đứng lâu | Chặn thưởng không dưới 0 |
| Keil báo lỗi L6047U | Bản miễn phí giới hạn 32 KB | Đổi tối ưu `-O3` → `-Oz` |
| Thử mạng trên xe nhưng thực ra chạy PID | Firmware luôn khởi động ở chế độ 3 | Thêm `BOOT_TEST_NN`; luôn kiểm tra chế độ trong log |
| Rung khi mạng giữ vị trí | Nhiều khả năng: duty đổi chiều khoảng 45 lần/s, mỗi lần PWM nhảy ±60 % do bù vùng chết, đá răng hộp số qua khe rơ | Thả trôi động cơ khi duty dưới 4 % (`NN_COAST_PCT`). Mô phỏng: rung 16.5 → 9.7 °/s. Chờ thử trên xe |
| Hai lần train chống rung thất bại | Nhiễu thăm dò của PPO tự làm duty đổi dấu, mạng né bằng cách trôi về một phía | Giảm nhiễu thăm dò; PPO vẫn chưa ổn định |
| Chỉ số rung không thấy rung 11 Hz | Chỉ đo dải 1–10 Hz | Chưa sửa |

**Bài học chung:**
- Mô phỏng chạy đúng code firmware giúp phát hiện lỗi thật (như lỗi khởi động) trước khi lên xe.
- Mô phỏng chỉ đáng tin khi có số đo thật: cân nặng, trọng tâm, độ rơ, vùng chết.
- Độ rơ hộp số và vùng chết động cơ ảnh hưởng tới kết quả nhiều hơn việc chỉnh hệ số điều khiển.
- Không kết luận chỉ bằng quan sát: luôn có log và kiểm tra log đúng chế độ.

## A10. Việc còn mở

1. Build và nạp bản có `NN_COAST_PCT`, ghi log mạng nơ-ron đầu tiên: 30 s đứng yên + 30 s chạy.
2. Đo lại độ rơ hộp số, quyết định sửa cơ khí hay train lại với độ rơ. Mạng 07/12 chỉ nên nạp khi độ rơ dưới khoảng 0.6°.
3. Đo lại vùng chết từng động cơ, cả hai chiều, xe đặt trên sàn.
4. Đo thời gian chạy mạng trên xe (`g_nn_us_max`, `g_isr_us_max`).
5. Cân nhắc thêm đầu vào thứ 9 (tích phân sai số vị trí) để đạt S3 và S4.
6. Mở rộng chỉ số rung trong bộ đánh giá lên trên 10 Hz.
7. Thống nhất bán kính bánh: firmware dùng 33 mm, mô phỏng dùng 32.5 mm.

**Tư liệu còn thiếu cho báo cáo:**
- Ảnh xe, bản vẽ cơ khí và sơ đồ mạch của phiên bản động cơ DC.
- Mô hình toán với thông số của xe thật (mục A3).
- Chi tiết giai đoạn 12–25/11 (mục B chỉ dựng lại được từ ngày của file).
- Log mạng nơ-ron trên xe thật.

## A11. Tài liệu tham khảo
1. University of Michigan, *Inverted Pendulum: System Modeling*, Control Tutorials for MATLAB and Simulink. https://ctms.engin.umich.edu/CTMS/index.php?example=InvertedPendulum&section=SystemModeling
2. *Stable-Baselines3 – Changelog*. https://stable-baselines3.readthedocs.io/en/master/misc/changelog.html
3. Kernbach và cộng sự, 2026 (huấn luyện trước mạng giá trị khi PPO khởi tạo từ học bắt chước). https://arxiv.org/abs/2602.23804
4. Fan và cộng sự (khởi tạo PPO từ chính sách có sẵn). https://arxiv.org/abs/2510.12363v2
5. Nghiên cứu khoảng cách mô phỏng – thực tế trên xe hai bánh, 2025. https://arxiv.org/html/2507.23445v1
6. *upkie/ppo_balancer* (PPO cho robot hai bánh). https://github.com/upkie/ppo_balancer

---

# PHẦN B – NHẬT KÝ THỰC HIỆN

### 12–25/11/2026 – Chuyển sang phần cứng mới
*(Dựng lại từ ngày của file, cần bổ sung chi tiết.)*
- 12/11: project thử động cơ `test_motor` trên STM32F103.
- 13/11: tạo project `testNewBrain` trên STM32F407. Khoảng 16/11 thử LED trên kit mới.
- 22/11: có cầu nối ESP32 và app PC bản đầu.
- 25/11: mô phỏng MuJoCo bản đầu, thông số còn đoán. PID động cơ lên 90 % sau 16–26 ms. Bài cân bằng đổ cả 48/48 tổ hợp khối lượng – trọng tâm. Nếu cho góc lý tưởng (không nhiễu) thì đứng được, nhưng lệch góc đặt 0.5° hoặc bị đẩy nhẹ là đổ, vì chưa có vòng tốc độ xe.

### 26/11/2026 – Cân bằng lần đầu, chỉnh PID từ máy tính
- Log cân bằng sớm nhất còn lưu: 20:38; xe còn ngã.
- Đo tốc độ tối đa hai động cơ: khoảng 115–120 rpm.
- Thêm lệnh từ PC xuống STM32 và chức năng tự chỉnh PID góc. Sau lần chỉnh cuối ngày, độ lệch chuẩn góc giảm từ 3.96° xuống 0.68°.

### 27/11/2026 – Gom PWM về TIM1, đưa dự án lên GitHub
- Hai động cơ dùng chung TIM1 (2 kênh). Thêm thanh kéo góc đặt. Làm mô hình toán con lắc ngược.
- Xe đứng liên tục 88 s chỉ với PID góc.
- Dựng kho mã nguồn và tài liệu, đưa lên GitHub. Chuyển mật khẩu WiFi ra file riêng không đưa lên kho.

### 28/11/2026 – Encoder x4, vòng vị trí
- Encoder giải mã x4, tính vị trí và tốc độ xe. Thêm vòng PID vị trí bên ngoài PID góc.
- App PC: đồ thị vị trí, đường góc đặt, thanh kéo vị trí, nút đặt mốc 0.
- Hệ số 8 / 0.5 / 20 chọn từ 15 bộ thử trong mô phỏng: bước 0.3 m ổn định sau khoảng 5 s, vọt lố khoảng 1.5 cm.
- Sửa mô phỏng cho khớp cấu hình TIM1 mới.

### 29/11/2026 – Thu dữ liệu xe thật, khớp mô phỏng
- Gửi thêm tốc độ nghiêng lên PC; CSV có đủ 8 đại lượng cần cho mạng nơ-ron.
- Chạy xe thật, đổi vị trí đặt nhiều lần (các log 20:33 đến 21:05).
- Ghi nhận hộp số rơ khoảng 1°. Đưa độ rơ, nhiễu, ma sát lăn và khe gạch vào mô phỏng, khớp thông số với log.
- Mô hình cho thấy vùng chết 60 % chủ yếu do điện cảm động cơ; hiện tượng xe dính chưa giải thích được.

### 30/11/2026 – Đo xe, sửa lỗi khởi động, xây dựng mạng nơ-ron
- Cân xe: 720 g, trọng tâm 2.5 cm. Khớp lại mô phỏng theo số đo.
- Phát hiện và sửa lỗi động cơ chạy quá sớm lúc bật nguồn.
- Lập kế hoạch 14 đầu việc cho mạng nơ-ron. Thử nhanh và chọn chu kỳ mạng 5 ms.
- Làm xong firmware chế độ mạng, môi trường train, BC, PPO (61 phút), xuất C, bộ đánh giá.
- Kết quả mô phỏng: rung 4.6 °/s so với 13.3 của PID, ngã 12 % so với 46 %. Trượt bài đi tới điểm đặt (S3).

### 01/12/2026 – Nạp mạng lên xe
- Nạp mạng 30/11 để thử, dù chưa đạt đủ tiêu chí. Gặp giới hạn 32 KB của Keil, xử lý bằng `-Oz`.
- Lần thử đầu: log cho thấy xe vẫn chạy PID. Thêm `BOOT_TEST_NN` để bật nguồn là chạy mạng.
- Train lại với hệ số thưởng vị trí lớn hơn: lần một hỏng do thưởng âm; lần hai chỉ cải thiện chút (lệch 24.1 → 21.4 cm), không thay mạng cũ.

### 02/12/2026 – Xe rung khi giữ vị trí
- Quan sát trên xe: chạy một chiều mượt, giữ vị trí thì rung.
- Mô phỏng cho thấy nhiều khả năng do độ rơ cộng với bù vùng chết làm PWM nhảy ±60 %.
- Quyết định: dao động ±10 cm và ±1.5° quanh điểm đặt là chấp nhận được; sai số 5 cm tính theo vị trí trung bình.
- Train hai lần với thưởng chống rung, cả hai suy giảm, không dùng.
- Thêm `NN_COAST_PCT` 4 % vào firmware: rung trong mô phỏng giảm từ 16.5 xuống 9.7 °/s. Chờ nạp thử.
- Từ ngày này, mỗi lần train đều lưu lại phiên bản kèm ghi chú.

### 07/12/2026 – Train mạng không độ rơ
- Train theo điều kiện: bỏ độ rơ, khối lượng ±10 %, trọng tâm ±20 %. PPO mất 3.7 giờ.
- Không độ rơ: đạt mọi bài trừ S4 (lệch vị trí 1.4 cm, ngã 4 %).
- Có độ rơ 1°: rung mạnh 21.9 °/s, có thể làm hỏng hộp số, nên chưa nạp.

### 11/12/2026 – Lập file báo cáo
- Tổng hợp toàn bộ quá trình vào file này. Từ nay mỗi buổi làm việc đều ghi tiếp vào đây.
- Tính lại thống kê từ các log xe thật (mục A8).
- Đẩy toàn bộ mã nguồn lên GitHub (33 commit từ 30/11 đến nay). Kho đang ở chế độ công khai; đã kiểm tra không lộ mật khẩu WiFi.
- Đưa cả file báo cáo này lên GitHub, ở gốc kho (`BAO_CAO_DO_AN.md`).
