# -*- coding: utf-8 -*-
"""
Tham so mo phong xe 2 banh tu can bang.

- Phan "DIEU KHIEN" chep NGUYEN tu testNewBrain/Core/Src/main.c (ban 25/11/2026).
  Sua code STM32 thi sua ca o day cho khop.
- Phan "CO KHI" / "DONG CO" / nhieu: KHOP voi log xe that robot_20261129_210551.csv (29/11/2026) bang
  fit_real.py; khoi luong + trong tam gioi han +-10 % quanh so do 30/11/2026.
  Cac gia tri ghi "(khop)" la ket qua toi uu, khong phai do truc tiep.
"""
import math

# ======================= CO KHI (UOC LUONG - sua khi do duoc) =======================
# Do 30/11/2026 (sai so ~10 %): ca xe 720 g, trong tam ca xe cach truc banh 2.5 cm
# -> than = 0.72 - 2*0.035 = 0.65 kg, trong tam than = 0.025*0.72/0.65 = 2.77 cm (banh co trong tam tai truc)
BODY_MASS      = 0.648   # kg  : (khop, do 0.65) toan bo xe TRU 2 banh (khung, pin, mach, 2 dong co)
COM_HEIGHT     = 0.0274  # m   : (khop, do 0.0277) trong tam THAN XE tinh tu TRUC BANH (khong phai tu mat dat)
COM_X_OFFSET   = 0.0     # m   : trong tam lech ve truoc (+) so voi truc banh khi xe dung thang
BODY_SIZE      = (0.08, 0.16, 0.22)   # m (truoc-sau, ngang, cao): chi de tinh quan tinh + ve
BODY_IYY       = 0.00086 # kg.m^2: (khop) quan tinh doc qua trong tam; None = tinh tu BODY_SIZE (hop dac)
WHEEL_RADIUS   = 0.0325  # m   : banh 65 mm
WHEEL_WIDTH    = 0.026   # m
WHEEL_MASS     = 0.035   # kg / banh
WHEEL_TRACK    = 0.18    # m   : khoang cach 2 banh
IMU_HEIGHT     = 0.08    # m   : MPU6050 cao hon truc banh bao nhieu
GROUND_FRICTION = 0.98

# ======================= DONG CO JGA25-370 1:45 + L298N (UOC LUONG) =======================
# Tu thong so nha san xuat: 12 V, 130 rpm khong tai, dong ket ~1 A.
# Kiem tra: qua L298N (sut ~2 V) khong tai ~105 rpm -> khop chu thich trong main.c (~11 rad/s)
V_BATT        = 12.0     # V   (khop) nguon cap L298N
L298_DROP     = 2.0      # V   sut ap 2 transistor L298N khi dan
DIODE_DROP    = 1.4      # V   2 diode xa khi tat (fast decay)
MOTOR_R       = 12.9     # ohm (khop)
MOTOR_L       = 4.5e-3   # H   (khop) dong gan lien tuc o 10 kHz -> L298N xa nhanh tao vung chet ~59 %
                         #     (xe that do duoc 60 %: MOTORx_DEADZONE_PCT). Ban cu 0.3 mH chi cho ~19 %
MOTOR_KE      = 0.01845  # V.s/rad (= Kt, N.m/A) phia truc dong co
GEAR_RATIO    = 45.0
GEAR_EFF      = 0.80     # hieu suat hop so
GEAR_FRICTION = 0.040    # N.m (khop) ma sat Coulomb hop so quy ve truc banh
ROTOR_INERTIA_OUT = 1.2e-3  # kg.m^2 (khop) quan tinh rotor quy ve truc banh (J_rotor * 45^2)
PWM_FREQ      = 10000.0  # Hz  TIM1/TIM8: PSC 1, ARR 8399 -> 10 kHz
WHEEL_TORQUE_SCALE_L = 1.0  # he so momen rieng banh trai (dong co 1) - mo phong 2 dong co/hop so khong giong nhau
WHEEL_TORQUE_SCALE_R = 1.0  # banh phai (dong co 2); train mang no-ron lay ngau nhien 0.9..1.1

# ======================= DO RO HOP SO + MAT SAN =======================
# Do ro (29/11/2026, nguoi dung do tren xe that): dong co phai quay ~1 do (o truc ra) thi banh moi nhan luc.
# Mo hinh: khop 'wheel_x' = phia dong co + hop so (encoder, momen dong co, ma sat hop so);
# khop 'play_x' = banh xoay tu do trong khe +-BACKLASH_DEG/2 so voi truc ra, cham dau khe moi truyen luc.
# GIU BAT cho toi khi nguoi dung bao da xu ly xong (hoac khong xu ly duoc) do ro.
BACKLASH_DEG     = 1.0     # do  : tong khe ho tai truc ra hop so (0 = mo hinh cu, khong do ro)
BACKLASH_TC      = 0.002   # s   : hang so thoi gian khi rang ban vao nhau (solreflimit, >= 2*SIM_DT)
WHEEL_BEARING_FRICTION = 0.002  # N.m : ma sat o banh (phia sau khe ho, banh quay tu do trong khe)
ROLL_FRICTION    = 0.0017  # m   : (khop) ma sat lan banh-san (canh tay don luc phap tuyen, MuJoCo condim 6)
TORQUE_NOISE_NM  = 0.026   # N.m : (khop) nhieu momen rms moi banh (rang hop so khong deu, mat san gon), doc lap 2 banh
TORQUE_NOISE_HZ  = 20.0    # Hz  : bang thong nhieu momen (loc bac 1)
# Khe gach (san nha nguoi dung: gach 30x30 cm, xe chay VUONG GOC khe -> 2 banh vao khe cung luc).
# Banh trong khe rong w phai lan qua mep moi ra duoc: luc ngang giu banh = N*(w/2 - |u|)/r (u: lech tam khe),
# lon nhat N*w/(2r) ngay giua khe, = 0 khi tam banh len toi mep.
# KIEM TRA 29/11: mo hinh mep cung nay (ke ca w hieu dung 12-30 mm) KHONG tai tao duoc hien tuong xe "dinh"
# nhieu giay o 1 vi tri trong log: vong PI goc + PI dong co tich phan va day banh qua mep. Vi tri dinh trong log
# (-0.34, -0.16, +0.05, +0.21 m) cung khong cach nhau 0.30 m; +0.05 va -0.156 cach nhau dung 1 chu vi banh
# (0.207 m) -> nghi them diem nang trong hop so moi vong banh. Chua mo hinh hoa phan nay.
SEAM_PITCH_M     = 0.30    # m   : khoang cach 2 khe theo huong xe chay (0 = san phang)
SEAM_OFFSET_M    = 0.0     # m   : vi tri 1 khe (toa do x the gioi cua mo phong) - chua biet
SEAM_WIDTH_M     = 0.004   # m   : be rong khe (GIA DINH 4 mm, khe gach thuong 2-5 mm; chua do)

# ======================= MPU6050 =======================
ACCEL_LSB_PER_G   = 8192.0   # +-4 g
GYRO_LSB_PER_DPS  = 65.5     # +-500 do/s
MPU_DLPF_HZ       = 44.0     # CONFIG = 0x03
MPU_RATE_HZ       = 1000.0   # SMPLRT_DIV = 0
ACC_NOISE_G       = 0.004    # nhieu trang gia toc ke luc dong co dung (g, rms tai 1 kHz)
GYRO_NOISE_DPS    = 0.10     # nhieu gyro (do/s rms tai 1 kHz)
VIB_ACC_NOISE_G   = 0.0069   # (khop) rung them khi dong co chay (g rms) - them vao khi armed
VIB_GYRO_NOISE_DPS = 9.7     # (khop) do/s rms truoc DLPF 44 Hz -> khop nhieu gyro 25-250 Hz cua xe that
GYRO_BIAS_DPS     = 1.5      # offset gyro that (Kalman phai tu uoc luong)
MOUNT_ERR_DEG     = -0.43    # (khop) cam bien gan lech so voi than xe (do) -> goc dat trung binh -0.43 do

# ======================= DIEU KHIEN (CHEP TU main.c) =======================
CTRL_TS          = 0.002
SPEED_WIN        = 5
SPEED_LPF_ALPHA  = 0.5
ENC_PPR, ENC_DECODE = 11.0, 2.0
COUNTS_PER_REV   = ENC_PPR * ENC_DECODE * GEAR_RATIO      # 990
RADPS_TO_RPM     = 9.54929659
RAD_TO_DEG       = 57.2957795

DUTY_MAX_PCT        = 99.0
MOTOR1_DEADZONE_PCT = 0.0
MOTOR2_DEADZONE_PCT = 0.0

USE_KALMAN     = True
GYRO_ACC_ALPHA = 0.98
KF_TAU_S       = 0.40
KF_BIAS_TAU_S  = 20.0
KF_R_MARGIN    = 4.0
KF_R_MIN_DEG2  = 0.01
KF_GATE_DEG    = 15.0
KF_GATE_MAX_RUN = 25
GYRO_CAL_SAMPLES = 500

FALL_ANGLE_DEG   = 30.0
AUTO_ARM_HOLD_S  = 0.5      # AUTO_ARM_HOLD_MS: tu 30/11/2026 ap dung ca luc bat nguon (truoc do t_ok = 0 -> chay ngay)
ANGLE_OFFSET_DEG = 0.0
BAL_SETPOINT_DEG = 0.0

BAL_KP, BAL_KI, BAL_KD = 15.0, 290.0, 0.05
BAL_D_ALPHA, BAL_KAW   = 1.0, 5.0
BAL_SPEED_LIMIT        = 12.0     # rad/s

MOT_KP, MOT_KI, MOT_KD = 1.0, 18.0, 0.0
MOT_KFF, MOT_D_ALPHA, MOT_KAW = 0.99, 0.3, 10.0
RPM_REF_MAX = 130.0

# ======================= MO PHONG =======================
SIM_DT = 0.0005          # buoc vat ly 0.5 ms (4 buoc / chu ky dieu khien)
ISR_DELAY_STEPS = 1      # duty moi ra L298N tre ~0.5 ms sau dau chu ky (doc I2C ~0.45 ms)


def as_dict():
    return {k: v for k, v in globals().items() if k.isupper()}
