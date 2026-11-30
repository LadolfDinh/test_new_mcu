"""Giả lập ESP32 + STM32 ngay trên máy tính để thử giao diện khi chưa có phần cứng.

Chạy 2 cửa sổ dòng lệnh:
    python sim_esp32.py
    python app.py --esp-ip 127.0.0.1
    python sim_esp32.py --mode 4        # giả lập STM32 đang ở chế độ NN (TEST_NN)

Giả lập đúng giao thức thật: beacon, HELLO, PING/PONG, khung AA 55 ... 500 khung/s.
"""
from __future__ import annotations

import math
import random
import socket
import struct
import time

from protocol import (BEACON, CMD_GET_PARAMS, CMD_SET_BAL, CMD_SET_RPM, CMD_SET_SP, CMD_SET_X, CMD_ZERO_X, CTRL_TS,
                      FRAME_TYPES, TYPE_PARAMS, UDP_PORT_ESP, UDP_PORT_PC, build_frame, crc8)

STATE_FMT = FRAME_TYPES[0x01][0]
PARAMS_FMT = FRAME_TYPES[TYPE_PARAMS][0]
WHEEL_R = 0.033          # m - như WHEEL_RADIUS_M trong main.c


def parse_cmds(data: bytes) -> list[tuple[int, bytes]]:
    """Tách các lệnh PC -> STM32 (AA 55 type len payload crc) trong 1 gói UDP, bỏ khung sai CRC."""
    out, i = [], 0
    while i + 5 <= len(data):
        if data[i] != 0xAA or data[i + 1] != 0x55:
            i += 1
            continue
        n = data[i + 3]
        end = i + 4 + n + 1
        if end > len(data):
            break
        if crc8(data[i + 2:end - 1]) == data[end - 1]:
            out.append((data[i + 2], data[i + 4:end - 1]))
            i = end
        else:
            i += 1
    return out


def parse_set_x(data: bytes) -> float | None:
    """Lệnh 0x14 từ PC -> vị trí đặt (m); không phải lệnh 0x14 hợp lệ -> None."""
    for t, p in parse_cmds(data):
        if t == CMD_SET_X and len(p) == 4:
            return struct.unpack("<f", p)[0]
    return None


def main(mode: int = 3) -> None:
    """mode: che do STM32 gia lap trong bit4-6 cua status (3 = can bang, 4 = NN)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", UDP_PORT_ESP))
    sock.setblocking(False)
    client = None
    tick = 0
    t0 = time.perf_counter()
    last_beacon = 0.0
    rpm1 = rpm2 = 0.0
    x = v = x_ref = 0.0
    n_cmd = n_zero = 0
    bal = [40.0, 600.0, 0.0, 0.0]          # kp, ki, kd, góc đặt - như mặc định main.c

    def send_params(addr) -> None:
        sock.sendto(build_frame(TYPE_PARAMS, struct.pack(PARAMS_FMT, *bal, 2.0, 25.0, 0.99,
                                                         n_cmd % 256, n_zero % 256)), addr)
    print(f"Gia lap ESP32 tren 127.0.0.1:{UDP_PORT_ESP} - Ctrl+C de thoat")

    while True:
        now = time.perf_counter()
        if now - last_beacon >= 1.0:
            last_beacon = now
            sock.sendto(BEACON, ("127.0.0.1", UDP_PORT_PC))

        try:
            while True:
                data, addr = sock.recvfrom(1024)
                if data.startswith(b"HELLO"):
                    if client != addr:
                        print("PC ket noi:", addr)
                    client = addr
                elif data.startswith(b"PING"):
                    sock.sendto(b"PONG" + data[4:], addr)
                else:
                    for t, p in parse_cmds(data):          # giống Cmd_Handle trong main.c
                        if t == CMD_SET_X and len(p) == 4:
                            xr = struct.unpack("<f", p)[0]
                            if not math.isfinite(xr):
                                continue
                            x_ref = max(-2.0, min(2.0, xr))  # kẹp như POS_REF_MAX_M
                        elif t == CMD_ZERO_X and not p:     # mốc mới: vị trí hiện tại -> x = 0, x đặt = 0
                            x = x_ref = 0.0
                            n_zero += 1
                        elif t == CMD_SET_BAL and len(p) == 16:
                            bal = list(struct.unpack("<4f", p))
                        elif t == CMD_SET_SP and len(p) == 4:
                            bal[3] = struct.unpack("<f", p)[0]
                        elif not ((t == CMD_GET_PARAMS and not p) or (t == CMD_SET_RPM and len(p) == 4)):
                            continue                       # lệnh lạ / sai độ dài: STM32 đếm g_cmd_bad
                        n_cmd += 1                         # = g_cmd_ok
                        if t not in (CMD_SET_X, CMD_SET_RPM):
                            send_params(addr)              # STM32 đặt s_params_pending = xác nhận
        except (BlockingIOError, ConnectionResetError):
            pass

        # sinh khung đúng nhịp 2 ms
        while (tick + 1) * CTRL_TS <= now - t0:
            tick += 1
            t = tick * CTRL_TS
            # vị trí bám x đặt (bậc 2, wn 1.5 rad/s, zeta 0.9); muốn tăng tốc thì phải nghiêng theo
            acc = 2.25 * max(-0.3, min(0.3, x_ref - x)) - 2.7 * v
            v += acc * CTRL_TS
            x += v * CTRL_TS
            ang_ref = math.degrees(acc / 9.81)
            angle = ang_ref + 1.0 * math.sin(2 * math.pi * 0.8 * t) + 0.3 * math.sin(2 * math.pi * 3.1 * t) \
                + random.gauss(0, 0.05)
            gyro = 1.0 * 2 * math.pi * 0.8 * math.cos(2 * math.pi * 0.8 * t) \
                + 0.3 * 2 * math.pi * 3.1 * math.cos(2 * math.pi * 3.1 * t) \
                + random.gauss(0, 0.1)                                     # = dθ/dt của dao động trên (độ/s)
            ref = v / (2 * math.pi * WHEEL_R) * 60.0 + 23.0 * math.radians(angle - ang_ref) * 9.549 * 3.0
            rpm1 += 0.15 * (ref - rpm1) + random.gauss(0, 1.5)
            rpm2 += 0.12 * (ref - rpm2) + random.gauss(0, 1.5)
            d1, d2 = int(0.8 * ref * 100), int(0.8 * ref * 100)
            payload = struct.pack(STATE_FMT, tick, angle, ref, rpm1, rpm2,
                                  max(-9500, min(9500, d1)), max(-9500, min(9500, d2)),
                                  0x01 | 0x08 | ((mode & 0x07) << 4), n_cmd % 256,
                                  x, v, x_ref, ang_ref, gyro)
            if client:
                sock.sendto(build_frame(0x01, payload), client)
        time.sleep(0.0005)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", type=int, default=3, choices=range(8), help="che do gia lap: 3 can bang, 4 NN")
    try:
        main(ap.parse_args().mode)
    except KeyboardInterrupt:
        pass
