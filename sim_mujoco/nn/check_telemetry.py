# -*- coding: utf-8 -*-
"""
Kiem khung telemetry 0x01 THAT cua firmware mo phong bang pc_monitor/protocol.py (task R8-01, Contract C8).
  cd sim_mujoco && python -m nn.check_telemetry [ten_ca ...]
hal_stub.h giu lai khung TX cuoi trong sim_tx_buf / sim_tx_len (HAL_UART_Transmit_DMA).
"""
from __future__ import annotations

import ctypes
import struct
import sys
from typing import Any, Callable

from nn import common
from nn.check_firmware_nn import nn_sim, test_header_dir
from sim_fw import FwSim

sys.path.insert(0, str(common.REPO / 'pc_monitor'))
import protocol  # noqa: E402

U8 = ctypes.c_uint8


def last_frame(s: FwSim) -> tuple[bytes, list[dict[str, Any]], int]:
    n = ctypes.c_uint16.in_dll(s.fw.lib, 'sim_tx_len').value
    raw = bytes((ctypes.c_uint8 * 128).in_dll(s.fw.lib, 'sim_tx_buf')[:n])
    frames, bad = protocol.parse_frames(raw)
    return raw, frames, bad


def next_state_frame(s: FwSim, max_ticks: int = 50) -> tuple[bytes, dict[str, Any] | None, int]:
    """Chay tung ngat toi khi firmware gui 1 khung trang thai 0x01 moi."""
    ctypes.c_uint16.in_dll(s.fw.lib, 'sim_tx_len').value = 0
    for _ in range(max_ticks):
        k = len(s.log['t'])
        while len(s.log['t']) == k:
            if s.nn_pending:
                s.apply_nn(0.0)
            else:
                s.step()
        raw, frames, bad = last_frame(s)
        st = [f for f in frames if f['type'] == protocol.TYPE_STATE]
        if st or bad:
            return raw, (st[0] if st else None), bad
    return b'', None, 0


def show(name: str, raw: bytes, f: dict[str, Any] | None, bad: int) -> dict[str, Any]:
    st = protocol.decode_status(f['status']) if f else {}
    plen = raw[3] if len(raw) > 3 else -1             # payload; ca khung = AA 55 type len + payload + CRC
    print(f"  {name}: mode={st.get('mode')} ({protocol.MODE_NAMES.get(st.get('mode'), '?')}) armed={int(st.get('armed', 0))} "
          f"fault={st.get('fault')} ({protocol.FAULT_NAMES.get(st.get('fault'), '?')}) len={len(raw)} (payload {plen}) "
          f"crc={'ok' if f and not bad else 'LOI'} status=0x{f['status'] if f else 0:02x}")
    return st


def case_mode4() -> bool:
    """TEST_NN (mo hinh hop le), theta0 0, sau khi arm: khung 0x01 51 byte (payload 46), CRC dung, mode = 4, armed = 1."""
    s = FwSim(seed=0, theta0_deg=0.0, mode=4, lib_tag='safetytest', inc_dir=test_header_dir(True))
    s.wait_armed()
    raw, f, bad = next_state_frame(s)
    st = show('mode4', raw, f, bad)
    return (f is not None and bad == 0 and len(raw) == 51 and raw[3] == 46 and st['mode'] == 4 and st['armed'] and st['fault'] == 0
            and f['status'] & 0x80 == 0)


def case_nan_fault() -> bool:
    """Ep lenh NaN (nn_ext) -> khung sau co fault = 3 (NN), armed = 0, mode van 4."""
    s = nn_sim(seed=11)
    for _ in range(5):
        s.step_to_nn(1.0)
        s.apply_nn(0.3)
    s.step_to_nn(1.0)
    s.apply_nn(float('nan'))
    raw, f, bad = next_state_frame(s)
    st = show('nan_fault', raw, f, bad)
    return f is not None and bad == 0 and st['fault'] == 3 and not st['armed'] and st['mode'] == 4


def case_mode3_unchanged() -> bool:
    """TEST_BALANCE: byte status y nhu truoc (mode 3 -> bit6 = 0) -> app cu van hieu."""
    s = FwSim(seed=0, theta0_deg=0.0, mode=3)
    s.wait_armed()
    raw, f, bad = next_state_frame(s)
    st = show('mode3', raw, f, bad)
    old = 0x01 | (0 << 1) | 0x08 | (3 << 4)          # cach dong goi cu (mode & 0x03)
    return f is not None and bad == 0 and st['mode'] == 3 and f['status'] == old


def case_frame_size() -> bool:
    """Khung 0x01 van 51 byte = 4 (AA 55 type len) + 46 payload + 1 CRC: dinh dang protocol.py khong doi."""
    fmt = protocol.FRAME_TYPES[protocol.TYPE_STATE][0]
    n = struct.calcsize(fmt)
    print(f'  frame_size: {fmt} -> payload {n} byte, ca khung {n + 5} byte')
    return fmt == '<IffffhhBB5f' and n + 5 == 51


CASES: dict[str, Callable[[], bool]] = {
    'mode4': case_mode4,
    'nan_fault': case_nan_fault,
    'mode3_unchanged': case_mode3_unchanged,
    'frame_size': case_frame_size,
}


def main() -> int:
    names = [a for a in sys.argv[1:] if not a.startswith('--')] or list(CASES)
    ok = 0
    for n in names:
        r = bool(CASES[n]())
        ok += r
        print(('OK  ' if r else 'FAIL') + ' ' + n, flush=True)
    print(f'{ok}/{len(names)} OK')
    return 0 if ok == len(names) else 1


if __name__ == '__main__':
    sys.exit(main())
