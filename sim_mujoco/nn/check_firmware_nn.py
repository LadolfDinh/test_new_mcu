# -*- coding: utf-8 -*-
"""
Kiem tra phan mang no-ron trong main.c bang mo phong (code C that). Python chi lam "oracle" (tinh lai cong thuc
Contract C1 bang float32 de so) - khong phai nguon quan sat cua pipeline.
Chay: cd sim_mujoco && python -m nn.check_firmware_nn [--list] [ten_ca ...]
"""
from __future__ import annotations

import sys
from typing import Callable

import numpy as np

from nn import common
from sim_fw import FwSim

F32 = np.float32
FC = common.fw_constants().require(['NN_DIV', 'NN_OBS_CLIP', 'NN_SC_ANGLE_DEG', 'NN_SC_GYRO_DPS', 'NN_SC_V_MPS',
                                    'NN_X_CLAMP_M', 'NN_SC_DW_RPM', 'NN_V_CMD_MAX_MPS', 'POS_REF_MAX_M', 'DUTY_MAX_PCT'])
NN_DIV = int(FC['NN_DIV'])


# ------------------------------ tien ich ------------------------------
def ticks(s: FwSim, n: int, cb: Callable[[int], None] | None = None) -> None:
    """Chay n ngat TIM6 (moi ngat goi cb(chi so))."""
    k0 = len(s.log['t'])
    seen = k0
    while len(s.log['t']) < k0 + n:
        s.step()
        if len(s.log['t']) != seen:
            seen = len(s.log['t'])
            if cb:
                cb(seen - k0 - 1)


def snap(s: FwSim) -> dict:
    g = s.fw.get
    v = {k: F32(g(k)) for k in ('g_angle_deg', 'g_bal_setpoint_deg', 'g_gyro_dps', 'g_v_mps', 'g_x_m', 'g_x_ref_m',
                                'g_rpm1', 'g_rpm2', 'g_v_cmd_mps', 'g_nn_teacher_u')}
    v['obs'] = s.nn_obs()
    return v


def clampf(x, lo, hi):
    return F32(min(max(F32(x), F32(lo)), F32(hi)))


def oracle(v: dict, a1, a2, v_eff) -> np.ndarray:
    c = F32(FC['NN_OBS_CLIP'])
    ex = clampf(v['g_x_m'] - v['g_x_ref_m'], -FC['NN_X_CLAMP_M'], FC['NN_X_CLAMP_M'])
    raw = [(v['g_angle_deg'] - v['g_bal_setpoint_deg']) / F32(FC['NN_SC_ANGLE_DEG']),
           v['g_gyro_dps'] / F32(FC['NN_SC_GYRO_DPS']), v['g_v_mps'] / F32(FC['NN_SC_V_MPS']),
           ex / F32(FC['NN_X_CLAMP_M']), (v['g_rpm1'] - v['g_rpm2']) / F32(FC['NN_SC_DW_RPM']),
           F32(v_eff) / F32(FC['NN_SC_V_MPS']), F32(a1), F32(a2)]
    return np.array([clampf(r, -c, c) for r in raw], dtype=np.float32)


def balance_sim(**kw) -> FwSim:
    s = FwSim(seed=kw.pop('seed', 0), theta0_deg=kw.pop('theta0_deg', 2.0), mode=3, **kw)
    s.wait_armed()
    return s


# ------------------------------ cac ca ------------------------------
def case_obs_formula() -> bool:
    """g_nn_obs doi dung nhip NN_DIV va bang cong thuc C1 (sai so <= 1e-6) o moi buoc NN."""
    s = balance_sim()
    rec = []
    ticks(s, 3000, lambda k: rec.append(snap(s)))
    changes = [k for k in range(1, len(rec)) if not np.array_equal(rec[k]['obs'], rec[k - 1]['obs'])]
    spacing = set(np.diff(changes).tolist())
    err = max(float(np.max(np.abs(rec[k]['obs'][:6] - oracle(rec[k], 0, 0, 0)[:6]))) for k in changes)
    print(f'  obs_formula: {len(changes)} buoc NN trong 3000 ngat, khoang cach {sorted(spacing)}, sai so C1 max {err:.1e}')
    return spacing == {NN_DIV} and err <= 1e-6 and len(changes) >= 3000 // NN_DIV - 2


def case_history() -> bool:
    """obs[6] o buoc NN k = nhan giao vien o buoc k-1; obs[7] = o buoc k-2."""
    s = balance_sim(seed=1)
    rec = []
    ticks(s, 2000, lambda k: rec.append(snap(s)))
    steps = [k for k in range(1, len(rec)) if not np.array_equal(rec[k]['obs'], rec[k - 1]['obs'])]
    bad = 0
    for i in range(2, len(steps)):
        k, k1, k2 = steps[i], steps[i - 1], steps[i - 2]
        if rec[k]['obs'][6] != rec[k1]['g_nn_teacher_u'] or rec[k]['obs'][7] != rec[k2]['g_nn_teacher_u']:
            bad += 1
    lab = [rec[k]['g_nn_teacher_u'] for k in steps]
    print(f'  history: {len(steps) - 2} buoc kiem, sai {bad}; nhan giao vien trong [{min(lab):+.3f}, {max(lab):+.3f}]')
    return bad == 0 and len(steps) > 300


def case_vcmd() -> bool:
    """v_cmd tich phan vao x dat, kep +-NN_V_CMD_MAX_MPS, dung o +-POS_REF_MAX_M (banh nhac: khong nga)."""
    s = FwSim(seed=2, theta0_deg=0.0, mode=3, overrides={'LIFTED': True})
    s.wait_armed()
    fw = s.fw
    ok = True
    x0 = fw.get('g_x_ref_m')
    fw.set('g_v_cmd_mps', 0.15)
    ticks(s, 2000)
    dx = fw.get('g_x_ref_m') - x0
    o5 = float(s.nn_obs()[5])
    ok &= abs(dx - 0.30) <= 1e-3 and abs(o5 - 0.30) < 1e-6
    print(f'  vcmd: 0.15 m/s x 2 s -> x dat +{dx:.5f} m (0.30), obs[5] {o5:.4f}')
    x0 = fw.get('g_x_ref_m')
    fw.set('g_v_cmd_mps', 5.0)
    ticks(s, 1000)
    dx = fw.get('g_x_ref_m') - x0
    o5 = float(s.nn_obs()[5])
    ok &= abs(dx - FC['NN_V_CMD_MAX_MPS']) <= 1e-3 and abs(o5 - FC['NN_V_CMD_MAX_MPS'] / 0.5) < 1e-6
    print(f'  vcmd: 5 m/s x 1 s -> kep, x dat +{dx:.5f} m ({FC["NN_V_CMD_MAX_MPS"]}), obs[5] {o5:.4f}')
    fw.set('g_x_ref_m', FC['POS_REF_MAX_M'] - 0.01)
    fw.set('g_v_cmd_mps', 0.2)
    ticks(s, 200)
    xr = fw.get('g_x_ref_m')
    o5 = float(s.nn_obs()[5])
    ok &= abs(xr - FC['POS_REF_MAX_M']) < 1e-6 and o5 == 0.0
    print(f'  vcmd: x dat 1.99 + 0.2 m/s x 0.2 s -> dung o {xr:.5f} (POS_REF_MAX_M {FC["POS_REF_MAX_M"]}), obs[5] {o5}')
    fw.set('g_v_cmd_mps', 0.0)
    return bool(ok) and s.fw.get('g_armed', __import__('ctypes').c_uint8) == 1


def case_clip() -> bool:
    """x - x_dat bi kep +-1 m truoc khi chuan hoa (obs[3] = 1.0 khi x dat cach 1.9 m)."""
    s = FwSim(seed=3, theta0_deg=0.0, mode=3, overrides={'LIFTED': True})
    s.wait_armed()
    s.fw.set('g_x_ref_m', -1.9)
    ticks(s, 2 * NN_DIV)
    o = s.nn_obs()
    print(f'  clip: x - x_dat = {s.fw.get("g_x_m") + 1.9:.3f} m -> obs[3] = {o[3]}, |obs| max {np.max(np.abs(o)):.3f}')
    return float(o[3]) == 1.0 and bool(np.all(np.abs(o) <= FC['NN_OBS_CLIP']))


CASES: dict[str, Callable[[], bool]] = {
    'obs_formula': case_obs_formula,
    'history': case_history,
    'vcmd': case_vcmd,
    'clip': case_clip,
}


def main() -> int:
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if '--list' in sys.argv:
        for k, f in CASES.items():
            print(f'{k:20s} {f.__doc__.strip().splitlines()[0]}')
        return 0
    names = args or list(CASES)
    ok = 0
    for n in names:
        r = bool(CASES[n]())
        ok += r
        print(('OK  ' if r else 'FAIL') + ' ' + n)
    print(f'{ok}/{len(names)} cases OK')
    return 0 if ok == len(names) else 1


if __name__ == '__main__':
    sys.exit(main())
