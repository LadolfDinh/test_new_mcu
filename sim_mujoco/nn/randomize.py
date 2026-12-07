# -*- coding: utf-8 -*-
"""
Ngau nhien hoa thong so vat ly + nhieu loan theo episode (spec nn-balance-policy, design.md Contract C5).
Danh dinh = params.py (bo da khop log xe that 30/11/2026). Do ro hop so mac dinh LUON bat (>= 0.8 do);
chi tat khi cau hinh ghi ro "backlash": false (nguoi dung yeu cau 07/12/2026, env_nobl.json).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

from nn import common  # noqa: F401  (them sim_mujoco vao sys.path)
import params

# kind: 'scale' = nhan voi danh dinh, 'abs' = gia tri tuyet doi, 'offset' = cong vao danh dinh, 'choice' = chon 1
RANDOMIZATION: dict[str, tuple] = {
    'BODY_MASS': ('scale', 0.9, 1.1),
    'COM_HEIGHT': ('scale', 0.9, 1.1),
    'BODY_IYY': ('scale', 0.9, 1.3),
    'MOTOR_R': ('scale', 0.9, 1.1),
    'MOTOR_L': ('scale', 0.8, 1.2),
    'MOTOR_KE': ('scale', 0.95, 1.05),
    'GEAR_FRICTION': ('scale', 0.7, 1.3),
    'ROTOR_INERTIA_OUT': ('scale', 0.8, 1.2),
    'WHEEL_TORQUE_SCALE_L': ('abs', 0.9, 1.1),
    'WHEEL_TORQUE_SCALE_R': ('abs', 0.9, 1.1),
    'V_BATT': ('abs', 11.4, 12.6),
    'BACKLASH_DEG': ('abs', 0.8, 1.5),
    'ROLL_FRICTION': ('scale', 0.5, 1.5),
    'TORQUE_NOISE_NM': ('scale', 0.5, 1.5),
    'VIB_GYRO_NOISE_DPS': ('scale', 0.7, 1.3),
    'VIB_ACC_NOISE_G': ('scale', 0.7, 1.3),
    'GYRO_BIAS_DPS': ('abs', -3.0, 3.0),
    'MOUNT_ERR_DEG': ('offset', -1.0, 1.0),
    'SEAM_OFFSET_M': ('abs', 0.0, 0.3),
    'ISR_DELAY_STEPS': ('choice', (1, 2)),
    'theta0_deg': ('abs', -3.0, 3.0),          # goc luc tha tay (khong phai thong so params.py)
}
BACKLASH_MIN_DEG = 0.8

# Nhieu loan khi train (Validation Session 2: luc day trong muc PID cuu duoc)
DISTURBANCE_DEFAULT: dict[str, Any] = {
    'push_rate_hz': 0.2, 'push_force_n': [0.3, 1.5], 'push_dur_s': [0.05, 0.2],
    'xref_p': 0.5, 'xref_t_s': [2.0, 8.0], 'xref_dx_m': 0.3, 'xref_abs_max_m': 1.5,
    'vcmd_p': 0.3, 'vcmd_v_mps': 0.2, 'vcmd_t_s': [2.0, 8.0], 'vcmd_dur_s': [2.0, 5.0],
}


def nominal_params() -> dict[str, float]:
    P = params.as_dict()
    out = {k: P[k] for k, spec in RANDOMIZATION.items() if k in P}
    out['WHEEL_TORQUE_SCALE_L'] = out['WHEEL_TORQUE_SCALE_R'] = 1.0
    out['ISR_DELAY_STEPS'] = 1
    out['theta0_deg'] = 0.0
    return out


def sample_params(rng: np.random.Generator, nominal: bool = False,
                  table: dict[str, tuple] | None = None, backlash: bool = True) -> dict[str, float]:
    """Overrides cho FwSim + 'theta0_deg'. nominal=True -> dung params.py (he so banh 1, tre ISR 1, theta0 0).
    backlash=False: do ro = 0, cac thong so khac van dung cung chuoi ngau nhien nhu khi co do ro."""
    table = RANDOMIZATION if table is None else table
    base = nominal_params()
    if nominal:
        out = dict(base)
    else:
        out = {}
        for k, spec in table.items():
            kind = spec[0]
            if kind == 'choice':
                out[k] = int(rng.choice(spec[1]))
            elif kind == 'scale':
                out[k] = float(base[k] * rng.uniform(spec[1], spec[2]))
            elif kind == 'offset':
                out[k] = float(base[k] + rng.uniform(spec[1], spec[2]))
            else:
                out[k] = float(rng.uniform(spec[1], spec[2]))
    if not backlash:
        out['BACKLASH_DEG'] = 0.0
        return out
    assert out['BACKLASH_DEG'] >= BACKLASH_MIN_DEG, 'do ro hop so phai luon bat (>= 0.8 do) - CLAUDE.md'
    return out


@dataclass
class Disturbances:
    pushes: list[tuple[float, float, float]] = field(default_factory=list)   # (t0, t1, Fx N), tinh tu luc tha tay
    xref_steps: list[tuple[float, float]] = field(default_factory=list)      # (t, dx m) cong vao g_x_ref_m
    vcmd: list[tuple[float, float, float]] = field(default_factory=list)     # (t0, t1, v m/s) ghi g_v_cmd_mps

    def as_dict(self) -> dict[str, Any]:
        return {'pushes': self.pushes, 'xref_steps': self.xref_steps, 'vcmd': self.vcmd}


def sample_disturbances(rng: np.random.Generator, t_end_s: float, cfg: dict[str, Any] | None = None,
                        v_cmd_max: float = 0.2) -> Disturbances:
    c = dict(DISTURBANCE_DEFAULT)
    c.update(cfg or {})
    d = Disturbances()
    rate = c['push_rate_hz']
    t = rng.exponential(1.0 / rate) if rate > 0 else t_end_s
    while t < t_end_s - 0.3:
        dur = rng.uniform(*c['push_dur_s'])
        f = float(rng.choice([-1.0, 1.0]) * rng.uniform(*c['push_force_n']))
        d.pushes.append((float(t), float(t + dur), f))
        t += dur + rng.exponential(1.0 / rate)
    if rng.random() < c['xref_p']:
        dx = float(rng.uniform(-c['xref_dx_m'], c['xref_dx_m']))
        dx = float(np.clip(dx, -c['xref_abs_max_m'], c['xref_abs_max_m']))
        d.xref_steps.append((float(rng.uniform(*c['xref_t_s'])), dx))
    if rng.random() < c['vcmd_p']:
        vmax = min(c['vcmd_v_mps'], v_cmd_max)
        t0 = float(rng.uniform(*c['vcmd_t_s']))
        d.vcmd.append((t0, t0 + float(rng.uniform(*c['vcmd_dur_s'])), float(rng.uniform(-vmax, vmax))))
    return d
