# -*- coding: utf-8 -*-
"""
Hoi quy che do PID (TEST_BALANCE): main.c hien tai phai cho duty / goc / vi tri GIONG HET TUNG BIT ban main.c truoc
khi them mang no-ron (sim_mujoco/nn/baseline/main_baseline.c), cung seed, khi g_v_cmd_mps = 0 (requirement 1.8).
Chay: cd sim_mujoco && python -m nn.check_pid_regression
"""
from __future__ import annotations

import sys

import numpy as np

from nn import common
from sim_fw import FwSim

KEYS = ('duty1', 'duty2', 'angle_est', 'x_fw', 'rpm1', 'rpm2', 'angle_true')
SEEDS = (0, 1, 2)
T_S = 10.0


def run(seed: int, baseline: bool) -> dict[str, np.ndarray]:
    kw = {}
    if baseline:
        kw = dict(main_c=str(common.BASELINE_MAIN_C), main_h=str(common.main_paths()[1]), lib_tag='baseline')
    s = FwSim(seed=seed, theta0_deg=3.0, mode=3, **kw)
    s.push = [(4.0, 4.1, 1.5)]
    L = s.run(T_S)
    return {k: np.asarray(L[k]) for k in KEYS}


def main() -> int:
    ok = 0
    for seed in SEEDS:
        a, b = run(seed, True), run(seed, False)
        bad = [k for k in KEYS if a[k].shape != b[k].shape or not np.array_equal(a[k], b[k])]
        n = len(a['duty1'])
        print(f'  seed {seed}: {n} ngat, khac: {bad or "khong"}')
        ok += not bad
    print(f'PID regression: {ok}/{len(SEEDS)} seeds bit-identical')
    if ok != len(SEEDS):
        print('Neu nguoi dung CHU Y sua chuoi PID: hoi xac nhan roi chay '
              'python -m nn.common --rebaseline --user-approved --reason "..."')
    return 0 if ok == len(SEEDS) else 1


if __name__ == '__main__':
    sys.exit(main())
