# -*- coding: utf-8 -*-
"""
Kiem tra ha tang mo phong cho che do NN (task R3-01):
  - DLL rieng theo tag (ban main.c cu) khong ghi de fw_sim.dll
  - header nn_*.h doi noi dung -> DLL bien dich lai (ma bam)
  - he so momen 2 banh (WHEEL_TORQUE_SCALE_L/R) tao chenh rpm o vong ho
  - FwSim(nn_ext=True) bao loi ro khi main.c chua co che do TEST_NN
Chay: cd sim_mujoco && python -m nn.check_fwsim_hooks
"""
from __future__ import annotations

import os
import shutil
import sys

import numpy as np

from nn import common  # noqa: F401  (them sim_mujoco vao sys.path)
import fw_build
from sim_fw import FwSim


def case_tag_baseline() -> bool:
    lib = fw_build.build(str(common.BASELINE_MAIN_C), str(common.main_paths()[1]), quiet=True, tag='baseline')
    main_lib = os.path.join(fw_build.BUILD, 'fw_sim.dll' if sys.platform.startswith('win') else 'fw_sim.so')
    ok = os.path.basename(lib).startswith('fw_sim_baseline') and os.path.isfile(lib) and os.path.isfile(main_lib)
    print(f'  tag_baseline: {os.path.basename(lib)} (fw_sim chung van con: {os.path.isfile(main_lib)})')
    return ok


def case_nn_header_rehash() -> bool:
    d = common.RUNS_DIR / 'check_fwsim_hooks_inc'
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    try:
        mc, mh = (str(p) for p in common.main_paths())
        (d / 'nn_dummy.h').write_text('/* test 1 */\n', encoding='utf-8')
        k1 = fw_build._key(mc, mh, 'win-x64', str(d))
        (d / 'nn_dummy.h').write_text('/* test 2 */\n', encoding='utf-8')
        k2 = fw_build._key(mc, mh, 'win-x64', str(d))
        k0 = fw_build._key(mc, mh, 'win-x64', None)
        try:
            fw_build.build(mc, mh, quiet=True, inc_dir=str(d))
            need_tag = False
        except ValueError:
            need_tag = True
    finally:
        shutil.rmtree(d, ignore_errors=True)
    print(f'  nn_header_rehash: key doi khi header doi={k1 != k2}, khac khong-inc_dir={k1 != k0}, inc_dir can tag={need_tag}')
    return k1 != k2 and k1 != k0 and need_tag


def _open_loop_dw(scale_l: float) -> tuple[float, float]:
    """rpm1 - rpm2 (that) vong ho, banh nhac: (pha tang toc 0-50 ms, xac lap 0.5-1 s)."""
    s = FwSim(seed=3, theta0_deg=0.0, mode=1, overrides={'LIFTED': True, 'WHEEL_TORQUE_SCALE_L': scale_l,
                                                         'TORQUE_NOISE_NM': 0.0})
    s.fw.set('g_test_duty', 70.0)
    L = s.run(1.0, stop_on_fall=False)
    t, dw = L['t'], L['w1_true'] - L['w2_true']
    return float(np.mean(dw[(t > 0) & (t <= 0.05)])), float(np.mean(dw[t > 0.5]))


def case_wheel_scale() -> bool:
    # banh nhac: momen chi quyet dinh luc tang toc; xac lap do suc phan dien dong -> chenh nho (chi ma sat)
    a1, s1 = _open_loop_dw(1.0)
    a09, s09 = _open_loop_dw(0.9)
    print(f'  wheel_scale: rpm1-rpm2 vong ho duty 70 % (tang toc / xac lap): scale 1.0 -> {a1:+.2f} / {s1:+.2f}, '
          f'scale_L 0.9 -> {a09:+.2f} / {s09:+.2f} rpm')
    return a1 == 0.0 and s1 == 0.0 and a09 < -2.0 and s09 < -0.5      # banh trai yeu hon -> cham hon


def case_nn_ext_guard() -> bool:
    has_nn = 'NN_SimApply' in common.main_paths()[0].read_text(encoding='utf-8', errors='replace')
    try:
        FwSim(seed=0, mode=4, nn_ext=True)
        raised = False
        msg = ''
    except RuntimeError as e:
        raised, msg = True, str(e)
    if has_nn:
        print(f'  nn_ext_guard: main.c da co TEST_NN -> FwSim(nn_ext) tao duoc: {not raised}')
        return not raised
    print(f'  nn_ext_guard: main.c chua co TEST_NN -> RuntimeError: {raised} ("{msg}")')
    return raised and 'TEST_NN' in msg


def main() -> int:
    cases = [case_tag_baseline, case_nn_header_rehash, case_wheel_scale, case_nn_ext_guard]
    ok = 0
    for c in cases:
        r = c()
        ok += r
        print(('OK  ' if r else 'FAIL') + ' ' + c.__name__)
    print(f'{ok}/{len(cases)} cases OK')
    return 0 if ok == len(cases) else 1


if __name__ == '__main__':
    sys.exit(main())
