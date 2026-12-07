# -*- coding: utf-8 -*-
"""
Kiem tra BalanceEnv (task R3-02).  cd sim_mujoco && python -m nn.check_env [ten_ca ...]
"""
from __future__ import annotations

import glob
import os
import re
import shutil
import sys
import time
from typing import Callable

import numpy as np

from nn import common
from nn import randomize
from nn.env import BalanceEnv, EnvConfig, make_vec_env


def case_gym_checker() -> bool:
    """gymnasium env_checker dat."""
    from gymnasium.utils.env_checker import check_env
    env = BalanceEnv(EnvConfig.load())
    try:
        check_env(env, skip_render_check=True)
        ok = True
    except Exception as e:                        # in loi de sua
        print('  gym_checker loi:', repr(e))
        ok = False
    env.close()
    print(f'  gym_checker: {"dat" if ok else "truot"}')
    return ok


def _rollout(seed: int, n: int) -> tuple[np.ndarray, np.ndarray]:
    env = BalanceEnv(EnvConfig.load())
    obs, _ = env.reset(seed=seed)
    rng = np.random.default_rng(123)
    O, R = [obs], []
    for _ in range(n):
        obs, r, term, trunc, _ = env.step(rng.uniform(-0.3, 0.3, 1).astype(np.float32))
        O.append(obs)
        R.append(r)
        if term or trunc:
            break
    env.close()
    return np.array(O), np.array(R)


def case_deterministic() -> bool:
    """2 env cung seed + cung chuoi hanh dong -> obs, thuong giong het."""
    o1, r1 = _rollout(42, 300)
    o2, r2 = _rollout(42, 300)
    ok = o1.shape == o2.shape and np.array_equal(o1, o2) and np.array_equal(r1, r2)
    print(f'  deterministic: {len(r1)} buoc, giong het: {ok}')
    return ok


def case_randomization() -> bool:
    """1000 mau trong khoang C5, do ro >= 0.8; nominal = params.py."""
    import params
    rng = np.random.default_rng(0)
    nom = randomize.nominal_params()
    bad = []
    S = [randomize.sample_params(rng) for _ in range(1000)]
    for k, spec in randomize.RANDOMIZATION.items():
        v = np.array([s[k] for s in S], float)
        if spec[0] == 'choice':
            ok = set(v.tolist()) <= set(spec[1])
        elif spec[0] == 'scale':
            ok = v.min() >= nom[k] * spec[1] - 1e-12 and v.max() <= nom[k] * spec[2] + 1e-12
        elif spec[0] == 'offset':
            ok = v.min() >= nom[k] + spec[1] - 1e-12 and v.max() <= nom[k] + spec[2] + 1e-12
        else:
            ok = v.min() >= spec[1] and v.max() <= spec[2]
        if not ok:
            bad.append(k)
    bl = min(s['BACKLASH_DEG'] for s in S)
    nominal = randomize.sample_params(rng, nominal=True)
    P = params.as_dict()
    nom_ok = all(abs(nominal[k] - P[k]) < 1e-12 for k in nominal if k in P and k not in
                 ('WHEEL_TORQUE_SCALE_L', 'WHEEL_TORQUE_SCALE_R', 'ISR_DELAY_STEPS'))
    try:
        randomize.sample_params(rng, table={'BACKLASH_DEG': ('abs', 0.0, 0.0)})
        neg = False
    except AssertionError:
        neg = True
    off = randomize.sample_params(np.random.default_rng(1), backlash=False)
    on = randomize.sample_params(np.random.default_rng(1))
    neg &= off['BACKLASH_DEG'] == 0.0 and all(off[k] == on[k] for k in on if k != 'BACKLASH_DEG')
    print(f'  randomization: ngoai khoang {bad or "khong"}, do ro min {bl:.3f}, nominal = params.py {nom_ok}, '
          f'do ro 0 bi chan {neg}')
    return not bad and bl >= 0.8 and nom_ok and neg


def case_obs_is_firmware() -> bool:
    """obs env tra ve = g_nn_obs cua firmware cung thoi diem."""
    import ctypes
    env = BalanceEnv(EnvConfig.load(disturb=False, nominal=True))
    obs, _ = env.reset(seed=1)
    ok = True
    for _ in range(50):
        obs, *_ = env.step(np.array([0.05], np.float32))
        fwo = np.array(list(env.sim.fw.var('g_nn_obs', ctypes.c_float * 8)), np.float32)
        ok &= np.array_equal(obs, fwo)
    env.close()
    print(f'  obs_is_firmware: 50 buoc obs == g_nn_obs: {bool(ok)}')
    return bool(ok)


def case_termination() -> bool:
    """u = +1 -> nga < 3 s, thuong cuoi <= -99; che do PID (danh dinh, khong nhieu loan) dung het 15 s."""
    env = BalanceEnv(EnvConfig.load(disturb=False, nominal=True))
    env.reset(seed=2)
    r, t, term, trunc = 0.0, 0.0, False, False
    while not (term or trunc):
        _, r, term, trunc, info = env.step(np.array([1.0], np.float32))
        t = info['t']
    env.close()
    te = BalanceEnv(EnvConfig.load(disturb=False, nominal=True), mode='teacher')
    o_prev, _ = te.reset(seed=3)
    n, changed, tterm, ttrunc, lab = 0, 0, False, False, []
    while not (tterm or ttrunc):
        o, _, tterm, ttrunc, info = te.step(np.zeros(1, np.float32))
        changed += not np.array_equal(o, o_prev)
        o_prev = o
        lab.append(info['teacher_u'])
        n += 1
    tt = info['t']
    te.close()
    print(f'  termination: u=+1 nga o {t:.2f} s (term {term}), thuong cuoi {r:.1f}; PID: {n} buoc, '
          f'truncated {ttrunc} o {tt:.2f} s, obs doi o {changed}/{n} buoc, nhan [{min(lab):+.2f}, {max(lab):+.2f}]')
    return term and t < 3.0 and r <= -99.0 and ttrunc and not tterm and changed == n


def case_vecenv() -> bool:
    """SubprocVecEnv 8 tien trinh (spawn) chay 200 buoc; 50 lan reset khong tich DLL tam."""
    cfg = EnvConfig.load()
    venv = make_vec_env(8, cfg, seed=100)
    venv.reset()
    w0 = time.time()
    rng = np.random.default_rng(0)
    for _ in range(200):
        venv.step(rng.uniform(-0.2, 0.2, (8, 1)).astype(np.float32))
    wall = time.time() - w0
    venv.close()
    simps = 8 * 200 * 0.005 / wall
    import fw_build
    env = BalanceEnv(EnvConfig.load(disturb=False))
    for i in range(50):
        env.reset(seed=1000 + i)
        env.step(np.zeros(1, np.float32))
    mine = glob.glob(os.path.join(fw_build.BUILD, 'inst_%d_*' % os.getpid()))
    env.close()
    print(f'  vecenv: 8 env x 200 buoc trong {wall:.1f} s -> {simps:.1f} sim-s/s (khong tinh reset); '
          f'DLL tam cua tien trinh sau 50 reset: {len(mine)}')
    return len(mine) <= 1 + 2


def case_constants_from_main_c() -> bool:
    """Hang so lay tu main.c (MAIN_C): NN_DIV 2 -> moi buoc env 2 ms; nn/*.py khong dung CTRL_TS cua params.py."""
    tmp = common.RUNS_DIR / 'check_env_div2'
    shutil.rmtree(tmp, ignore_errors=True)
    (tmp / 'Src').mkdir(parents=True)
    (tmp / 'Inc').mkdir()
    (tmp / 'hdr').mkdir()
    mc, mh = common.main_paths()
    src = mc.read_text(encoding='utf-8').replace('#define NN_DIV                  5U', '#define NN_DIV                  2U')
    (tmp / 'Src' / 'main.c').write_text(src, encoding='utf-8', newline='\n')
    shutil.copy(mh, tmp / 'Inc' / 'main.h')
    hdr = common.NN_HEADER.read_text(encoding='utf-8').replace('NN_TRAINED_DIV      5U', 'NN_TRAINED_DIV      2U')
    (tmp / 'hdr' / 'nn_policy_weights.h').write_text(hdr, encoding='utf-8', newline='\n')
    old = os.environ.get('MAIN_C'), os.environ.get('MAIN_H')
    os.environ['MAIN_C'], os.environ['MAIN_H'] = str(tmp / 'Src' / 'main.c'), str(tmp / 'Inc' / 'main.h')
    try:
        env = BalanceEnv(EnvConfig.load(disturb=False, nominal=True, lib_tag='div2', inc_dir=str(tmp / 'hdr')))
        env.reset(seed=4)
        t0 = env.sim.t
        for _ in range(10):
            env.step(np.zeros(1, np.float32))
        dt = (env.sim.t - t0) / 10
        env.close()
    finally:
        for k, v in zip(('MAIN_C', 'MAIN_H'), old):
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    hits = []
    for f in glob.glob(str(common.NN_DIR / '*.py')):
        txt = open(f, encoding='utf-8').read()
        if re.search(r"params\.CTRL_TS|P\[['\"]CTRL_TS['\"]\]", txt) and not f.endswith('check_env.py'):
            hits.append(os.path.basename(f))
    print(f'  constants_from_main_c: NN_DIV 2 -> moi buoc env {dt * 1000:.2f} ms; dung CTRL_TS cua params.py: {hits or "khong"}')
    return abs(dt - 0.002) < 1e-6 and not hits


CASES: dict[str, Callable[[], bool]] = {
    'gym_checker': case_gym_checker,
    'deterministic': case_deterministic,
    'randomization': case_randomization,
    'obs_is_firmware': case_obs_is_firmware,
    'termination': case_termination,
    'vecenv': case_vecenv,
    'constants_from_main_c': case_constants_from_main_c,
}


def main() -> int:
    names = [a for a in sys.argv[1:] if not a.startswith('--')] or list(CASES)
    ok = 0
    for n in names:
        r = bool(CASES[n]())
        ok += r
        print(('OK  ' if r else 'FAIL') + ' ' + n)
    print(f'{ok}/{len(names)} OK')
    return 0 if ok == len(names) else 1


if __name__ == '__main__':
    sys.exit(main())
