# -*- coding: utf-8 -*-
"""
Ngan sach hieu nang cua mang no-ron (task R9-01).
  cd sim_mujoco && python -m nn.bench mcu [--cross]                 uoc luong chu ky MLP tren STM32F407 (168 MHz)
                   python -m nn.bench sim --envs 1,4,8,10 --seconds 20   do thong luong mo phong tren may nay

DO TREN XE (Keil Watch, che do TEST_NN, sau khi nap mo hinh da promote):
  - g_nn_us_max   <= 150 us   thoi gian NN_Forward lon nhat (DWT)
  - g_isr_us_max  <= 900 us   thoi gian ngat TIM6 lon nhat
  - g_overrun_cnt  = 0        sau 60 s chay TEST_NN (ngat 1 ms khong bi tre)
  - file .map cua Keil (MDK-ARM/testNewBrain/testNewBrain.map): kich thuoc NN_W1, NN_W2, NN_W3, NN_B* (~5.5 KB flash)
Uoc luong o day chi la khoang; so that la so do tren xe.
"""
from __future__ import annotations

import argparse
import glob
import multiprocessing as mp
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

from nn import common

F_CPU = 168e6
BUDGET_US = 150.0
N_IN, N_H1, N_H2 = 8, 32, 32
CROSS_SRC = r'''/* Ban sao vong lap NN_Forward cua main.c (khong co DWT) - chi de dem lenh khi bien dich cheo */
float tanhf(float x);
#include "nn_policy_weights.h"
float nn_forward(const volatile float *obs)
{
    float h1[NN_H1], h2[NN_H2], acc;
    unsigned i, j;
    for (j = 0U; j < (unsigned)NN_H1; j++) {
        acc = NN_B1[j];
        for (i = 0U; i < (unsigned)NN_IN; i++) { acc += NN_W1[j][i] * obs[i]; }
        h1[j] = tanhf(acc);
    }
    for (j = 0U; j < (unsigned)NN_H2; j++) {
        acc = NN_B2[j];
        for (i = 0U; i < (unsigned)NN_H1; i++) { acc += NN_W2[j][i] * h1[i]; }
        h2[j] = tanhf(acc);
    }
    acc = NN_B3[0];
    for (j = 0U; j < (unsigned)NN_H2; j++) { acc += NN_W3[j] * h2[j]; }
    return acc;
}
'''


def mcu_estimate() -> dict[str, Any]:
    """Phan tich: MAC x [2, 4] chu ky (nap + VFMA) + bias + tanhf x [60, 150] chu ky, + 10 % vong lap."""
    mac = N_IN * N_H1 + N_H1 * N_H2 + N_H2            # 1312
    bias = N_H1 + N_H2 + 1                            # 65
    n_tanh = N_H1 + N_H2                              # 64
    cyc = [(mac * c + bias + n_tanh * t) * 1.1 for c, t in ((2, 60), (4, 150))]
    n_w = mac + bias                                  # 1377 so float
    return {'mac': mac, 'bias': bias, 'tanhf': n_tanh, 'cycles': cyc, 'us': [c / F_CPU * 1e6 for c in cyc],
            'flash_weights_B': n_w * 4, 'flash_code_B_est': 400, 'ram_stack_B': (N_H1 + N_H2) * 4 + 16,
            'ram_static_B': 8 * 4 + 6 * 4 + 4 * 4}


def cross_compile(header_dir: Path) -> dict[str, Any] | None:
    """Tuy chon: bien dich cheo bang ziglang (thumb, Cortex-M4F) va dem lenh; khong ho tro -> None."""
    d = common.RUNS_DIR / 'bench_cross'
    d.mkdir(parents=True, exist_ok=True)
    src, asm = d / 'nn_forward.c', d / 'nn_forward.s'
    src.write_text(CROSS_SRC, encoding='ascii', newline='\n')
    # cortex_m4 cua zig khong co FPU -> them vfp4d16sp (Cortex-M4F); thieu thi ra __aeabi_fmul (soft-float)
    cmd = [sys.executable, '-m', 'ziglang', 'cc', '-target', 'thumb-freestanding-eabihf', '-mcpu=cortex_m4+vfp4d16sp',
           '-O2', '-S', '-I', str(header_dir), '-o', str(asm), str(src)]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
    except (OSError, subprocess.SubprocessError):
        return None
    if r.returncode != 0 or not asm.is_file():
        return None
    s = asm.read_text(encoding='utf-8', errors='replace')
    count = lambda pat: len(re.findall(pat, s, re.M))  # noqa: E731
    return {'vfma': count(r'^\s*v(fma|mla)\.f32'), 'vmul': count(r'^\s*vmul\.f32'), 'vadd': count(r'^\s*vadd\.f32'),
            'vldr': count(r'^\s*vldr'), 'soft_float': count(r'__aeabi_f(mul|add)'),
            'call_tanhf': count(r'^\s*(bl|b)\s+tanhf'), 'lines': s.count('\n')}


def cmd_mcu(a: argparse.Namespace) -> int:
    e = mcu_estimate()
    print(f"MLP est: {e['us'][0]:.0f}..{e['us'][1]:.0f} us @168MHz (budget {BUDGET_US:.0f}) - {e['mac']} MAC, "
          f"{e['bias']} bias, {e['tanhf']} tanhf ({e['cycles'][0]:.0f}..{e['cycles'][1]:.0f} chu ky)")
    print(f"flash ~{(e['flash_weights_B'] + e['flash_code_B_est']) / 1024:.1f} KB (trong so {e['flash_weights_B']} B "
          f"+ ma ~{e['flash_code_B_est']} B); RAM: stack {e['ram_stack_B']} B, tinh {e['ram_static_B']} B (< 512 B)")
    if e['us'][1] > BUDGET_US:
        print(f"CANH BAO: xau nhat {e['us'][1]:.0f} us > {BUDGET_US:.0f} us - bao nguoi dung")
    if a.cross:
        r = cross_compile(common.NN_HEADER.parent)
        if r is None:
            print('cross-compile unavailable, analytic estimate only')
        else:
            print(f"cross (zig, thumb cortex-m4f, -O2): vfma/vmla {r['vfma']}, vmul {r['vmul']}, vadd {r['vadd']}, "
                  f"vldr {r['vldr']}, soft-float {r['soft_float']}, goi tanhf {r['call_tanhf']} ({r['lines']} dong asm; "
                  f"dem lenh trong than vong lap, ARMCLANG co the gop vmul + vadd thanh vfma)")
    return 0


# ------------------------------ thong luong mo phong ------------------------------
def _latest_bc() -> str | None:
    f = sorted(glob.glob(str(common.RUNS_DIR / 'bc_*' / 'bc_policy.pt')))
    return f[-1] if f else None


def _np_act(sd: dict[str, np.ndarray] | None, obs: np.ndarray, rng: np.random.Generator) -> float:
    if sd is None:                                   # khong co BC: hanh dong ngau nhien nho (xe nga nhanh -> reset nhieu)
        return float(rng.uniform(-0.05, 0.05))
    h = np.tanh(sd['l1.weight'] @ obs + sd['l1.bias'])
    h = np.tanh(sd['l2.weight'] @ h + sd['l2.bias'])
    return float(np.clip((sd['out.weight'] @ h + sd['out.bias'])[0], -1.0, 1.0))


def _sim_worker(args: tuple[int, float, dict[str, np.ndarray] | None]) -> dict[str, Any]:
    rank, seconds, sd = args
    from nn.env import BalanceEnv, EnvConfig
    env = BalanceEnv(EnvConfig.load())
    rng = np.random.default_rng(rank)
    w0 = time.time()
    steps = resets = 0
    t_reset = 0.0
    while time.time() - w0 < seconds:
        r0 = time.time()
        obs, _ = env.reset(seed=10_000 + rank * 1000 + resets)
        t_reset += time.time() - r0
        resets += 1
        term = trunc = False
        while not (term or trunc) and time.time() - w0 < seconds:
            obs, _, term, trunc, _ = env.step(np.array([_np_act(sd, obs, rng)], np.float32))
            steps += 1
    wall = time.time() - w0
    env.close()
    return {'steps': steps, 'resets': resets, 'wall': wall, 'reset_s': t_reset, 'dt_nn': env.dt_nn}


def sim_throughput(n: int, seconds: float, sd: dict[str, np.ndarray] | None) -> dict[str, Any]:
    with mp.get_context('spawn').Pool(n) as pool:
        res = pool.map(_sim_worker, [(i, seconds, sd) for i in range(n)])
    steps = sum(r['steps'] for r in res)
    wall = max(r['wall'] for r in res)
    dt = res[0]['dt_nn']
    return {'envs': n, 'sim_s_per_s': steps * dt / wall, 'nn_steps_per_s': steps / wall,
            'resets': sum(r['resets'] for r in res), 'reset_frac': sum(r['reset_s'] for r in res) / sum(r['wall'] for r in res)}


def cmd_sim(a: argparse.Namespace) -> int:
    pol = None if a.policy == 'random' else (a.policy or _latest_bc())
    sd = None
    if pol:
        from nn import export_c
        sd = export_c.load_state(pol)
    print(f"hanh dong: {common.rel(pol) if pol else 'ngau nhien nho +-0.05 (chua co bc_policy.pt)'}; "
          f"vat ly ngau nhien C5 + nhieu loan train; {a.seconds:.0f} s moi muc")
    rows = []
    for n in [int(x) for x in a.envs.split(',')]:
        r = sim_throughput(n, a.seconds, sd)
        rows.append(r)
        print(f"{n:2d} envs: {r['sim_s_per_s']:.2f} sim-s/s ({r['nn_steps_per_s']:.0f} buoc NN/s), {r['resets']} reset "
              f"({r['reset_frac'] * 100:.0f} % thoi gian)" + ('  (target >= 5)' if n == 10 else ''), flush=True)
    import json
    cfg = json.loads((common.NN_DIR / 'config' / 'ppo_default.json').read_text(encoding='utf-8'))
    top = max(rows, key=lambda r: r['envs'])
    rate = top['sim_s_per_s']
    t_bc = 200 * 20.0 / rate
    t_ppo = cfg['total_sim_s'] / rate
    print(f"uoc luong voi {top['envs']} env ({rate:.2f} sim-s/s): thu du lieu BC 200 x 20 s ~ {t_bc / 60:.0f} phut; "
          f"PPO {cfg['total_sim_s']} sim-s ~ {t_ppo / 3600:.1f} h (+ danh gia, cap nhat mang) - muc tieu 9.5 <= 4 h")
    if top['envs'] >= 10 and rate < 5.0:
        print('CANH BAO: < 5 sim-s/s voi 10 env (9.4) - bao nguoi dung (toi uu _mpu_sample can duyet)')
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('mcu')
    m.add_argument('--cross', action='store_true')
    s = sub.add_parser('sim')
    s.add_argument('--envs', default='1,4,8,10')
    s.add_argument('--seconds', type=float, default=20.0)
    s.add_argument('--policy', help='.pt (mac dinh bc_policy.pt moi nhat), "random" = hanh dong ngau nhien nho')
    a = ap.parse_args(argv)
    return cmd_mcu(a) if a.cmd == 'mcu' else cmd_sim(a)


if __name__ == '__main__':
    sys.exit(main())
