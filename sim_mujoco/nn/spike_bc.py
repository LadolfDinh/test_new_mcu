# -*- coding: utf-8 -*-
"""
SPIKE (task R4-00) - KHONG phai code san pham, khong sua firmware.
Tra loi: (1) MLP 8-32-32-1 bat chuoc chuoi PID co tu dung duoc khong; (2) nhip mang 1 ms hay 5 ms;
(3) mo phong chay bao nhieu giay mo phong / giay that voi 10 tien trinh.

- Du lieu giao vien: FwSim che do 3 (PID that), vat ly ngau nhien nhe + day + buoc x_ref.
- Quan sat tinh bang PYTHON theo dung Contract C1 (design.md) - chi o spike nay; ban that do firmware tinh.
- Chay thu mang: FwSim che do 1 (duty1 = duty2 = g_test_duty), ghi g_test_duty moi buoc NN -> tre them 1 ngat (1 ms).

cd sim_mujoco && python -m nn.spike_bc all --episodes 60 --jobs 10
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np

from nn import common

DUTY_MAX = 99.9
OBS_CLIP = 5.0
DIVS = (1, 5)
EP_S = 20.0


# ------------------------------ quan sat C1 (ban Python CHI cho spike) ------------------------------
def obs_c1(ang, gyr, v, x, xref, r1, r2, vcmd, a1, a2) -> np.ndarray:
    o = np.stack([ang / 10.0, gyr / 200.0, v / 0.5, np.clip(x - xref, -1.0, 1.0) / 1.0, (r1 - r2) / 50.0,
                  np.full_like(ang, vcmd) / 0.5, a1, a2], axis=-1)
    return np.clip(o, -OBS_CLIP, OBS_CLIP).astype(np.float32)


def teacher_u(d1, d2) -> np.ndarray:
    return np.clip(0.5 * (d1 + d2) / DUTY_MAX, -1.0, 1.0).astype(np.float32)


# ------------------------------ 1) thu du lieu giao vien ------------------------------
def episode_setup(seed: int) -> dict:
    rng = np.random.default_rng(10_000 + seed)
    ov = {'BODY_MASS': 0.648 * rng.uniform(0.9, 1.1), 'COM_HEIGHT': 0.0274 * rng.uniform(0.9, 1.1),
          'MOUNT_ERR_DEG': -0.43 + rng.uniform(-0.5, 0.5), 'V_BATT': rng.uniform(11.4, 12.6),
          'SEAM_OFFSET_M': rng.uniform(0.0, 0.3)}
    pushes, t = [], rng.exponential(5.0)
    while t < EP_S - 0.5:
        dur = rng.uniform(0.05, 0.3)
        pushes.append((float(t), float(t + dur), float(rng.choice([-1, 1]) * rng.uniform(0.5, 2.0))))
        t += dur + rng.exponential(5.0)
    sched = [(float(rng.uniform(2, 8)), 'g_x_ref_m', float(rng.uniform(-0.3, 0.3)))] if rng.random() < 0.5 else []
    return {'overrides': ov, 'theta0': float(rng.uniform(-3, 3)), 'pushes': pushes, 'sched': sched,
            'sim_seed': int(rng.integers(2 ** 31))}


def collect_one(seed: int) -> dict:
    from sim_fw import FwSim
    e = episode_setup(seed)
    w0 = time.time()
    s = FwSim(overrides=e['overrides'], seed=e['sim_seed'], theta0_deg=e['theta0'], mode=3)
    s.push = e['pushes']
    L = s.run(EP_S, schedule=e['sched'])
    wall = time.time() - w0
    n = len(L['t'])
    if s.fell:
        n = max(0, n - 500)                  # bo 0.5 s cuoi truoc khi nga
    keys = ('angle_est', 'gyro_est', 'v_fw', 'x_fw', 'x_ref', 'rpm1', 'rpm2', 'duty1', 'duty2')
    out = {k: np.asarray(L[k][:n], dtype=np.float32) for k in keys}
    out.update(fell=bool(s.fell), sim_s=float(L['t'][-1]) if len(L['t']) else 0.0, wall_s=wall, seed=seed)
    return out


def build_dataset(eps: list[dict], div: int) -> dict:
    X, Y, E = [], [], []
    for i, e in enumerate(eps):
        n = len(e['angle_est'])
        if n < 10 * div:
            continue
        idx = np.arange(0, n, div)
        u = teacher_u(e['duty1'][idx], e['duty2'][idx])
        a1 = np.concatenate([[0.0], u[:-1]]).astype(np.float32)
        a2 = np.concatenate([[0.0, 0.0], u[:-2]]).astype(np.float32)
        o = obs_c1(e['angle_est'][idx], e['gyro_est'][idx], e['v_fw'][idx], e['x_fw'][idx], e['x_ref'][idx],
                   e['rpm1'][idx], e['rpm2'][idx], 0.0, a1, a2)
        X.append(o), Y.append(u), E.append(np.full(len(u), i, np.int32))
    return {'obs': np.concatenate(X), 'u': np.concatenate(Y), 'episode': np.concatenate(E)}


def cmd_collect(run: Path, episodes: int, jobs: int) -> dict:
    w0 = time.time()
    with mp.get_context('spawn').Pool(jobs) as pool:
        eps = pool.map(collect_one, range(episodes))
    wall = time.time() - w0
    sim_total = sum(e['sim_s'] for e in eps)
    per_proc = float(np.mean([e['sim_s'] / e['wall_s'] for e in eps if e['wall_s'] > 0]))
    thr = {'episodes': episodes, 'jobs': jobs, 'sim_s_total': sim_total, 'wall_s': wall,
           'sim_s_per_wall_s_aggregate': sim_total / wall, 'sim_s_per_wall_s_per_proc': per_proc,
           'pid_falls': int(sum(e['fell'] for e in eps))}
    for d in DIVS:
        np.savez_compressed(run / f'teacher_div{d}.npz', **build_dataset(eps, d))
    print(f'[collect] {episodes} ep, {sim_total:.0f} s mo phong trong {wall:.0f} s that -> '
          f'{thr["sim_s_per_wall_s_aggregate"]:.1f} sim-s/s ({jobs} tien trinh), {per_proc:.2f} sim-s/s moi tien trinh; '
          f'PID nga {thr["pid_falls"]}/{episodes}')
    return thr


# ------------------------------ 2) BC ------------------------------
def make_mlp():
    import torch.nn as tnn

    class PolicyMLP(tnn.Module):                 # dung Contract C2: l1, l2, out
        def __init__(self):
            super().__init__()
            self.l1, self.l2, self.out = tnn.Linear(8, 32), tnn.Linear(32, 32), tnn.Linear(32, 1)

        def forward(self, x):
            import torch
            return self.out(torch.tanh(self.l2(torch.tanh(self.l1(x)))))
    return PolicyMLP()


def cmd_train(run: Path, div: int, epochs: int, seed: int = 0) -> dict:
    import torch
    common.seed_everything(seed)
    with np.load(run / f'teacher_div{div}.npz') as z:
        D = dict(z)
    ep = np.unique(D['episode'])
    rng = np.random.default_rng(seed)
    val_eps = set(rng.choice(ep, max(1, len(ep) // 10), replace=False).tolist())
    vm = np.isin(D['episode'], list(val_eps))
    assert not set(D['episode'][~vm]) & val_eps
    Xt, Yt = torch.tensor(D['obs'][~vm]), torch.tensor(D['u'][~vm])[:, None]
    Xv, Yv = torch.tensor(D['obs'][vm]), torch.tensor(D['u'][vm])[:, None]
    net = make_mlp()
    opt = torch.optim.Adam(net.parameters(), lr=1e-3)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    g = torch.Generator().manual_seed(seed)
    w0 = time.time()
    for _ in range(epochs):
        perm = torch.randperm(len(Xt), generator=g)
        for i in range(0, len(Xt), 1024):
            b = perm[i:i + 1024]
            loss = torch.mean((net(Xt[b]) - Yt[b]) ** 2)
            opt.zero_grad()
            loss.backward()
            opt.step()
        sched.step()
    with torch.no_grad():
        mse = float(torch.mean((net(Xv) - Yv) ** 2))
    r2 = 1.0 - mse / float(torch.var(Yv))
    torch.save(net.state_dict(), run / f'bc_div{div}.pt')
    print(f'[train div={div}] {len(Xt)} mau train / {len(Xv)} val, R2 val = {r2:.3f}, {time.time() - w0:.0f} s')
    return {'r2_val': r2, 'mse_val': mse, 'n_train': int(len(Xt)), 'n_val': int(len(Xv))}


# ------------------------------ 3) chay thu trong mo phong ------------------------------
def _np_weights(path: Path | None, seed: int = 0) -> list[np.ndarray]:
    import torch
    net = make_mlp()
    if path is None:
        torch.manual_seed(seed)
        net = make_mlp()                         # khoi tao ngau nhien (ca am)
    else:
        net.load_state_dict(torch.load(path, weights_only=True))
    sd = net.state_dict()
    return [sd[k].numpy().astype(np.float64) for k in ('l1.weight', 'l1.bias', 'l2.weight', 'l2.bias',
                                                       'out.weight', 'out.bias')]


def _forward(W, o):
    h = np.tanh(W[0] @ o + W[1])
    h = np.tanh(W[2] @ h + W[3])
    return float((W[4] @ h + W[5])[0])


def _band_rms(x, dt, lo, hi):
    X = np.fft.rfft(x - np.mean(x))
    f = np.fft.rfftfreq(len(x), dt)
    X[(f < lo) | (f > hi)] = 0.0
    return float(np.std(np.fft.irfft(X, len(x))))


def eval_one(args) -> dict:
    kind, div, wpath, seed = args
    from sim_fw import FwSim
    if kind == 'pid':
        s = FwSim(seed=seed, theta0_deg=0.0, mode=3)
        L = s.run(EP_S)
        fell = bool(s.fell)
    else:
        W = _np_weights(None if wpath is None else Path(wpath), seed)
        s = FwSim(seed=seed, theta0_deg=0.0, mode=1, overrides={'LIFTED': False})
        fw = s.fw
        fw.set('g_test_duty', 0.0)
        s.wait_armed()
        a1 = a2 = 0.0
        k_seen = 0
        fell = False
        while s.t_rel < EP_S:
            s.step()
            k = len(s.log['t'])
            if k == k_seen:
                continue
            k_seen = k
            if abs(s.true_pitch_deg()) > 30.0:
                fell = True
                break
            if (k - 1) % div:
                continue
            g = fw.get
            o = obs_c1(np.float32(g('g_angle_deg')), np.float32(g('g_gyro_dps')), np.float32(g('g_v_mps')),
                       np.float32(g('g_x_m')), np.float32(g('g_x_ref_m')), np.float32(g('g_rpm1')),
                       np.float32(g('g_rpm2')), 0.0, np.float32(a1), np.float32(a2))
            u = min(1.0, max(-1.0, _forward(W, o.astype(np.float64))))
            fw.set('g_test_duty', u * DUTY_MAX)
            a2, a1 = a1, u
        L = {k: np.asarray(v) for k, v in s.log.items()}
    t = L['t']
    m = {'kind': kind, 'div': div, 'seed': seed, 'fell': fell, 't_end': float(t[-1]) if len(t) else 0.0}
    if len(t) > 2000:
        k = t > 2.0
        m.update(angle_std=float(np.std(L['angle_true'][k])),
                 gyro_rms_1_10=_band_rms(L['gyro_est'][k], 0.001, 1.0, 10.0),
                 x_end=float(L['x'][-1] - L['x'][0]),
                 duty_abs=float(np.mean(np.abs(L['duty1'][k]))))
    return m


def cmd_eval(run: Path, jobs: int, random_init: bool) -> list[dict]:
    tasks = []
    for d in DIVS:
        tasks += [('bc', d, str(run / f'bc_div{d}.pt'), s) for s in range(8)]
    tasks += [('pid', 1, None, s) for s in range(8)]
    if random_init:
        tasks += [('random', 5, None, s) for s in range(8)]
    with mp.get_context('spawn').Pool(jobs) as pool:
        res = pool.map(eval_one, tasks)
    return res


def summarize(res: list[dict]) -> list[dict]:
    rows = []
    for kind, div in sorted({(r['kind'], r['div']) for r in res}):
        R = [r for r in res if r['kind'] == kind and r['div'] == div]
        ok = [r for r in R if not r['fell']]
        row = {'kind': kind, 'div': div, 'survived': len(ok), 'n': len(R),
               't_fall_median': float(np.median([r['t_end'] for r in R if r['fell']])) if len(ok) < len(R) else None}
        for k in ('angle_std', 'gyro_rms_1_10', 'duty_abs', 'x_end'):
            v = [r[k] for r in ok if k in r]
            row[k] = float(np.mean(v)) if v else None
        rows.append(row)
    return rows


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['all', 'collect', 'train', 'eval'])
    ap.add_argument('--run', help='thu muc runs/spike_* da co (train/eval)')
    ap.add_argument('--episodes', type=int, default=60)
    ap.add_argument('--jobs', type=int, default=10)
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--random-init', action='store_true', help='them ca am: mang khoi tao ngau nhien')
    a = ap.parse_args()
    run = Path(a.run) if a.run else common.new_run_dir('spike')
    summ_path = run / 'summary.json'
    summ = json.loads(summ_path.read_text(encoding='utf-8')) if summ_path.exists() else {}
    if a.cmd in ('all', 'collect'):
        summ['throughput'] = cmd_collect(run, a.episodes, a.jobs)
        common.write_manifest(run, 'spike', 0, {'episodes': a.episodes, 'jobs': a.jobs, 'ep_s': EP_S})
    if a.cmd in ('all', 'train'):
        summ['bc'] = {str(d): cmd_train(run, d, a.epochs) for d in DIVS}
    if a.cmd in ('all', 'eval'):
        res = cmd_eval(run, a.jobs, a.random_init or a.cmd == 'all')
        summ['eval_runs'] = res
        summ['eval'] = summarize(res)
        print('\n%-7s %3s %9s %8s %10s %9s %8s' % ('kind', 'div', 'song/8', 't_nga', 'std_goc', 'gyro1-10', '|duty|'))
        for r in summ['eval']:
            f = lambda v, p='%.2f': '-' if v is None else p % v  # noqa: E731
            print('%-7s %3d %6d/%d %8s %10s %9s %8s' % (r['kind'], r['div'], r['survived'], r['n'],
                                                       f(r['t_fall_median'], '%.1f'), f(r['angle_std']),
                                                       f(r['gyro_rms_1_10']), f(r['duty_abs'], '%.1f')))
    summ_path.write_text(json.dumps(summ, ensure_ascii=False, indent=2), encoding='utf-8')
    print('ket qua:', common.rel(summ_path))
    return 0


if __name__ == '__main__':
    sys.exit(main())
