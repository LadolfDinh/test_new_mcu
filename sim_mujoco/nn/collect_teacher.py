# -*- coding: utf-8 -*-
"""
Thu du lieu giao vien cho hoc bat chuoc: chay chuoi PID that (TEST_BALANCE) trong BalanceEnv(mode="teacher") voi vat ly
ngau nhien (C5) + nhieu loan, ghi (g_nn_obs, g_nn_teacher_u) o moi buoc NN (firmware tinh ca hai).
  cd sim_mujoco && python -m nn.collect_teacher --episodes 200 --jobs 10
"""
from __future__ import annotations

import argparse
import multiprocessing as mp
import sys
import time

import numpy as np

from nn import common


def run_episode(args: tuple[int, float, str | None]) -> dict:
    seed, ep_s, env_cfg = args
    from nn.env import BalanceEnv, EnvConfig
    env = BalanceEnv(EnvConfig.load(env_cfg, episode_s=ep_s), mode='teacher')
    w0 = time.time()
    obs, info0 = env.reset(seed=seed)
    O, U, T = [], [], []
    term = trunc = False
    while not (term or trunc):
        # obs tra ve va info["teacher_u"] do firmware tinh trong CUNG 1 ngat (buoc NN): quan sat truoc PID, nhan sau PID
        obs, _, term, trunc, info = env.step(np.zeros(1, np.float32))
        if term:
            break
        O.append(obs)
        U.append(info['teacher_u'])
        T.append(info['t'])
    sim_s = float(env.sim.t_rel) if env.sim is not None else 0.0
    env.close()
    n = len(U)
    fell = bool(term)
    if fell:                                     # bo 0.5 s cuoi truoc khi nga (PID da mat kiem soat)
        n = max(0, n - int(round(0.5 / env.dt_nn)))
    return {'obs': np.asarray(O[:n], np.float32).reshape(-1, 8), 'u': np.asarray(U[:n], np.float32),
            't': np.asarray(T[:n], np.float32), 'fell': fell, 'sim_s': sim_s, 'wall_s': time.time() - w0,
            'seed': seed}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=200)
    ap.add_argument('--episode-s', type=float, default=20.0)
    ap.add_argument('--jobs', type=int, default=10)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--env-config', help='mac dinh nn/config/env_default.json')
    a = ap.parse_args()
    run = common.new_run_dir('teacher')
    w0 = time.time()
    with mp.get_context('spawn').Pool(a.jobs) as pool:
        eps = pool.map(run_episode, [(a.seed + i, a.episode_s, a.env_config) for i in range(a.episodes)])
    wall = time.time() - w0
    obs = np.concatenate([e['obs'] for e in eps])
    u = np.concatenate([e['u'] for e in eps])
    t = np.concatenate([e['t'] for e in eps])
    ep = np.concatenate([np.full(len(e['u']), i, np.int32) for i, e in enumerate(eps)])
    np.savez_compressed(run / 'teacher.npz', obs=obs, u=u, episode=ep, t=t)
    falls = int(sum(e['fell'] for e in eps))
    sim_total = float(sum(e['sim_s'] for e in eps))
    from nn import randomize
    from nn.env import EnvConfig
    cfg = EnvConfig.load(a.env_config, episode_s=a.episode_s)
    stats = {'episodes': a.episodes, 'samples': int(len(u)), 'pid_falls': falls, 'sim_s': sim_total, 'wall_s': wall,
             'sim_s_per_wall_s': sim_total / wall,
             'obs_p1': np.percentile(obs, 1, axis=0).round(3).tolist(),
             'obs_p99': np.percentile(obs, 99, axis=0).round(3).tolist(),
             'u_mean': float(u.mean()), 'u_std': float(u.std())}
    common.write_manifest(run, 'teacher', a.seed, cfg.as_dict(),
                          {'randomization': {k: list(v) if isinstance(v, tuple) else v
                                             for k, v in {**randomize.RANDOMIZATION, **cfg.randomization}.items()},
                           'stats': stats, 'data_sha256': common.sha256_file(run / 'teacher.npz')})
    print(f'[teacher] {a.episodes} episode, {len(u)} mau, PID nga {falls}/{a.episodes}, {sim_total:.0f} s mo phong '
          f'trong {wall:.0f} s ({sim_total / wall:.1f} sim-s/s)')
    names = ['theta', 'gyro', 'v', 'x', 'dw', 'vcmd', 'a1', 'a2']
    for i, nme in enumerate(names):
        print(f'  {nme:6s} min {obs[:, i].min():+.3f} p1 {stats["obs_p1"][i]:+.3f} p99 {stats["obs_p99"][i]:+.3f} '
              f'max {obs[:, i].max():+.3f}')
    print('ket qua:', common.rel(run / 'teacher.npz'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
