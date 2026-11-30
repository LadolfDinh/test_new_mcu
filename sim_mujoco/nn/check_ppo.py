# -*- coding: utf-8 -*-
"""
Kiem tra nhanh PPO (task R5-01) - khong train dai.  cd sim_mujoco && python -m nn.check_ppo [ten_ca ...]
File nay la __main__ cua tien trinh con (spawn) -> chi nap torch/SB3 ben trong ham.
"""
from __future__ import annotations

import json
import shutil
import sys
from typing import Callable

import numpy as np

from nn import common
from nn import train_ppo as tp

TMP = common.RUNS_DIR / 'check_ppo'


def _dummy_venv():
    import gymnasium as gym
    from stable_baselines3.common.vec_env import DummyVecEnv

    class Dummy(gym.Env):
        observation_space = gym.spaces.Box(-5, 5, (8,), np.float32)
        action_space = gym.spaces.Box(-1, 1, (1,), np.float32)

        def reset(self, *, seed=None, options=None):
            return np.zeros(8, np.float32), {}

        def step(self, a):
            return np.zeros(8, np.float32), 0.0, True, False, {}
    return DummyVecEnv([Dummy])


def _bc_file() -> str:
    """BC gia (ngau nhien, co dinh seed) - ca kiem khong phu thuoc lan train BC that."""
    import torch
    from nn.policy import PolicyMLP, save_policy
    TMP.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(11)
    p = TMP / 'bc_rand.pt'
    save_policy(PolicyMLP(), p, {'note': 'check_ppo'})
    return str(p)


def case_arch() -> bool:
    """Actor = 3 Linear 8x32, 32x32, 32x1 + tanh; 1377 tham so."""
    cfg = tp.load_config()
    model = tp.build_model(cfg, tp.derive_steps(cfg, 0.005), _dummy_venv(), None)
    s = tp.actor_summary(model)
    ok = (s['linear_shapes'] == [(32, 8), (32, 32), (1, 32)] and s['activations'] == ['Tanh', 'Tanh']
          and s['n_params'] == tp.ACTOR_N_PARAMS == 1377)
    print(f'  arch: Linear {s["linear_shapes"]}, kich hoat {s["activations"]}, {s["n_params"]} tham so')
    return ok


def case_bc_load() -> bool:
    """Mean PPO = BC sau khi nap (<= 1e-6)."""
    from nn.policy import load_policy
    cfg = tp.load_config()
    bc = _bc_file()
    model = tp.build_model(cfg, tp.derive_steps(cfg, 0.005), _dummy_venv(), bc)
    err = tp.bc_match_error(model, load_policy(bc))
    print(f'  bc_load: |mean PPO - BC| max {err:.1e}')
    return err <= 1e-6


def case_warmup_freeze() -> bool:
    """20 k buoc, hoc truoc critic 20 k buoc, 2 env -> actor (ca log_std) khong doi, critic doi."""
    cfg = tp.load_config(n_envs=2, total_sim_s=100.0, critic_warmup_sim_s=100.0, eval_episodes=0,
                         ckpt_every_sim_s=1e9)
    run = TMP / 'warmup'
    shutil.rmtree(run, ignore_errors=True)
    res = tp.train(cfg, _bc_file(), run=run)
    print(f'  warmup_freeze: {res["steps"]} buoc trong {res["wall_s"]:.0f} s; actor doi {res["actor_change"]:.3g}, '
          f'critic doi {res["critic_change"]:.3g}')
    return res['steps'] >= 20000 and res['actor_change'] == 0.0 and res['critic_change'] > 0.0


def case_best_selection() -> bool:
    """Thu tu uu tien: ti le nga thap hon truoc, roi thuong trung binh cao hon."""
    seq = [(0.5, 100.0), (0.25, 50.0), (0.25, 80.0), (0.25, 70.0), (0.0, -10.0), (0.0, -20.0), (0.125, 999.0)]
    best, idx, trace = None, -1, []
    for i, c in enumerate(seq):
        if tp.better(c, best):
            best, idx = c, i
        trace.append(idx)
    print(f'  best_selection: chuoi chon {trace}')
    return trace == [0, 1, 2, 2, 4, 4, 4] and not tp.better((0.0, -10.0), (0.0, -10.0))


def case_time_based_hparams() -> bool:
    """NN_DIV 5 -> gamma 0.9975, n_steps 1024, 5 M buoc; NN_DIV 1 (gia) -> 0.9995, 5120, 25 M; main.c that = 5 ms."""
    cfg = tp.load_config()
    a, b = tp.derive_steps(cfg, 0.005), tp.derive_steps(cfg, 0.001)
    fc = common.fw_constants()
    dt = int(fc['NN_DIV']) * float(fc['tick_s'])
    print(f'  time_based_hparams: 5 ms -> gamma {a["gamma"]:.4f}, n_steps {a["n_steps"]}, tong {a["total_steps"]}; '
          f'1 ms -> {b["gamma"]:.4f}, {b["n_steps"]}, {b["total_steps"]}; main.c dt_nn {dt * 1000:.1f} ms')
    return (abs(a['gamma'] - 0.9975) < 1e-12 and a['n_steps'] == 1024 and a['total_steps'] == 5_000_000
            and abs(b['gamma'] - 0.9995) < 1e-12 and b['n_steps'] == 5120 and b['total_steps'] == 25_000_000
            and abs(dt - 0.005) < 1e-12)


def case_cli_errors() -> bool:
    """--resume file khong ton tai; config thieu total_sim_s -> thoat 2, khong train."""
    TMP.mkdir(parents=True, exist_ok=True)
    c1 = tp.main(['--resume', str(TMP / 'khong_co.zip')])
    d = json.loads(tp.DEFAULT_CONFIG.read_text(encoding='utf-8'))
    d.pop('total_sim_s')
    bad = TMP / 'bad_config.json'
    bad.write_text(json.dumps(d), encoding='utf-8')
    c2 = tp.main(['--config', str(bad), '--bc', 'none'])
    print(f'  cli_errors: resume thieu file -> {c1}; config thieu total_sim_s -> {c2}')
    return c1 == 2 and c2 == 2


CASES: dict[str, Callable[[], bool]] = {
    'arch': case_arch,
    'bc_load': case_bc_load,
    'warmup_freeze': case_warmup_freeze,
    'best_selection': case_best_selection,
    'time_based_hparams': case_time_based_hparams,
    'cli_errors': case_cli_errors,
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
