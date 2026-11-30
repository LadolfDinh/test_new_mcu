# -*- coding: utf-8 -*-
"""
Kiem tra BC / PolicyMLP (task R4-01): tai lap trong so, tach train/val theo episode, chuyen doi SB3 <-> PolicyMLP,
nap an toan (weights_only).   cd sim_mujoco && python -m nn.check_bc
"""
from __future__ import annotations

import sys
from typing import Callable

import numpy as np
import torch

from nn import common
from nn.policy import PolicyMLP, from_sb3, load_policy, save_policy, to_sb3
from nn.train_bc import split_by_episode, train


def _toy_data(n_ep: int = 12, n: int = 400) -> dict[str, np.ndarray]:
    rng = np.random.default_rng(7)
    obs = rng.uniform(-1, 1, (n_ep * n, 8)).astype(np.float32)
    u = np.tanh(obs @ rng.normal(0, 0.5, 8) + 0.1 * rng.normal(size=len(obs))).astype(np.float32)
    return {'obs': obs, 'u': u, 'episode': np.repeat(np.arange(n_ep), n).astype(np.int32)}


def case_reproducible() -> bool:
    """train_bc 2 lan cung seed -> state_dict giong het tung phan tu."""
    d = _toy_data()
    a, _ = train(d, 3, 1e-3, 256, seed=5, log=False)
    b, _ = train(d, 3, 1e-3, 256, seed=5, log=False)
    same = all(torch.equal(a.state_dict()[k], b.state_dict()[k]) for k in a.state_dict())
    print(f'  reproducible: 2 lan train cung seed giong het: {same}')
    return same


def case_split() -> bool:
    """Tap episode cua train va val khong giao nhau, val ~10 %."""
    ep = np.repeat(np.arange(200), 50)
    vm = split_by_episode(ep, 0)
    inter = set(ep[vm].tolist()) & set(ep[~vm].tolist())
    n_val = len(np.unique(ep[vm]))
    print(f'  split: episode val {n_val}/200, giao nhau {len(inter)}')
    return not inter and n_val == 20


def case_sb3_roundtrip() -> bool:
    """BC -> actor SB3 PPO -> PolicyMLP: dau ra mean giong nhau (<= 1e-6) tren 1000 obs."""
    import gymnasium as gym
    from stable_baselines3 import PPO

    class Dummy(gym.Env):
        observation_space = gym.spaces.Box(-5, 5, (8,), np.float32)
        action_space = gym.spaces.Box(-1, 1, (1,), np.float32)

        def reset(self, *, seed=None, options=None):
            return np.zeros(8, np.float32), {}

        def step(self, a):
            return np.zeros(8, np.float32), 0.0, True, False, {}

    ppo = PPO('MlpPolicy', Dummy(), policy_kwargs=dict(net_arch=dict(pi=[32, 32], vf=[64, 64]),
                                                       activation_fn=torch.nn.Tanh), device='cpu', seed=0)
    torch.manual_seed(3)
    bc = PolicyMLP()
    to_sb3(bc, ppo)
    back = from_sb3(ppo)
    x = torch.as_tensor(np.random.default_rng(1).uniform(-5, 5, (1000, 8)).astype(np.float32))
    with torch.no_grad():
        mean = ppo.policy.get_distribution(x).distribution.mean
        e1 = float(torch.max(torch.abs(mean - bc(x))))
        e2 = float(torch.max(torch.abs(back(x) - bc(x))))
    print(f'  sb3_roundtrip: |mean SB3 - BC| max {e1:.1e}, |from_sb3 - BC| max {e2:.1e}')
    return e1 <= 1e-6 and e2 == 0.0


def case_safe_load() -> bool:
    """load_policy tu choi file .pt chua doi tuong pickle tuy y (weights_only)."""
    d = common.RUNS_DIR / 'check_bc'
    d.mkdir(parents=True, exist_ok=True)
    good = d / 'ok.pt'
    save_policy(PolicyMLP(), good, {'note': 'test'})
    load_policy(good)

    class Evil:
        def __reduce__(self):
            return (print, ('!!! code tuy y da chay !!!',))
    bad = d / 'evil.pt'
    torch.save({'l1.weight': Evil()}, bad)
    try:
        load_policy(bad)
        refused = False
    except Exception:
        refused = True
    print(f'  safe_load: file hop le nap duoc; file pickle doc bi tu choi: {refused}')
    return refused


CASES: dict[str, Callable[[], bool]] = {
    'reproducible': case_reproducible,
    'split': case_split,
    'sb3_roundtrip': case_sb3_roundtrip,
    'safe_load': case_safe_load,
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
