# -*- coding: utf-8 -*-
"""
Hoc bat chuoc (BC): MLP 8-32-32-1 hoc duty trung binh cua chuoi PID tu teacher.npz (collect_teacher.py), roi chay thu
vong kin trong mo phong (TEST_NN, Python cap lenh).
  cd sim_mujoco && python -m nn.train_bc --data nn/runs/teacher_<ts>/teacher.npz
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np

from nn import common


def split_by_episode(episode: np.ndarray, seed: int, val_frac: float = 0.1) -> np.ndarray:
    """Mat na val: chon ngau nhien ~10 % episode; khong episode nao nam o ca 2 tap."""
    eps = np.unique(episode)
    rng = np.random.default_rng(seed)
    val = rng.choice(eps, max(1, int(round(len(eps) * val_frac))), replace=False)
    vm = np.isin(episode, val)
    assert not (set(episode[vm].tolist()) & set(episode[~vm].tolist())), 'tron episode giua train va val'
    return vm


def train(data: dict[str, np.ndarray], epochs: int, lr: float, batch: int, seed: int,
          patience: int = 8, log: bool = True, hist_noise: float = 0.0) -> tuple['object', dict]:
    """hist_noise > 0: cong nhieu Gaussian vao a(t-1), a(t-2) (cot 6, 7) cua mau TRAIN moi lan lay (kieu DART) -> mang
    bot dua vao lich su lenh (u ~ 1.4 a1 - 0.46 a2 = khau tich phan gan nhu khong ro, rat nhay khi tinh chinh)."""
    import torch
    from nn.policy import PolicyMLP
    common.seed_everything(seed)
    vm = split_by_episode(data['episode'], seed)
    Xt, Yt = torch.tensor(data['obs'][~vm]), torch.tensor(data['u'][~vm])[:, None]
    Xv, Yv = torch.tensor(data['obs'][vm]), torch.tensor(data['u'][vm])[:, None]
    net = PolicyMLP()
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    g = torch.Generator().manual_seed(seed)
    best, best_sd, bad = float('inf'), None, 0
    for ep in range(epochs):
        net.train()
        perm = torch.randperm(len(Xt), generator=g)
        for i in range(0, len(Xt), batch):
            b = perm[i:i + batch]
            xb = Xt[b]
            if hist_noise > 0:
                xb = xb.clone()
                xb[:, 6:8] += hist_noise * torch.randn(len(b), 2, generator=g)
            loss = torch.mean((net(xb) - Yt[b]) ** 2)
            opt.zero_grad()
            loss.backward()
            opt.step()
        sched.step()
        net.eval()
        with torch.no_grad():
            mse = float(torch.mean((net(Xv) - Yv) ** 2))
        if mse < best - 1e-9:
            best, best_sd, bad = mse, {k: v.clone() for k, v in net.state_dict().items()}, 0
        else:
            bad += 1
        if log and (ep % 5 == 0 or ep == epochs - 1):
            print(f'  epoch {ep:3d}  val MSE {mse:.3e}')
        if bad >= patience:
            if log:
                print(f'  dung som o epoch {ep} (val khong giam {patience} epoch)')
            break
    net.load_state_dict(best_sd)
    var = float(torch.var(Yv))
    r2 = 1.0 - best / var
    return net, {'r2_val': r2, 'mse_val': best, 'var_val': var, 'n_train': int(len(Xt)), 'n_val': int(len(Xv)),
                 'n_val_episodes': int(len(np.unique(data['episode'][vm])))}


def closed_loop_one(args: tuple[str, int, float, str | None]) -> dict:
    """Chay chinh sach (file .pt) vong kin: TEST_NN, danh dinh, khong nhieu loan."""
    path, seed, ep_s, env_cfg = args
    from nn.env import BalanceEnv, EnvConfig
    from nn.policy import load_policy
    net = load_policy(path)
    env = BalanceEnv(EnvConfig.load(env_cfg, nominal=True, disturb=False, episode_s=ep_s))
    obs, _ = env.reset(seed=seed)
    th, term, trunc, t = [], False, False, 0.0
    while not (term or trunc):
        obs, _, term, trunc, info = env.step(net.act(obs))
        th.append(info['theta_true_deg'])
        t = info['t']
    env.close()
    th = np.asarray(th)
    return {'seed': seed, 'survived': bool(trunc and not term), 't_end': float(t),
            'angle_std': float(np.std(th[len(th) // 5:])) if len(th) > 50 else None}


def closed_loop(path: Path, seeds: range, ep_s: float, jobs: int, env_cfg: str | None = None) -> list[dict]:
    with mp.get_context('spawn').Pool(min(jobs, len(seeds))) as pool:
        return pool.map(closed_loop_one, [(str(path), s, ep_s, env_cfg) for s in seeds])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True)
    ap.add_argument('--epochs', type=int, default=50)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--batch', type=int, default=1024)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--hist-noise', type=float, default=0.0, help='nhieu Gaussian cong vao a1, a2 khi train (kieu DART)')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--no-closed-loop', action='store_true')
    ap.add_argument('--env-config', help='cau hinh chay thu vong kin, mac dinh nn/config/env_default.json')
    ap.add_argument('--note', help='BAT BUOC: thay doi gi so voi phien ban truoc, vi sao (ghi vao models/HISTORY.md)')
    a = ap.parse_args()
    if not (a.note or '').strip():
        print('LOI: can --note "<thay doi gi, vi sao>" - moi phien ban phai co ghi chu (models/HISTORY.md)', file=sys.stderr)
        return 2
    from nn.policy import save_policy
    with np.load(a.data) as z:
        data = {k: z[k] for k in z.files}
    run = common.new_run_dir('bc')
    w0 = time.time()
    net, m = train(data, a.epochs, a.lr, a.batch, a.seed, hist_noise=a.hist_noise)
    m['hist_noise'] = a.hist_noise
    m['train_s'] = time.time() - w0
    m['data'] = common.rel(a.data)
    m['data_sha256'] = common.sha256_file(a.data)
    print(f'[bc] R2 val = {m["r2_val"]:.4f} (MSE {m["mse_val"]:.3e}), {m["n_train"]} mau train / {m["n_val"]} val '
          f'({m["n_val_episodes"]} episode), {m["train_s"]:.0f} s')
    pt = run / 'bc_policy.pt'
    save_policy(net, pt, m)
    if not a.no_closed_loop:
        res = closed_loop(pt, range(8), 20.0, a.jobs, a.env_config)
        m['closed_loop'] = res
        ok = sum(r['survived'] for r in res)
        stds = [r['angle_std'] for r in res if r['survived'] and r['angle_std'] is not None]
        print(f'[bc] vong kin (danh dinh, 20 s, 8 seed): dung {ok}/8, std goc '
              f'{np.mean(stds) if stds else float("nan"):.2f} do; nga o {[round(r["t_end"], 1) for r in res if not r["survived"]]}')
        save_policy(net, pt, m)
    tm = Path(a.data).parent / 'manifest.json'         # bang C5 + nhieu loan cua du lieu giao vien
    teacher = json.loads(tm.read_text(encoding='utf-8')) if tm.is_file() else {}
    common.write_manifest(run, 'bc', a.seed, vars(a), {'result': {k: v for k, v in m.items() if k != 'closed_loop'},
                                                       'teacher_run': teacher.get('run_id'),
                                                       'randomization': teacher.get('randomization'),
                                                       'teacher_config': teacher.get('config')})
    print('ket qua:', common.rel(pt))
    summary = f'du lieu: {common.rel(a.data)}; R2 val {m["r2_val"]:.4f}; hist_noise {a.hist_noise}'
    print('da luu phien ban:', common.rel(common.archive_version(
        run, ['bc_policy.pt', 'bc_policy.json', 'manifest.json'], a.note, summary)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
