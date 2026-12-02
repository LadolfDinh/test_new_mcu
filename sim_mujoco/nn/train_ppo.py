# -*- coding: utf-8 -*-
"""
Tinh chinh PPO (stable-baselines3) tu chinh sach BC tren BalanceEnv ngau nhien hoa (task R5-01).
  cd sim_mujoco && python -m nn.train_ppo --bc nn/runs/bc_<ts>/bc_policy.pt [--config nn/config/ppo_default.json]
  chay thu ngan : ... --set total_sim_s=1000 --set critic_warmup_sim_s=200
  tiep tuc      : python -m nn.train_ppo --resume nn/runs/ppo_<ts>/ckpt/ppo_<n>_steps.zip
Sieu tham so tinh theo THOI GIAN (s) trong config, doi ra buoc theo dt_nn = NN_DIV x tick_s cua main.c (red team #2).
File nay la __main__ cua moi tien trinh con (spawn) -> torch/SB3 chi duoc nap ben trong ham.
"""
from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

from nn import common

DEFAULT_CONFIG = common.NN_DIR / 'config' / 'ppo_default.json'
REQUIRED_KEYS = ('n_envs', 'horizon_s', 'rollout_s', 'batch_size', 'n_epochs', 'learning_rate', 'learning_rate_final',
                 'gae_lambda', 'clip_range', 'ent_coef', 'vf_coef', 'max_grad_norm', 'target_kl', 'log_std_init',
                 'total_sim_s', 'critic_warmup_sim_s', 'eval_every_sim_s', 'eval_episodes', 'eval_seed0',
                 'ckpt_every_sim_s', 'seed', 'env_config', 'reward_scale')
ACTOR_N_PARAMS = 8 * 32 + 32 + 32 * 32 + 32 + 32 + 1          # 1377 (khong tinh log_std)
EVAL_COLS = ('step', 'sim_s', 'wall_s', 'fall_rate', 'mean_return', 'mean_t_end', 'actor_frozen', 'best')


class ConfigError(ValueError):
    pass


def load_config(path: str | Path | None = None, **over: Any) -> dict[str, Any]:
    p = Path(path or DEFAULT_CONFIG)
    if not p.is_file():
        raise ConfigError(f'khong thay file cau hinh {p}')
    d = json.loads(p.read_text(encoding='utf-8'))
    d.update(over)
    missing = [k for k in REQUIRED_KEYS if k not in d]
    if missing:
        raise ConfigError(f'cau hinh {p.name} thieu khoa: {", ".join(missing)}')
    return d


def env_config_path(cfg: dict[str, Any]) -> Path:
    p = Path(cfg['env_config'])
    return p if p.is_absolute() else common.SIM_DIR / p


def derive_steps(cfg: dict[str, Any], dt_nn: float) -> dict[str, Any]:
    """Doi dai luong theo thoi gian -> so buoc NN. n_steps tinh cho MOT env; cac dai luong *_steps khac la tong moi env."""
    def steps(sim_s: float) -> int:
        return int(round(sim_s / dt_nn))
    return {'dt_nn': dt_nn, 'gamma': 1.0 - dt_nn / cfg['horizon_s'], 'n_steps': steps(cfg['rollout_s']),
            'total_steps': steps(cfg['total_sim_s']), 'warmup_steps': steps(cfg['critic_warmup_sim_s']),
            'eval_every_steps': steps(cfg['eval_every_sim_s']), 'ckpt_every_steps': steps(cfg['ckpt_every_sim_s'])}


def better(a: tuple[float, float], b: tuple[float, float] | None) -> bool:
    """(fall_rate, mean_return): a tot hon b neu nga it hon, bang nhau thi thuong trung binh cao hon."""
    return b is None or (a[0], -a[1]) < (b[0], -b[1])


class LinearLR:
    """lr giam tuyen tinh lr0 -> lr1 theo tien do TOAN BO lan train (SB3 progress_remaining 1 -> 0)."""

    def __init__(self, lr0: float, lr1: float) -> None:
        self.lr0, self.lr1 = lr0, lr1

    def __call__(self, progress_remaining: float) -> float:
        return self.lr1 + (self.lr0 - self.lr1) * progress_remaining


# ------------------------------ danh gia (tien trinh con, khong nap torch) ------------------------------
def _np_act(sd: dict[str, np.ndarray], obs: np.ndarray) -> float:
    h = np.tanh(sd['l1.weight'] @ obs + sd['l1.bias'])
    h = np.tanh(sd['l2.weight'] @ h + sd['l2.bias'])
    return float(np.clip((sd['out.weight'] @ h + sd['out.bias'])[0], -1.0, 1.0))


def _eval_episode(args: tuple[dict[str, np.ndarray], int, str]) -> dict[str, Any]:
    sd, seed, env_cfg = args
    from nn.env import BalanceEnv, EnvConfig
    env = BalanceEnv(EnvConfig.load(env_cfg, nominal=False, disturb=True))
    obs, _ = env.reset(seed=seed)
    ret, term, trunc, t = 0.0, False, False, 0.0
    while not (term or trunc):
        obs, r, term, trunc, info = env.step(np.array([_np_act(sd, obs)], np.float32))
        ret += r
        t = info['t']
    env.close()
    return {'seed': seed, 'fell': bool(term), 'ret': float(ret), 't_end': float(t)}


class Evaluator:
    """Bo danh gia co dinh: eval_episodes episode, vat ly ngau nhien + nhieu loan, seed eval_seed0.., deterministic."""

    def __init__(self, n: int, seed0: int, env_cfg: Path) -> None:
        self.seeds = list(range(seed0, seed0 + n))
        self.env_cfg = str(env_cfg)
        self.pool = mp.get_context('spawn').Pool(min(n, 8))     # <= 8 tien trinh: may con it RAM trong

    def __call__(self, sd: dict[str, np.ndarray]) -> dict[str, Any]:
        res = self.pool.map(_eval_episode, [(sd, s, self.env_cfg) for s in self.seeds])
        return {'fall_rate': float(np.mean([r['fell'] for r in res])), 'mean_return': float(np.mean([r['ret'] for r in res])),
                'mean_t_end': float(np.mean([r['t_end'] for r in res])), 'episodes': res}

    def close(self) -> None:
        self.pool.close()
        self.pool.join()


# ------------------------------ mo hinh (torch/SB3) ------------------------------
def policy_kwargs(cfg: dict[str, Any], ortho_init: bool) -> dict[str, Any]:
    import torch
    return dict(net_arch=dict(pi=[32, 32], vf=[64, 64]), activation_fn=torch.nn.Tanh,
                log_std_init=float(cfg['log_std_init']), ortho_init=ortho_init)


def build_model(cfg: dict[str, Any], d: dict[str, Any], venv: Any, bc_path: str | None):
    from stable_baselines3 import PPO
    model = PPO('MlpPolicy', venv, learning_rate=LinearLR(cfg['learning_rate'], cfg['learning_rate_final']),
                n_steps=d['n_steps'], batch_size=cfg['batch_size'], n_epochs=cfg['n_epochs'], gamma=d['gamma'],
                gae_lambda=cfg['gae_lambda'], clip_range=cfg['clip_range'], ent_coef=cfg['ent_coef'],
                vf_coef=cfg['vf_coef'], max_grad_norm=cfg['max_grad_norm'], target_kl=cfg['target_kl'],
                policy_kwargs=policy_kwargs(cfg, ortho_init=bc_path is None), device='cpu', seed=cfg['seed'], verbose=0)
    if bc_path is not None:
        from nn.policy import load_policy, to_sb3
        bc = load_policy(bc_path)
        to_sb3(bc, model)
        err = bc_match_error(model, bc)
        if err > 1e-6:
            raise RuntimeError(f'nap BC vao actor PPO sai: |mean - BC| max {err:.2e} > 1e-6')
        print(f'[ppo] da nap BC {common.rel(bc_path)}: |mean PPO - BC| max {err:.1e} tren 1000 obs', flush=True)
    return model


def bc_match_error(model: Any, net: Any, n: int = 1000, seed: int = 1) -> float:
    import torch
    x = torch.as_tensor(np.random.default_rng(seed).uniform(-5, 5, (n, 8)).astype(np.float32))
    with torch.no_grad():
        mean = model.policy.get_distribution(x).distribution.mean
        return float(torch.max(torch.abs(mean - net(x))))


def scale_rewards(venv: Any, k: float) -> Any:
    """Nhan thuong voi hang k CHI phia bo hoc: gia tri V ~ 0.8 / (1 - gamma) ~ 300 lam critic (Adam, lr nho) khong kip hoc
    (chay thu 30/11: explained variance ~ 0). Nhan hang khong doi chinh sach toi uu, khong doi he so C6, khong chuan hoa obs."""
    from stable_baselines3.common.vec_env import VecEnvWrapper

    class VecRewardScale(VecEnvWrapper):
        def reset(self):
            return self.venv.reset()

        def step_wait(self):
            obs, rew, done, info = self.venv.step_wait()
            return obs, rew * k, done, info

    return VecRewardScale(venv)


def actor_tensors(model: Any) -> list[Any]:
    pol = model.policy
    return list(pol.mlp_extractor.policy_net.parameters()) + list(pol.action_net.parameters()) + [pol.log_std]


def critic_tensors(model: Any) -> list[Any]:
    pol = model.policy
    return list(pol.mlp_extractor.value_net.parameters()) + list(pol.value_net.parameters())


def set_actor_frozen(model: Any, frozen: bool) -> None:
    for p in actor_tensors(model):
        p.requires_grad_(not frozen)


def abs_diff(a: list[Any], b: list[Any]) -> float:
    return float(sum(float((x.detach() - y.detach()).abs().sum()) for x, y in zip(a, b)))


def actor_summary(model: Any) -> dict[str, Any]:
    import torch
    pol = model.policy
    mods = list(pol.mlp_extractor.policy_net) + [pol.action_net]
    lin = [m for m in mods if isinstance(m, torch.nn.Linear)]
    return {'linear_shapes': [tuple(m.weight.shape) for m in lin],
            'activations': [type(m).__name__ for m in mods if not isinstance(m, torch.nn.Linear)],
            'n_params': int(sum(p.numel() for m in lin for p in m.parameters()))}


def _make_callback(run: Path, d: dict[str, Any], evaluator: Evaluator | None, best: tuple[float, float] | None,
                   bc_rel: str | None, w0: float):
    from stable_baselines3.common.callbacks import BaseCallback
    from nn.policy import from_sb3, save_policy, state_sha256

    class TrainCallback(BaseCallback):
        """Hoc truoc critic (dong bang actor), danh gia dinh ky, luu best_policy.pt."""

        def __init__(self) -> None:
            super().__init__(verbose=0)
            self.best = best
            self.frozen = False
            self.snap: list[Any] = []
            self.warmup_actor_diff: float | None = None
            self.next_eval = 0
            self.last_eval = -1
            self.history: list[dict[str, Any]] = []

        def _on_training_start(self) -> None:
            if self.num_timesteps < d['warmup_steps']:
                set_actor_frozen(self.model, True)
                self.frozen = True
                self.snap = [p.detach().clone() for p in actor_tensors(self.model)]
                print(f'[ppo] hoc truoc critic toi buoc {d["warmup_steps"]} (actor dong bang)', flush=True)
            if evaluator is not None and self.num_timesteps == 0:
                self._evaluate()                  # buoc 0 = chinh sach BC (moc so sanh)
            ev = d['eval_every_steps']
            self.next_eval = (self.num_timesteps // ev + 1) * ev

        def _on_rollout_start(self) -> None:
            # mo bang o DAU rollout: moi lan train() truoc do (ca rollout cuoi cua giai doan hoc truoc) deu dong bang actor
            n = int(self.model.num_timesteps)
            if self.frozen and n >= d['warmup_steps']:
                self.warmup_actor_diff = abs_diff(actor_tensors(self.model), self.snap)
                if self.warmup_actor_diff != 0.0:
                    raise RuntimeError(f'actor doi trong luc hoc truoc critic (tong |chenh| {self.warmup_actor_diff})')
                set_actor_frozen(self.model, False)
                self.frozen = False
                print(f'[ppo] buoc {n}: het hoc truoc critic, actor khong doi (tong |chenh| = 0) '
                      f'-> mo bang actor', flush=True)

        def _on_step(self) -> bool:
            if evaluator is not None and self.num_timesteps >= self.next_eval:
                self._evaluate()
                while self.next_eval <= self.num_timesteps:
                    self.next_eval += d['eval_every_steps']
            return True

        def _on_training_end(self) -> None:
            if evaluator is not None and self.last_eval != self.num_timesteps:
                self._evaluate()

        def _evaluate(self) -> None:
            n = self.num_timesteps
            net = from_sb3(self.model)
            sd = {k: v.detach().numpy().copy() for k, v in net.state_dict().items()}
            r = evaluator(sd)
            cand = (r['fall_rate'], r['mean_return'])
            is_best = better(cand, self.best)
            if is_best:
                self.best = cand
                sha = state_sha256(net.state_dict())
                save_policy(net, run / 'best_policy.pt', {
                    'step': n, 'sim_s': n * d['dt_nn'], 'fall_rate': r['fall_rate'], 'mean_return': r['mean_return'],
                    'mean_t_end': r['mean_t_end'], 'model_id': f'{run.name}_{sha[:8]}', 'source': 'bc' if n == 0 else 'ppo',
                    'bc': bc_rel, 'eval_seeds': evaluator.seeds, 'episodes': r['episodes']})
            row = {'step': n, 'sim_s': round(n * d['dt_nn'], 2), 'wall_s': round(time.time() - w0, 1),
                   'fall_rate': r['fall_rate'], 'mean_return': round(r['mean_return'], 3),
                   'mean_t_end': round(r['mean_t_end'], 3), 'actor_frozen': int(self.frozen), 'best': int(is_best)}
            path = run / 'eval_log.csv'
            new = not path.exists()
            with path.open('a', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=EVAL_COLS)
                if new:
                    w.writeheader()
                w.writerow(row)
            self.history.append(row)
            self.last_eval = n
            self.logger.record('eval/fall_rate', r['fall_rate'])
            self.logger.record('eval/mean_return', r['mean_return'])
            print(f'[eval] buoc {n:>8d} ({row["sim_s"]:>8.0f} sim-s, {row["wall_s"]:>6.0f} s): nga {r["fall_rate"]:.3f}, '
                  f'thuong TB {r["mean_return"]:9.1f}, t TB {r["mean_t_end"]:5.2f} s{"  <- best" if is_best else ""}',
                  flush=True)

    return TrainCallback()


def train(cfg: dict[str, Any], bc_path: str | None = None, resume: str | None = None,
          run: Path | None = None, note: str | None = None) -> dict[str, Any]:
    """Chay PPO; tra ve tom tat. resume: tiep tuc tu checkpoint .zip do chinh pipeline nay tao."""
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback
    from stable_baselines3.common.logger import configure
    from stable_baselines3.common.vec_env import VecMonitor
    from nn import randomize
    from nn.env import EnvConfig, make_vec_env

    fc = common.fw_constants().require(['tick_s', 'NN_DIV'])
    d = derive_steps(cfg, int(fc['NN_DIV']) * float(fc['tick_s']))
    ecfg_path = env_config_path(cfg)
    ecfg = EnvConfig.load(ecfg_path)
    if resume is not None:
        run = Path(resume).resolve().parent.parent
    elif run is None:
        run = common.new_run_dir('ppo')
    run.mkdir(parents=True, exist_ok=True)
    common.seed_everything(int(cfg['seed']))
    print(f'[ppo] dt_nn {d["dt_nn"] * 1000:.1f} ms -> gamma {d["gamma"]:.5f}, n_steps/env {d["n_steps"]}, '
          f'tong {d["total_steps"]} buoc, hoc truoc critic {d["warmup_steps"]}, danh gia moi {d["eval_every_steps"]}, '
          f'checkpoint moi {d["ckpt_every_steps"]} buoc; {cfg["n_envs"]} env', flush=True)

    best: tuple[float, float] | None = None
    if resume is not None and (run / 'best_policy.json').is_file():
        bj = json.loads((run / 'best_policy.json').read_text(encoding='utf-8'))
        best = (bj['fall_rate'], bj['mean_return'])
    # VecMonitor ben trong -> ep_rew_mean trong log SB3 la thuong goc (C6), chua nhan reward_scale
    venv = scale_rewards(VecMonitor(make_vec_env(int(cfg['n_envs']), ecfg, seed=int(cfg['seed']), mode='nn')),
                         float(cfg['reward_scale']))
    evaluator = Evaluator(int(cfg['eval_episodes']), int(cfg['eval_seed0']), ecfg_path) if cfg['eval_episodes'] > 0 else None
    try:
        if resume is not None:
            model = PPO.load(resume, env=venv, device='cpu')
            venv.seed(int(cfg['seed']) + int(model.num_timesteps))       # episode moi, khong lap lai tu dau
            print(f'[ppo] tiep tuc tu {common.rel(resume)} o buoc {model.num_timesteps}', flush=True)
        else:
            model = build_model(cfg, d, venv, bc_path)
        model.set_logger(configure(str(run / 'sb3'), ['stdout', 'csv']))
        bc_rel = common.rel(bc_path) if bc_path else None
        extra = {'derived': d, 'env_config': ecfg.as_dict(), 'env_config_file': common.rel(ecfg_path),
                 'randomization': {k: list(v) if isinstance(v, tuple) else v
                                   for k, v in {**randomize.RANDOMIZATION, **ecfg.randomization}.items()},
                 'bc': bc_rel, 'bc_sha256': common.sha256_file(bc_path) if bc_path else None,
                 'resume': common.rel(resume) if resume else None, 'actor': actor_summary(model), 'note': note}
        common.write_manifest(run, 'ppo', int(cfg['seed']), cfg, extra)
        actor0 = [p.detach().clone() for p in actor_tensors(model)]
        critic0 = [p.detach().clone() for p in critic_tensors(model)]
        w0 = time.time()
        cb = _make_callback(run, d, evaluator, best, bc_rel, w0)
        ckpt = CheckpointCallback(save_freq=max(1, d['ckpt_every_steps'] // int(cfg['n_envs'])),
                                  save_path=str(run / 'ckpt'), name_prefix='ppo')
        left = d['total_steps'] - int(model.num_timesteps)
        if left > 0:
            model.learn(left, callback=[ckpt, cb], reset_num_timesteps=False, log_interval=1)
        wall = time.time() - w0
        model.save(run / 'ckpt' / f'ppo_{model.num_timesteps}_steps_final')
        from nn.policy import from_sb3, save_policy
        save_policy(from_sb3(model), run / 'final_policy.pt', {'step': int(model.num_timesteps)})
        sim_s = left * d['dt_nn']
        res = {'steps': int(model.num_timesteps), 'wall_s': wall, 'sim_s': sim_s,
               'sim_s_per_wall_s': sim_s / wall if wall > 0 else None, 'best': cb.best,
               'warmup_actor_diff': cb.warmup_actor_diff, 'actor_change': abs_diff(actor_tensors(model), actor0),
               'critic_change': abs_diff(critic_tensors(model), critic0), 'eval': cb.history,
               'torch_threads': torch.get_num_threads()}
        extra['result'] = {k: v for k, v in res.items() if k != 'eval'}
        common.write_manifest(run, 'ppo', int(cfg['seed']), cfg, extra)
        res['run'] = run
        res['model'] = model
        return res
    finally:
        venv.close()
        if evaluator is not None:
            evaluator.close()


def _resume_allowed(path: str | Path) -> bool:
    """PPO.load giai pickle (cloudpickle) -> chi nhan checkpoint do chinh pipeline tao: trong nn/runs/ hoac nn/models/ (10.1)."""
    p = Path(path).resolve()
    return any(p.is_relative_to(d.resolve()) for d in (common.RUNS_DIR, common.MODELS_DIR))


def _parse_set(items: list[str]) -> dict[str, Any]:
    out = {}
    for it in items:
        k, _, v = it.partition('=')
        out[k.strip()] = json.loads(v)
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=str(DEFAULT_CONFIG))
    ap.add_argument('--bc', help='bc_policy.pt, hoac "none" = PPO tu dau (chi khi nguoi dung dong y)')
    ap.add_argument('--resume', help='checkpoint .zip do pipeline nay tao')
    ap.add_argument('--set', action='append', default=[], metavar='KHOA=GIA_TRI', help='ghi de config (JSON)')
    ap.add_argument('--note', help='BAT BUOC: thay doi gi so voi phien ban truoc, vi sao (ghi vao models/HISTORY.md)')
    a = ap.parse_args(argv)
    try:
        cfg = load_config(a.config, **_parse_set(a.set))
    except (ConfigError, json.JSONDecodeError) as e:
        print(f'LOI: {e}', file=sys.stderr)
        return 2
    if a.resume:
        if not Path(a.resume).is_file():
            print(f'LOI: khong thay checkpoint {a.resume}', file=sys.stderr)
            return 2
        if not _resume_allowed(a.resume):
            print('LOI: --resume chi nhan checkpoint trong sim_mujoco/nn/runs/ hoac nn/models/ (PPO.load giai pickle)',
                  file=sys.stderr)
            return 2
        bc = None
    else:
        if not a.bc:
            print('LOI: can --bc <bc_policy.pt> (hoac --bc none) hoac --resume <ckpt.zip>', file=sys.stderr)
            return 2
        bc = None if a.bc == 'none' else a.bc
        if bc is not None and not Path(bc).is_file():
            print(f'LOI: khong thay {bc}', file=sys.stderr)
            return 2
        if bc is None:
            print('CANH BAO: PPO tu dau (--bc none) - chi dung khi nguoi dung da dong y', flush=True)
    if not (a.note or '').strip():
        print('LOI: can --note "<thay doi gi, vi sao>" - moi phien ban phai co ghi chu (models/HISTORY.md)', file=sys.stderr)
        return 2
    res = train(cfg, bc, a.resume, note=a.note)
    b = res['best']
    bj = res['run'] / 'best_policy.json'
    step = json.loads(bj.read_text(encoding='utf-8'))['step'] if bj.is_file() else None
    print(f'best: step={step}, fall_rate={b[0] if b else None}, mean_return={b[1] if b else None}')
    print(f'[ppo] {res["steps"]} buoc, {res["wall_s"] / 60:.1f} phut ({res["sim_s_per_wall_s"] or 0:.2f} sim-s/s)')
    print('ket qua:', common.rel(res['run'] / 'best_policy.pt'))
    ecfg = json.loads((res['run'] / 'manifest.json').read_text(encoding='utf-8')).get('env_config') or {}
    summary = (f'goc: {common.rel(bc) if bc else common.rel(a.resume) if a.resume else "tu dau"}; '
               f'env: {common.rel(env_config_path(cfg))}; thuong: {json.dumps(ecfg.get("reward"))}; '
               f'best step {step}: nga {b[0] if b else None}, return {b[1] if b else None}')
    print('da luu phien ban:', common.rel(common.archive_version(
        res['run'], ['best_policy.pt', 'best_policy.json', 'manifest.json'], a.note, summary)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
