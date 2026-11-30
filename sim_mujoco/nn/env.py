# -*- coding: utf-8 -*-
"""
Moi truong gymnasium boc FwSim (code C THAT cua main.c) cho mang no-ron (spec nn-balance-policy).

- mode "nn"     : TEST_NN, firmware dung o moi buoc NN (NN_DIV ngat) cho Python cap u (g_nn_ext = 1).
- mode "teacher": TEST_BALANCE (chuoi PID), bo qua action, info["teacher_u"] = nhan hoc bat chuoc.
Quan sat = g_nn_obs do FIRMWARE tinh (Contract C1) - Python khong tinh lai.
Thuong: Contract C6 (he so trong config/env_default.json). Vat ly: ngau nhien quanh params.py (C5).
"""
from __future__ import annotations

import ctypes
import gc
import glob
import json
import os
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from typing import Any, Literal

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from nn import common
from nn import randomize
from sim_fw import FwSim

U8 = ctypes.c_uint8
CONFIG_DIR = common.NN_DIR / 'config'


@dataclass
class EnvConfig:
    episode_s: float = 15.0
    nominal: bool = False
    disturb: bool = True
    arm_timeout_s: float = 5.0
    reward: dict[str, float] = field(default_factory=dict)
    disturbance: dict[str, Any] = field(default_factory=dict)
    lib_tag: str = ''
    inc_dir: str | None = None

    @classmethod
    def load(cls, path: str | Path | None = None, **over: Any) -> 'EnvConfig':
        d = json.loads(Path(path or CONFIG_DIR / 'env_default.json').read_text(encoding='utf-8'))
        d.update(over)
        return cls(**d)

    def as_dict(self) -> dict[str, Any]:
        return dict(self.__dict__)


def _cleanup_stale_dlls() -> None:
    """Xoa ban sao DLL inst_* cua tien trinh da thoat (file dang duoc nap -> Windows tu choi xoa, bo qua)."""
    import fw_build
    mine = 'inst_%d_' % os.getpid()
    for f in glob.glob(os.path.join(fw_build.BUILD, 'inst_*')):
        if os.path.basename(f).startswith(mine):
            continue
        try:
            os.remove(f)
        except OSError:
            pass


class BalanceEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, cfg: EnvConfig | None = None, mode: Literal['nn', 'teacher'] = 'nn'):
        super().__init__()
        self.cfg = cfg or EnvConfig.load()
        self.mode = mode
        fc = common.fw_constants().require(['tick_s', 'NN_DIV', 'DUTY_MAX_PCT', 'FALL_ANGLE_DEG', 'NN_V_CMD_MAX_MPS',
                                            'TEST_NN', 'TEST_BALANCE', 'NN_OBS_CLIP'])
        self.tick_s = float(fc['tick_s'])
        self.nn_div = int(fc['NN_DIV'])
        self.dt_nn = self.nn_div * self.tick_s
        self.v_cmd_max = float(fc['NN_V_CMD_MAX_MPS'])
        self.fw_mode = int(fc['TEST_NN'] if mode == 'nn' else fc['TEST_BALANCE'])
        clip = float(fc['NN_OBS_CLIP'])
        self.observation_space = spaces.Box(-clip, clip, (8,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (1,), np.float32)
        rw = {'alive': 1.0, 'theta': 1.0, 'omega': 0.05, 'x': 1.0, 'v': 0.5, 'u': 0.05, 'du': 2.0, 'dw': 0.05,
              'r_fall': -100.0}
        rw.update(self.cfg.reward)
        self.rw = rw
        self.sim: FwSim | None = None
        self.u_prev = 0.0
        self.params: dict[str, float] = {}
        self.dist = randomize.Disturbances()
        self._last_obs = np.zeros(8, np.float32)
        _cleanup_stale_dlls()

    # ------------------------------------------------------------------
    def _close_sim(self) -> None:
        if self.sim is not None:
            self.sim = None
            gc.collect()           # Firmware.__del__: FreeLibrary + xoa inst_*.dll

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        super().reset(seed=seed)
        options = options or {}
        self._close_sim()
        rng = self.np_random
        prm = dict(options.get('params') or randomize.sample_params(rng, nominal=self.cfg.nominal))
        theta0 = float(options.get('theta0_deg', prm.pop('theta0_deg', 0.0)))
        prm.pop('theta0_deg', None)
        if 'disturbances' in options:
            dist = options['disturbances']
        elif self.cfg.disturb:
            dist = randomize.sample_disturbances(rng, self.cfg.episode_s, self.cfg.disturbance, self.v_cmd_max)
        else:
            dist = randomize.Disturbances()
        self.params, self.dist = prm, dist
        s = FwSim(overrides=prm, seed=int(rng.integers(2 ** 31)), theta0_deg=theta0, mode=self.fw_mode,
                  nn_ext=(self.mode == 'nn'), lib_tag=self.cfg.lib_tag, inc_dir=self.cfg.inc_dir)
        s.push = list(dist.pushes)
        s.wait_armed(t_max=s.t + self.cfg.arm_timeout_s)
        if s.t_release is None:
            raise RuntimeError('khong arm duoc trong %.1f s (theta0 %.1f do), params=%s'
                               % (self.cfg.arm_timeout_s, theta0, prm))
        self.sim = s
        self._xref_done: set[int] = set()
        self.u_prev = 0.0
        if self.mode == 'nn':
            if not s.step_to_nn(1.0):
                raise RuntimeError('khong toi duoc buoc NN dau tien, params=%s' % prm)
        else:
            self._align_teacher()
        obs = s.nn_obs()
        self._last_obs = obs
        return obs, {'params': dict(prm, theta0_deg=theta0), 'disturbances': dist.as_dict()}

    def _align_teacher(self) -> None:
        """Che do PID: buoc NN ke tiep = ngat ma g_nn_obs doi (cam bien co nhieu -> luon doi o buoc NN)."""
        s = self.sim
        o0 = s.nn_obs()
        for _ in range(4 * self.nn_div):
            self._tick()
            if not np.array_equal(s.nn_obs(), o0):
                return
        raise RuntimeError('che do PID: g_nn_obs khong doi sau %d ngat' % (4 * self.nn_div))

    def _tick(self) -> None:
        s = self.sim
        n = len(s.log['t'])
        while len(s.log['t']) == n and not s.fell:
            s.step()

    def _apply_schedule(self) -> None:
        s, t = self.sim, self.sim.t_rel
        fw = s.fw
        for i, (ts, dx) in enumerate(self.dist.xref_steps):
            if t >= ts and i not in self._xref_done:
                self._xref_done.add(i)
                fw.set('g_x_ref_m', fw.get('g_x_ref_m') + dx)
        v = 0.0
        for (t0, t1, vv) in self.dist.vcmd:
            if t0 <= t < t1:
                v = vv
        fw.set('g_v_cmd_mps', v)

    # ------------------------------------------------------------------
    def step(self, action):
        s = self.sim
        assert s is not None, 'goi reset() truoc'
        fw = s.fw
        info: dict[str, Any] = {}
        if self.mode == 'nn':
            u = float(np.clip(np.asarray(action, dtype=np.float64).reshape(-1)[0], -1.0, 1.0))
            s.apply_nn(u)
            self._apply_schedule()
            alive = s.step_to_nn(2.0 * self.dt_nn + 0.002)
        else:
            self._apply_schedule()
            for _ in range(self.nn_div):
                self._tick()
                if s.fell:
                    break
            alive = not s.fell
            u = float(fw.get('g_nn_teacher_u'))
            info['teacher_u'] = u
        obs = s.nn_obs() if alive else self._last_obs
        self._last_obs = obs
        th = s.true_pitch_deg()
        om = float(np.degrees(s.data.qvel[4])) if not s.lifted else 0.0
        x, xr = fw.get('g_x_m'), fw.get('g_x_ref_m')
        v, dw = fw.get('g_v_mps'), fw.get('g_rpm1') - fw.get('g_rpm2')
        v_eff = float(obs[5]) * 0.5
        R = self.rw
        r = (R['alive'] - R['theta'] * (th / 10.0) ** 2 - R['omega'] * (om / 200.0) ** 2
             - R['x'] * float(np.clip(x - xr, -1.0, 1.0)) ** 2 - R['v'] * ((v - v_eff) / 0.5) ** 2
             - R['u'] * u ** 2 - R['du'] * (u - self.u_prev) ** 2 - R['dw'] * (dw / 50.0) ** 2)
        self.u_prev = u
        armed = fw.get('g_armed', U8) == 1
        terminated = (not alive) or (not armed) or s.fell or abs(th) > 45.0
        if terminated:
            r += R['r_fall']
        truncated = (not terminated) and s.t_rel >= self.cfg.episode_s - 1e-9
        info.update(theta_true_deg=th, x_err_m=x - xr, v_mps=v, dw_rpm=dw, u=u, fault=int(fw.get('g_fault', U8)),
                    t=s.t_rel)
        return obs, float(r), bool(terminated), bool(truncated), info

    def close(self) -> None:
        self._close_sim()


def make_env(rank: int, cfg_dict: dict[str, Any], mode: str = 'nn') -> BalanceEnv:
    return BalanceEnv(EnvConfig(**cfg_dict), mode=mode)  # type: ignore[arg-type]


def make_vec_env(n_envs: int, cfg: EnvConfig, seed: int, mode: str = 'nn'):
    """SubprocVecEnv (spawn - Windows), env thu i co seed = seed + i."""
    from stable_baselines3.common.vec_env import SubprocVecEnv
    fns = [partial(make_env, i, cfg.as_dict(), mode) for i in range(n_envs)]
    venv = SubprocVecEnv(fns, start_method='spawn')
    venv.seed(seed)
    return venv
