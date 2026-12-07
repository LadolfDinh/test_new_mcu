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
import re
from dataclasses import dataclass, field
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
OSC_HP_HZ = 2.0          # thuong 'osc': loc thong cao toc do nghieng - chi phat rung, khong phat nghieng cham
OSC_SC_DPS = 20.0
DUTY_COAST_PCT = 0.5     # Motor_Set: |duty| < 0.5 % -> tha troi, tu 0.5 % la nhay len vung chet 60 %


def _tol_sq(e: float, a: float, s: float) -> float:
    """e^2 nhung chi phat he so s trong vung +-a (lien tuc o bien); a = 0 -> e^2 nhu cu."""
    e2, a2 = e * e, a * a
    return s * e2 if e2 <= a2 else s * a2 + (e2 - a2)


@dataclass
class EnvConfig:
    episode_s: float = 15.0
    nominal: bool = False
    disturb: bool = True
    arm_timeout_s: float = 5.0
    reward: dict[str, float] = field(default_factory=dict)
    disturbance: dict[str, Any] = field(default_factory=dict)
    randomization: dict[str, Any] = field(default_factory=dict)   # ghi de tung dong randomize.RANDOMIZATION
    backlash: bool = True                                          # False = bo do ro hop so (chi khi nguoi dung yeu cau)
    note: str = ''                                                 # ghi chu phien ban cau hinh
    lib_tag: str = ''
    inc_dir: str | None = None

    @classmethod
    def load(cls, path: str | Path | None = None, **over: Any) -> 'EnvConfig':
        d = json.loads(Path(path or CONFIG_DIR / 'env_default.json').read_text(encoding='utf-8'))
        d.update(over)
        return cls(**d)

    def as_dict(self) -> dict[str, Any]:
        return dict(self.__dict__)

    def sample_params(self, rng: np.random.Generator, nominal: bool | None = None) -> dict[str, float]:
        table = {**randomize.RANDOMIZATION, **{k: tuple(v) for k, v in self.randomization.items()}}
        return randomize.sample_params(rng, nominal=self.nominal if nominal is None else nominal, table=table,
                                       backlash=self.backlash)


def _pid_alive(pid: int) -> bool:
    """Tien trinh pid con chay? (Windows: KHONG dung os.kill(pid, 0) - lenh do TerminateProcess)."""
    if os.name != 'nt':
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return True
    k32 = ctypes.WinDLL('kernel32', use_last_error=True)
    k32.OpenProcess.restype = ctypes.c_void_p
    h = k32.OpenProcess(0x1000, False, pid)            # PROCESS_QUERY_LIMITED_INFORMATION
    if not h:
        return ctypes.get_last_error() == 5            # bi tu choi quyen = van ton tai
    code = ctypes.c_ulong()
    ok = k32.GetExitCodeProcess(ctypes.c_void_p(h), ctypes.byref(code))
    k32.CloseHandle(ctypes.c_void_p(h))
    return bool(ok) and code.value == 259              # STILL_ACTIVE


def _cleanup_stale_dlls() -> None:
    """Xoa ban sao DLL inst_<pid>_* cua tien trinh DA THOAT. Khong dong vao file cua tien trinh dang chay: giua luc
    chep va luc nap DLL (fw_build.Firmware) file chua bi khoa -> xoa luc do lam tien trinh kia nap loi."""
    import fw_build
    for f in glob.glob(os.path.join(fw_build.BUILD, 'inst_*')):
        m = re.match(r'inst_(\d+)_', os.path.basename(f))
        if not m or int(m.group(1)) == os.getpid() or _pid_alive(int(m.group(1))):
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
              'r_fall': -100.0, 'r_min': float('-inf'),
              # 02/12: rung khi giu vi tri (do ro hop so). Mac dinh 0 = thuong cu.
              'theta_tol_deg': 0.0, 'x_tol_m': 0.0, 'tol_scale': 1.0,   # vung chiu dung: phat x tol_scale
              'flip': 0.0,    # moi lan duty doi chieu (nhay +-60 % PWM qua bu vung chet)
              'osc': 0.0,     # (toc do nghieng loc thong cao OSC_HP_HZ / OSC_SC_DPS)^2
              'gap': 0.0,     # moi lan rang hop so chay qua khe ho sang mep kia (thong tin chi mo phong co)
              # 02/12 (nguoi dung): xe dao dong +-10 cm / +-1.5 do quanh diem dat la DUOC PHEP (de tranh rung), khong
              # phai sai so; sai so = lech TRUNG BINH (loc EMA). x_sat_m > 0: phat x ngoai vung chiu dung bi chan tren.
              'x_sat_m': 0.0,
              'xm': 0.0, 'xm_tau_s': 1.0, 'xm_sc_m': 0.05,       # lech x trung binh: xm * (1 - exp(-(x_tb / sc)^2))
              'vm': 0.0, 'vm_tau_s': 1.0, 'vm_sc_mps': 0.05}     # lech toc do trung binh so voi v_cmd
        rw.update(self.cfg.reward)
        self.rw = rw
        self.duty_max = float(fc['DUTY_MAX_PCT'])
        rc = 1.0 / (2.0 * np.pi * OSC_HP_HZ)
        self._hp_a = rc / (rc + self.dt_nn)
        self._kxm = min(1.0, self.dt_nn / rw['xm_tau_s'])
        self._kvm = min(1.0, self.dt_nn / rw['vm_tau_s'])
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
        prm = dict(options.get('params') or self.cfg.sample_params(rng))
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
        self._sign = 0                     # chieu duty thuc gan nhat (0 = chua co)
        self._om_prev = self._om_hp = 0.0
        self._ex_m = self._ev_m = 0.0      # EMA lech x / lech toc do (thuong xm, vm)
        self._gap_half = np.radians(float(s.P.get('BACKLASH_DEG', 0.0)) / 2.0)
        self._gap_side = [0] * len(s.jpq)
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
        ex = float(np.clip(x - xr, -1.0, 1.0))
        flip, gap = self._vib_events(u)
        self._om_hp = self._hp_a * (self._om_hp + om - self._om_prev)
        self._om_prev = om
        self._ex_m += (ex - self._ex_m) * self._kxm
        self._ev_m += ((v - v_eff) - self._ev_m) * self._kvm
        if R['x_sat_m'] > 0:     # ngoai vung chiu dung: d / (d + c) <= 1 -> o xa van con do doc, it cham san r_min
            d = max(abs(ex) - R['x_tol_m'], 0.0)
            px = R['tol_scale'] * min(ex * ex, R['x_tol_m'] ** 2) + d / (d + R['x_sat_m'])
        else:
            px = _tol_sq(ex, R['x_tol_m'], R['tol_scale'])
        pen = {'theta': R['theta'] * _tol_sq(th / 10.0, R['theta_tol_deg'] / 10.0, R['tol_scale']),
               'omega': R['omega'] * (om / 200.0) ** 2, 'x': R['x'] * px, 'v': R['v'] * ((v - v_eff) / 0.5) ** 2,
               'u': R['u'] * u ** 2, 'du': R['du'] * (u - self.u_prev) ** 2, 'dw': R['dw'] * (dw / 50.0) ** 2,
               'flip': R['flip'] * flip, 'osc': R['osc'] * (self._om_hp / OSC_SC_DPS) ** 2, 'gap': R['gap'] * gap,
               'xm': R['xm'] * (1.0 - np.exp(-(self._ex_m / R['xm_sc_m']) ** 2)),
               'vm': R['vm'] * (1.0 - np.exp(-(self._ev_m / R['vm_sc_mps']) ** 2))}
        r = R['alive'] - sum(pen.values())
        self.u_prev = u
        armed = fw.get('g_armed', U8) == 1
        # chan duoi thuong moi buoc (r_min = 0): phat lon (vd x xa) ma lam thuong am thi nga som lai 'loi' hon dung lau
        r = max(r, R['r_min'])
        terminated = (not alive) or (not armed) or s.fell or abs(th) > 45.0
        if terminated:
            r += R['r_fall']
        truncated = (not terminated) and s.t_rel >= self.cfg.episode_s - 1e-9
        info.update(theta_true_deg=th, x_err_m=x - xr, v_mps=v, dw_rpm=dw, u=u, fault=int(fw.get('g_fault', U8)),
                    t=s.t_rel, flip=flip, gap=gap, om_hp_dps=self._om_hp, x_err_mean_m=self._ex_m, pen=pen)
        return obs, float(r), bool(terminated), bool(truncated), info

    def _vib_events(self, u: float) -> tuple[int, int]:
        """(duty doi chieu?, so lan rang hop so sang mep kia cua khe ho) trong buoc NN vua roi.
        Mep khe xet tai moc buoc NN (5 ms) - rang qua 1 do khe khi dung yen mat > 5 ms nen it bo sot."""
        flip = 0
        if abs(u) * self.duty_max >= DUTY_COAST_PCT:
            sg = 1 if u > 0 else -1
            flip = int(self._sign != 0 and sg != self._sign)
            self._sign = sg
        gap = 0
        s, h = self.sim, 0.7 * self._gap_half
        for i, j in enumerate(s.jpq):
            q = s.data.qpos[j]
            side = 1 if q > h else (-1 if q < -h else self._gap_side[i])
            gap += int(self._gap_side[i] != 0 and side != self._gap_side[i])
            self._gap_side[i] = side
        return flip, gap

    def close(self) -> None:
        self._close_sim()


def make_env(rank: int, cfg_dict: dict[str, Any], mode: str = 'nn') -> BalanceEnv:
    return BalanceEnv(EnvConfig(**cfg_dict), mode=mode)  # type: ignore[arg-type]


def _vec_worker(remote: Any, parent_remote: Any, cfg_dict: dict[str, Any], mode: str) -> None:
    """Cung giao thuc lenh voi _worker cua SB3 SubprocVecEnv, nhung module nay khong nap torch/SB3:
    worker cua SB3 nap ca torch (~250 MB/tien trinh) - 10 env + danh gia vuot RAM con trong cua may."""
    parent_remote.close()
    env = BalanceEnv(EnvConfig(**cfg_dict), mode=mode)  # type: ignore[arg-type]
    reset_info: dict[str, Any] = {}
    while True:
        try:
            cmd, data = remote.recv()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd == 'step':
            obs, rew, term, trunc, info = env.step(data)
            done = term or trunc
            info['TimeLimit.truncated'] = trunc and not term
            if done:
                info['terminal_observation'] = obs
                obs, reset_info = env.reset()
            remote.send((obs, rew, done, info, reset_info))
        elif cmd == 'reset':
            obs, reset_info = env.reset(seed=data[0], **({'options': data[1]} if data[1] else {}))
            remote.send((obs, reset_info))
        elif cmd == 'close':
            env.close()
            remote.close()
            break
        elif cmd == 'get_spaces':
            remote.send((env.observation_space, env.action_space))
        elif cmd == 'env_method':
            remote.send(getattr(env, data[0])(*data[1], **data[2]))
        elif cmd == 'get_attr':
            remote.send(getattr(env, data))
        elif cmd == 'has_attr':
            remote.send(hasattr(env, data))
        elif cmd == 'set_attr':
            remote.send(setattr(env, data[0], data[1]))  # type: ignore[func-returns-value]
        elif cmd == 'is_wrapped':
            remote.send(False)
        else:
            raise NotImplementedError(f'`{cmd}` chua ho tro trong worker')


def make_vec_env(n_envs: int, cfg: EnvConfig, seed: int, mode: str = 'nn'):
    """SubprocVecEnv (spawn - Windows), env thu i co seed = seed + i; worker khong nap torch (_vec_worker)."""
    import multiprocessing as mp
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecEnv

    class LightSubprocVecEnv(SubprocVecEnv):
        def __init__(self) -> None:          # thay __init__ cua SB3: chi khac ham worker
            self.waiting = False
            self.closed = False
            ctx = mp.get_context('spawn')
            self.remotes, self.work_remotes = zip(*[ctx.Pipe() for _ in range(n_envs)])
            self.processes = []
            for wr, r in zip(self.work_remotes, self.remotes):
                p = ctx.Process(target=_vec_worker, args=(wr, r, cfg.as_dict(), mode), daemon=True)
                p.start()
                self.processes.append(p)
                wr.close()
            self.remotes[0].send(('get_spaces', None))
            obs_space, act_space = self.remotes[0].recv()
            VecEnv.__init__(self, n_envs, obs_space, act_space)

    venv = LightSubprocVecEnv()
    venv.seed(seed)
    return venv
