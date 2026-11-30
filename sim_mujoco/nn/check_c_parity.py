# -*- coding: utf-8 -*-
"""
Kiem tra MLP chay bang C (NN_Forward trong main.c, header do export_c.py sinh) khop torch (task R6-01).
  cd sim_mujoco && python -m nn.check_c_parity --policy nn/runs/<run>/<policy>.pt [ten_ca ...]
Ghi <run>/export/parity.json (export_c.py --promote doc file nay).
"""
from __future__ import annotations

import argparse
import ctypes
import glob
import json
import shutil
import sys
from pathlib import Path
from typing import Any, Callable

import numpy as np

from nn import common
from nn import export_c

TOL = 1e-5
TMP = common.RUNS_DIR / 'check_c_parity'
U8 = ctypes.c_uint8


class Ctx:
    def __init__(self, policy: str) -> None:
        from nn.policy import load_policy
        self.policy = policy
        self.header, self.model_id = export_c.export(policy)
        self.hdr_dir = str(self.header.parent)
        self.tag = 'parity_' + self.model_id[-8:]
        self.sd = export_c.load_state(policy)
        self.net = load_policy(policy)
        self.result: dict[str, Any] = {'model_id': self.model_id, 'header': common.rel(self.header)}

    def torch_y(self, X: np.ndarray) -> np.ndarray:
        import torch
        with torch.no_grad():
            return self.net(torch.as_tensor(X.astype(np.float32))).numpy().reshape(-1)


def c_forward(tag: str, inc_dir: str, X: np.ndarray) -> np.ndarray:
    from fw_build import Firmware
    fw = Firmware(tag=tag, inc_dir=inc_dir)
    buf = (ctypes.c_float * 8)()
    out = np.empty(len(X), np.float32)
    for i, v in enumerate(X.astype(np.float32)):
        buf[:] = v.tolist()
        out[i] = fw.lib.sim_nn_forward(buf)
    del fw
    return out


def _vectors(n_uniform: int, n_real: int, seed: int = 0) -> tuple[np.ndarray, str]:
    """n_uniform deu trong +-5 (kep C1) + n_real lay tu teacher.npz moi nhat (quan sat that do firmware tinh)."""
    rng = np.random.default_rng(seed)
    X = [rng.uniform(-5.0, 5.0, (n_uniform, 8))]
    src = 'khong co teacher.npz -> them vector deu'
    files = sorted(glob.glob(str(common.RUNS_DIR / 'teacher_*' / 'teacher.npz')))
    if files:
        with np.load(files[-1]) as z:
            obs = z['obs']
        X.append(obs[rng.choice(len(obs), n_real, replace=False)])
        src = common.rel(files[-1])
    else:
        X.append(rng.uniform(-1.0, 1.0, (n_real, 8)))
    return np.concatenate(X).astype(np.float32), src


def case_roundtrip(c: Ctx) -> bool:
    """Doc nguoc header -> float32 bang dung tung bit state_dict; 1377 so."""
    back = export_c.parse_header(c.header.read_text(encoding='ascii'))
    same = all(back[k].tobytes() == c.sd[k].tobytes() for k in export_c.SHAPES)
    n = sum(v.size for v in back.values())
    print(f'  roundtrip: {n} so, bang tung bit: {same}')
    return same and n == export_c.N_NUMBERS == 1377


def case_reject(c: Ctx) -> bool:
    """.pt co l1.weight [16, 8] hoac NaN -> export thoat 1, khong tao file."""
    import torch
    TMP.mkdir(parents=True, exist_ok=True)
    base = {k: torch.as_tensor(v) for k, v in c.sd.items()}
    ok = True
    for name, sd in (('shape', dict(base, **{'l1.weight': torch.zeros(16, 8)})),
                     ('nan', dict(base, **{'l2.bias': torch.full((32,), float('nan'))}))):
        pt = TMP / f'bad_{name}.pt'
        torch.save(sd, pt)
        out = TMP / f'out_{name}'
        shutil.rmtree(out, ignore_errors=True)
        code = export_c.main(['--policy', str(pt), '--out-dir', str(out)])
        made = (out / 'nn_policy_weights.h').exists()
        print(f'  reject[{name}]: thoat {code}, tao file {made}')
        ok &= code == 1 and not made
    return ok


def case_vector(c: Ctx) -> bool:
    """10 000 vector (8 000 deu +-5, 2 000 quan sat that): |y_C - y_torch| <= 1e-5 (6.3)."""
    X, src = _vectors(8000, 2000)
    dy = np.abs(c_forward(c.tag, c.hdr_dir, X) - c.torch_y(X))
    p50, p99, mx = np.percentile(dy, 50), np.percentile(dy, 99), float(dy.max())
    c.result['vector'] = {'n': len(X), 'real_src': src, 'p50': float(p50), 'p99': float(p99), 'max': mx}
    print(f'  vector parity max|dy|={mx:.2e} <= {TOL:.0e} (p50 {p50:.1e}, p99 {p99:.1e}; {len(X)} vector, that: {src})')
    return mx <= TOL


def case_closed_loop(c: Ctx) -> bool:
    """TEST_NN bang trong so C (nn_ext = 0), danh dinh, seed 0, 10 s: moi buoc NN clamp(torch(g_nn_obs)) = g_nn_u (6.4)."""
    from sim_fw import FwSim
    s = FwSim(seed=0, theta0_deg=0.0, mode=4, nn_ext=False, lib_tag=c.tag, inc_dir=c.hdr_dir)
    s.wait_armed(t_max=s.t + 5.0)
    if s.t_release is None:
        print('  closed_loop: TEST_NN khong arm')
        return False
    O, U = [], []
    prev = s.nn_obs()
    while s.t_rel < 10.0 and not s.fell:
        n = len(s.log['t'])
        while len(s.log['t']) == n and not s.fell:
            s.step()
        o = s.nn_obs()
        if not np.array_equal(o, prev) and s.fw.get('g_armed', U8) == 1:
            O.append(o)
            U.append(s.fw.get('g_nn_u'))
        prev = o
    t_end, fell = s.t_rel, s.fell
    nn_us = s.fw.get('g_nn_us_max', ctypes.c_uint32)
    del s
    if not O:
        print('  closed_loop: khong co buoc NN nao')
        return False
    O = np.array(O, np.float32)
    du = np.abs(np.clip(c.torch_y(O), -1.0, 1.0) - np.array(U, np.float32))
    mx = float(du.max())
    c.result['closed_loop'] = {'nn_steps': len(O), 't_end': float(t_end), 'fell': bool(fell), 'max': mx}
    print(f'  closed-loop parity max|du|={mx:.2e} <= {TOL:.0e} ({len(O)} buoc NN, {t_end:.1f} s, nga {fell}; '
          f'g_nn_us_max {nn_us} - luon 0 trong mo phong, do tren xe)')
    fc = common.fw_constants().require(['NN_DIV', 'tick_s'])
    return mx <= TOL and len(O) >= 0.9 * t_end / (int(fc['NN_DIV']) * float(fc['tick_s']))


def case_tamper(c: Ctx) -> bool:
    """Sua tay 1 so trong header export -> phep kiem vector phai truot (|dy| > 1e-5): chung minh phep kiem co tac dung."""
    d = TMP / 'tamper'
    d.mkdir(parents=True, exist_ok=True)
    txt = c.header.read_text(encoding='ascii')
    b3 = float(c.sd['out.bias'][0])
    old = '%.9e' % b3 + 'f'
    new = '%.9e' % (b3 + 1e-3) + 'f'
    assert txt.count(old) >= 1
    i = txt.index('NN_B3')
    txt = txt[:i] + txt[i:].replace(old, new, 1)
    (d / 'nn_policy_weights.h').write_text(txt, encoding='ascii', newline='\n')
    X, _ = _vectors(1000, 0)
    mx = float(np.abs(c_forward('parity_tamper', str(d), X) - c.torch_y(X)).max())
    print(f'  tamper: sua NN_B3 +1e-3 -> max|dy|={mx:.2e} (phai > {TOL:.0e})')
    return mx > TOL


def case_placeholder(c: Ctx) -> bool:
    """Header trong Core/Inc ton tai va firmware dung duoc voi no (giu cho hoac mo hinh da promote) (6.5)."""
    import re
    import fw_build
    h = common.NN_HEADER.read_text(encoding='utf-8')
    valid = re.search(r'#define NN_MODEL_VALID\s+(\d)U', h)
    mid = re.search(r'#define NN_MODEL_ID\s+"([^"]*)"', h)
    fw = fw_build.Firmware()
    ok = valid is not None and mid is not None and hasattr(fw.lib, 'sim_nn_forward')
    del fw
    print(f'  placeholder: {common.rel(common.NN_HEADER)} NN_MODEL_VALID {valid and valid.group(1)}, '
          f'NN_MODEL_ID "{mid and mid.group(1)}", firmware dung duoc: {ok}')
    return ok


CASES: dict[str, Callable[[Ctx], bool]] = {
    'roundtrip': case_roundtrip,
    'reject': case_reject,
    'vector': case_vector,
    'closed_loop': case_closed_loop,
    'tamper': case_tamper,
    'placeholder': case_placeholder,
}
PARITY_CASES = ('roundtrip', 'vector', 'closed_loop')


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', required=True)
    ap.add_argument('cases', nargs='*')
    a = ap.parse_args(argv)
    c = Ctx(a.policy)
    names = a.cases or list(CASES)
    res = {}
    for n in names:
        res[n] = bool(CASES[n](c))
        print(('OK  ' if res[n] else 'FAIL') + ' ' + n, flush=True)
    ok = sum(res.values())
    print(f'{ok}/{len(names)} OK')
    if all(k in res for k in PARITY_CASES):
        c.result['pass'] = all(res[k] for k in PARITY_CASES)
        c.result['cases'] = res
        (c.header.parent / 'parity.json').write_text(json.dumps(c.result, ensure_ascii=False, indent=2), encoding='utf-8')
    return 0 if ok == len(names) else 1


if __name__ == '__main__':
    sys.exit(main())
