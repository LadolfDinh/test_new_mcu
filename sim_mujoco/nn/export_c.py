# -*- coding: utf-8 -*-
"""
Xuat PolicyMLP (.pt) -> header C nn_policy_weights.h dung Contract C4 (task R6-01).
  cd sim_mujoco && python -m nn.export_c --policy nn/runs/<run>/<policy>.pt
      -> nn/runs/<run>/export/nn_policy_weights.h   (mac dinh KHONG dung vao firmware)
  --promote : ghi de testNewBrain/Core/Inc/nn_policy_weights.h + chep .pt/.json vao nn/models/ - chi khi
              check_c_parity va evaluate cua dung mo hinh nay da dat (--force de bo qua, in canh bao).
Khong sua tay header sinh ra.
"""
from __future__ import annotations

import argparse
import datetime
import glob
import json
import re
import shutil
import sys
from pathlib import Path
from typing import Any

import numpy as np

from nn import common

SHAPES: dict[str, tuple[int, ...]] = {'l1.weight': (32, 8), 'l1.bias': (32,), 'l2.weight': (32, 32), 'l2.bias': (32,),
                                      'out.weight': (1, 32), 'out.bias': (1,)}
C_NAMES = (('NN_W1', 'l1.weight', '[NN_H1][NN_IN]'), ('NN_B1', 'l1.bias', '[NN_H1]'),
           ('NN_W2', 'l2.weight', '[NN_H2][NN_H1]'), ('NN_B2', 'l2.bias', '[NN_H2]'),
           ('NN_W3', 'out.weight', '[NN_H2]'), ('NN_B3', 'out.bias', '[1]'))
N_NUMBERS = sum(int(np.prod(s)) for s in SHAPES.values())          # 1377
_NUM = re.compile(r'[-+]?\d\.\d{9}e[-+]\d+f')
RED, RESET = '\033[91m', '\033[0m'


class ExportError(ValueError):
    pass


def load_state(path: str | Path) -> dict[str, np.ndarray]:
    """state_dict -> numpy float32; chi torch.load(weights_only=True); kiem khoa, shape, huu han (6.2)."""
    import torch
    sd = torch.load(Path(path), weights_only=True, map_location='cpu')
    if not isinstance(sd, dict) or set(sd) != set(SHAPES):
        raise ExportError(f'khoa state_dict khac {sorted(SHAPES)}: {sorted(sd) if isinstance(sd, dict) else type(sd)}')
    out = {}
    for k, shp in SHAPES.items():
        a = sd[k].detach().cpu().numpy().astype(np.float32)
        if a.shape != shp:
            raise ExportError(f'{k} co shape {list(a.shape)}, can {list(shp)} (mang 8-32-32-1)')
        if not np.all(np.isfinite(a)):
            raise ExportError(f'{k} co trong so khong huu han (NaN/Inf)')
        out[k] = a
    return out


def state_sha(sd: dict[str, np.ndarray]) -> str:
    """Cung cach bam voi policy.state_sha256 (khoa theo thu tu C2 + bytes float32) - khong can torch."""
    import hashlib
    h = hashlib.sha256()
    for k in SHAPES:
        h.update(k.encode())
        h.update(sd[k].astype(np.float32).tobytes())
    return h.hexdigest()


def model_id_for(policy: str | Path, sd: dict[str, np.ndarray]) -> str:
    """<run_id>_<sha8>; run_id lay tu .json canh .pt neu co model_id cung sha, khong thi ten thu muc chua .pt."""
    sha8 = state_sha(sd)[:8]
    meta = Path(policy).with_suffix('.json')
    if meta.is_file():
        mid = json.loads(meta.read_text(encoding='utf-8')).get('model_id')
        if isinstance(mid, str) and mid.endswith('_' + sha8):
            return mid
    return f'{Path(policy).resolve().parent.name}_{sha8}'


def _f(x: np.float32) -> str:
    return '%.9e' % float(x) + 'f'          # 10 chu so co nghia -> float32 khu hoi chinh xac


def _vec(a: np.ndarray, indent: str, per_line: int = 8) -> str:
    lines = [', '.join(_f(v) for v in a[i:i + per_line]) for i in range(0, len(a), per_line)]
    return (',\n' + indent).join(lines)


def render_header(sd: dict[str, np.ndarray], model_id: str, source: str, obs_ver: int, nn_div: int) -> str:
    today = datetime.date.today().isoformat()
    out = [
        '/* TU SINH boi sim_mujoco/nn/export_c.py - KHONG SUA TAY',
        f'   Mo hinh {model_id} ({today}), nguon {source}, sha256 state_dict {state_sha(sd)}.',
        '   Mang 8 -> 32 (tanh) -> 32 (tanh) -> 1 (tuyen tinh), trong so float32, layout [noron ra][dau vao]',
        '   giong torch.nn.Linear.weight (spec nn-balance-policy, design.md Contract C4).                    */',
        '#ifndef NN_POLICY_WEIGHTS_H',
        '#define NN_POLICY_WEIGHTS_H',
        '',
        '#define NN_MODEL_VALID      1U                       /* 0 = header giu cho, khong cho chay TEST_NN */',
        f'#define NN_MODEL_ID         "{model_id}"',
        f'#define NN_TRAINED_OBS_VER  {obs_ver}U                       /* phai = NN_OBS_VER trong main.c */',
        f'#define NN_TRAINED_DIV      {nn_div}U                       /* phai = NN_DIV trong main.c */',
        '#define NN_IN  8',
        '#define NN_H1  32',
        '#define NN_H2  32',
        '',
    ]
    for cname, key, dims in C_NAMES:
        a = sd[key]
        if a.ndim == 2 and a.shape[0] > 1:                  # ma tran: moi hang = 1 noron ra
            rows = [f'    {{ {_vec(a[j], "      ")} }}' for j in range(a.shape[0])]
            body = ',\n'.join(rows)
            out.append(f'static const float {cname}{dims} = {{\n{body}\n}};')
        else:
            out.append(f'static const float {cname}{dims} = {{\n    {_vec(a.reshape(-1), "    ")}\n}};')
    out += ['', '#endif /* NN_POLICY_WEIGHTS_H */', '']
    txt = '\n'.join(out)
    txt.encode('ascii')                                     # header chi ASCII
    return txt


def parse_header(text: str) -> dict[str, np.ndarray]:
    """Doc nguoc header -> state_dict float32 (kiem khu hoi + dung trong check_c_parity)."""
    out = {}
    for cname, key, _ in C_NAMES:
        m = re.search(r'static const float ' + cname + r'\b[^=]*=\s*\{(.*?)\};', text, re.S)
        if not m:
            raise ExportError(f'header thieu mang {cname}')
        nums = np.array([float(s[:-1]) for s in _NUM.findall(m.group(1))], np.float32)
        if nums.size != int(np.prod(SHAPES[key])):
            raise ExportError(f'{cname}: {nums.size} so, can {int(np.prod(SHAPES[key]))}')
        out[key] = nums.reshape(SHAPES[key])
    return out


def export(policy: str | Path, out_dir: str | Path | None = None) -> tuple[Path, str]:
    """Ghi <out_dir>/nn_policy_weights.h; tra (duong dan, model_id). Loi -> ExportError, khong ghi file."""
    sd = load_state(policy)
    fc = common.fw_constants().require(['NN_OBS_VER', 'NN_DIV'])
    mid = model_id_for(policy, sd)
    txt = render_header(sd, mid, common.rel(policy), int(fc['NN_OBS_VER']), int(fc['NN_DIV']))
    back = parse_header(txt)
    if any(back[k].tobytes() != sd[k].tobytes() for k in SHAPES):
        raise ExportError('header sinh ra khong khu hoi dung tung bit')
    d = Path(out_dir) if out_dir else Path(policy).resolve().parent / 'export'
    d.mkdir(parents=True, exist_ok=True)
    p = d / 'nn_policy_weights.h'
    p.write_text(txt, encoding='ascii', newline='\n')
    return p, mid


def _eval_summary(r: dict[str, Any], f: str) -> dict[str, Any]:
    return {'report': common.rel(f), 'pass': r.get('pass'), 'created_at': r.get('created_at'),
            'criteria': r.get('criteria'), 'scenarios': r.get('scenarios')}


def _passed_reports(model_id: str, export_dir: Path) -> tuple[dict[str, Any] | None, dict[str, Any] | None,
                                                               dict[str, Any] | None]:
    """(parity dat, danh gia DAY DU dat, danh gia day du moi nhat - dat hay truot). --quick khong tinh (chi S1, S3)."""
    par = export_dir / 'parity.json'
    parity = json.loads(par.read_text(encoding='utf-8')) if par.is_file() else None
    if parity is not None and not (parity.get('model_id') == model_id and parity.get('pass') is True):
        parity = None
    ev = latest = None
    for f in sorted(glob.glob(str(common.RUNS_DIR / 'eval_*' / 'report.json')), reverse=True):
        r = json.loads(Path(f).read_text(encoding='utf-8'))
        if r.get('model_id') != model_id or r.get('quick'):
            continue
        latest = latest or _eval_summary(r, f)
        if r.get('pass') is True:
            ev = _eval_summary(r, f)
            break
    return parity, ev, latest


def _manifest(run_dir: Path) -> dict[str, Any] | None:
    p = run_dir / 'manifest.json'
    return json.loads(p.read_text(encoding='utf-8')) if p.is_file() else None


def provenance(policy: str | Path, eval_report: str | None) -> dict[str, Any]:
    """Chuoi manifest teacher -> bc -> ppo -> eval cua mo hinh (10.2), lan nguoc tu thu muc chua .pt."""
    chain: dict[str, Any] = {}
    m = _manifest(Path(policy).resolve().parent)
    k = 0
    while m and m.get('kind') == 'ppo' and k < 10:          # PPO khoi tao tu PPO truoc (tinh chinh nhieu tang)
        chain['ppo' if k == 0 else f'ppo_init_{k}'] = m
        m = _manifest((common.REPO / m['bc']).parent) if m.get('bc') else None
        k += 1
    if m and m.get('kind') == 'bc':
        chain['bc'] = m
        data = (m.get('result') or {}).get('data')
        tm = _manifest((common.REPO / data).parent) if data else None
        if tm is None and m.get('teacher_run'):
            tm = _manifest(common.RUNS_DIR / m['teacher_run'])
        if tm:
            chain['teacher'] = tm
    if eval_report:
        em = _manifest((common.REPO / eval_report).parent)
        if em:
            chain['eval'] = em
    return chain


def promote(policy: str | Path, header: Path, model_id: str, force: bool) -> int:
    parity, ev, latest = _passed_reports(model_id, header.parent)
    if parity is None or ev is None:
        miss = [n for n, r in (('check_c_parity', parity), ('evaluate', ev)) if r is None]
        if not force:
            print(f'LOI: chua co ket qua DAT cho {model_id}: {", ".join(miss)} -> khong promote '
                  f'(chay cac buoc do truoc, hoac --force)', file=sys.stderr)
            return 1
        fails = [c['id'] for c in (latest or {}).get('criteria') or [] if not c['pass']]
        print(f'{RED}CANH BAO: --force - promote {model_id} khi chua dat: {", ".join(miss)}'
              f'{" (tieu chi truot: " + ", ".join(fails) + ")" if fails else ""}. '
              f'Mo hinh CHUA DAT DU KIEM se nam trong firmware!{RESET}')
    common.MODELS_DIR.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(policy, common.MODELS_DIR / f'{model_id}.pt')
    meta_src = Path(policy).with_suffix('.json')
    meta = json.loads(meta_src.read_text(encoding='utf-8')) if meta_src.is_file() else {}
    meta.update({'model_id': model_id, 'source': common.rel(policy), 'parity': parity, 'evaluation': ev,
                 'evaluation_latest': latest,
                 'provenance': provenance(policy, (ev or latest or {}).get('report')),
                 'forced': bool(force and (parity is None or ev is None)),
                 'promoted_at': datetime.datetime.now().astimezone().isoformat(timespec='seconds')})
    (common.MODELS_DIR / f'{model_id}.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding='utf-8')
    common.NN_HEADER.write_text(header.read_text(encoding='ascii'), encoding='ascii', newline='\n')
    print(f'da promote {model_id} -> {common.rel(common.NN_HEADER)}, {common.rel(common.MODELS_DIR / (model_id + ".pt"))}')
    print('Build Keil (F7) + nap (F8); chay check_nn_all.py truoc khi nap')
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', required=True)
    ap.add_argument('--out-dir')
    ap.add_argument('--promote', action='store_true')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args(argv)
    try:
        p, mid = export(a.policy, a.out_dir)
    except Exception as e:                       # bien CLI: moi loi nap/kiem -> thoat 1, khong ghi file
        print(f'LOI: {type(e).__name__}: {e}', file=sys.stderr)
        return 1
    print(f'header {common.rel(p)}: {mid}, {N_NUMBERS} so')
    if a.promote:
        return promote(a.policy, p, mid, a.force)
    return 0


if __name__ == '__main__':
    sys.exit(main())
