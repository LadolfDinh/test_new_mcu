# -*- coding: utf-8 -*-
"""
Tien ich dung chung cho pipeline mang no-ron (sim_mujoco/nn): duong dan, hang so firmware doc tu main.c,
manifest tai lap, seed, moc hoi quy (main.c truoc khi them che do NN + gioi han an toan).

Chay tu thu muc sim_mujoco:
  python -m nn.common --selftest
  python -m nn.common --rebaseline --user-approved --reason "..."   # CHI khi nguoi dung chu y sua PID / gioi han
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import os
import platform
import random
import shutil
import subprocess
import sys
from importlib import metadata
from pathlib import Path
from typing import Any, Iterable

NN_DIR = Path(__file__).resolve().parent
SIM_DIR = NN_DIR.parent
REPO = SIM_DIR.parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import fw_build  # noqa: E402  (can SIM_DIR trong sys.path)

RUNS_DIR = NN_DIR / 'runs'
MODELS_DIR = NN_DIR / 'models'
ARCHIVE_DIR = MODELS_DIR / 'archive'          # git theo doi (runs/ thi bi .gitignore)
HISTORY_MD = MODELS_DIR / 'HISTORY.md'
BASELINE_DIR = NN_DIR / 'baseline'
BASELINE_MAIN_C = BASELINE_DIR / 'main_baseline.c'
SAFETY_JSON = BASELINE_DIR / 'safety_defines.json'
REBASELINE_LOG = BASELINE_DIR / 'REBASELINE_LOG.md'
PARAMS_PY = SIM_DIR / 'params.py'
NN_HEADER = REPO / 'testNewBrain' / 'Core' / 'Inc' / 'nn_policy_weights.h'

# Gioi han an toan bao ve phan cung: KHONG duoc doi neu nguoi dung chua dong y (CLAUDE.md, AGENTS.md)
SAFETY_KEYS = ('BAL_KP_MAX', 'BAL_KI_MAX', 'BAL_KD_MAX', 'BAL_SP_MAX_DEG', 'RPM_REF_MAX', 'DUTY_MAX_PCT',
               'POS_ANGLE_MAX_DEG', 'POS_ERR_MAX_M', 'POS_REF_MAX_M', 'FALL_ANGLE_DEG', 'ARM_ANGLE_DEG',
               'MOTOR1_DEADZONE_PCT', 'MOTOR2_DEADZONE_PCT')


def main_paths() -> tuple[Path, Path]:
    """main.c / main.h dang dung (ton trong bien moi truong MAIN_C, MAIN_H nhu mo phong)."""
    c, h = fw_build.find_main_c()
    return Path(c), Path(h)


def rel(p: Path | str) -> str:
    """Duong dan tuong doi repo (manifest khong duoc chua duong dan tuyet doi co ten may / ten nguoi dung)."""
    p = Path(p).resolve()
    try:
        return p.relative_to(REPO).as_posix()
    except ValueError:
        return p.name


def sha256_file(p: Path | str) -> str | None:
    p = Path(p)
    if not p.is_file():
        return None
    return hashlib.sha256(p.read_bytes().replace(b'\r\n', b'\n')).hexdigest()


# ------------------------------ hang so firmware ------------------------------
class FwConstants(dict):
    """dict hang so #define cua main.c + 'tick_s' (chu ky TIM6 tu MX_TIM6_Init)."""

    def require(self, keys: Iterable[str]) -> 'FwConstants':
        missing = [k for k in keys if k not in self]
        if missing:
            raise KeyError('main.c thieu #define: %s' % ', '.join(missing))
        return self


def fw_constants(main_c: Path | str | None = None) -> FwConstants:
    """Hang dieu khien doc tu main.c (KHONG lay muc 'DIEU KHIEN' cua params.py - da cu)."""
    mc = Path(main_c) if main_c is not None else main_paths()[0]
    d = FwConstants(fw_build.read_defines(str(mc)))
    d['tick_s'] = fw_build.read_cubemx(str(mc))['tick_s']
    return d


# ------------------------------ lan chay + manifest ------------------------------
def new_run_dir(kind: str) -> Path:
    """runs/<kind>_<YYYYmmdd_HHMMSS>/ (them hau to neu trung)."""
    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    d = RUNS_DIR / f'{kind}_{ts}'
    k = 1
    while d.exists():
        k += 1
        d = RUNS_DIR / f'{kind}_{ts}_{k}'
    d.mkdir(parents=True)
    return d


def _git(*args: str) -> str | None:
    try:
        r = subprocess.run(['git', *args], cwd=REPO, capture_output=True, text=True, timeout=20)
        return r.stdout.strip() if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def lib_versions() -> dict[str, str | None]:
    out: dict[str, str | None] = {'python': platform.python_version()}
    for name in ('torch', 'stable-baselines3', 'gymnasium', 'mujoco', 'numpy'):
        try:
            out[name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            out[name] = None
    return out


def write_manifest(run_dir: Path | str, kind: str, seed: int | None, config: dict[str, Any],
                   extra: dict[str, Any] | None = None) -> dict[str, Any]:
    """Ghi run_dir/manifest.json de tai lap lan chay (10.2). Chi duong dan tuong doi, khong bi mat (10.5)."""
    run_dir = Path(run_dir)
    mc, _ = main_paths()
    status = _git('status', '--porcelain')
    try:
        fc = fw_constants(mc)
        nn_div, nn_obs_ver = fc.get('NN_DIV'), fc.get('NN_OBS_VER')
    except Exception:          # main.c doc loi -> van ghi manifest
        nn_div = nn_obs_ver = None
    m: dict[str, Any] = {
        'run_id': run_dir.name,
        'kind': kind,
        'created_at': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'git_commit': _git('rev-parse', 'HEAD'),
        'git_dirty': None if status is None else bool(status),
        'sha256': {'main_c': sha256_file(mc), 'params_py': sha256_file(PARAMS_PY), 'nn_header': sha256_file(NN_HEADER)},
        'main_c': rel(mc),
        'seed': seed,
        'versions': lib_versions(),
        'nn_div': nn_div,
        'nn_obs_ver': nn_obs_ver,
        'config': config,
    }
    if extra:
        m.update(extra)
    (run_dir / 'manifest.json').write_text(json.dumps(m, ensure_ascii=False, indent=2), encoding='utf-8')
    return m


def archive_version(run_dir: Path | str, files: Iterable[str], note: str, summary: str = '') -> Path:
    """Luu ban sao phien ban vua train vao models/archive/<run_id>/ + ghi 1 muc vao models/HISTORY.md.
    Nguoi dung yeu cau (02/12/2026): moi lan train phai giu lai phien ban truoc kem ghi chu - runs/ bi .gitignore
    nen chi ban luu o day moi chac chan con."""
    run_dir = Path(run_dir)
    dst = ARCHIVE_DIR / run_dir.name
    dst.mkdir(parents=True, exist_ok=True)
    for f in files:
        if (run_dir / f).is_file():
            shutil.copyfile(run_dir / f, dst / f)
    ts = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    (dst / 'NOTE.md').write_text(f'# {run_dir.name}\n\n{ts}\n\n{note}\n\n{summary}\n', encoding='utf-8')
    if not HISTORY_MD.is_file():
        HISTORY_MD.write_text('# Lich su phien ban mang no-ron\n', encoding='utf-8')
    with HISTORY_MD.open('a', encoding='utf-8') as fh:
        fh.write(f'\n## {run_dir.name} ({ts})\n\n- Ghi chu: {note}\n' + (f'- {summary}\n' if summary else '')
                 + f'- Ban luu: `{rel(dst)}`\n')
    return dst


def seed_everything(seed: int) -> None:
    """random, numpy, torch (neu co) + thuat toan tat dinh cua torch (10.3)."""
    random.seed(seed)
    try:
        import numpy as np
        np.random.seed(seed)
    except ImportError:
        pass
    try:
        import torch
    except ImportError:
        return
    torch.manual_seed(seed)
    torch.use_deterministic_algorithms(True)


# ------------------------------ moc hoi quy ------------------------------
def read_safety_defines(main_c: Path | str | None = None) -> dict[str, float | None]:
    d = fw_constants(main_c)
    return {k: d.get(k) for k in SAFETY_KEYS}


def check_safety_defines(main_c: Path | str | None = None, baseline: Path | str = SAFETY_JSON) -> list[str]:
    """Danh sach gioi han an toan khac moc (rong = dat). Thieu #define cung tinh la khac."""
    ref = json.loads(Path(baseline).read_text(encoding='utf-8'))['values']
    cur = read_safety_defines(main_c)
    return [k for k in SAFETY_KEYS if k not in ref or cur.get(k) is None or abs(float(cur[k]) - float(ref[k])) > 1e-9]


def snapshot_baseline(reason: str) -> dict[str, Any]:
    """Chep main.c hien tai -> baseline/main_baseline.c va ghi safety_defines.json."""
    mc, _ = main_paths()
    BASELINE_DIR.mkdir(parents=True, exist_ok=True)
    src = mc.read_bytes()
    sha = hashlib.sha256(src.replace(b'\r\n', b'\n')).hexdigest()
    today = datetime.date.today().isoformat()
    head = (f'/* MOC HOI QUY (sim_mujoco/nn/common.py): ban sao NGUYEN VAN cua {rel(mc)} ngay {today},\n'
            f'   sha256 (LF) = {sha}. Ly do: {reason}. KHONG SUA - dung cho check_pid_regression.py */\n').encode()
    BASELINE_MAIN_C.write_bytes(head + src)
    vals = read_safety_defines(mc)
    SAFETY_JSON.write_text(json.dumps({'source': rel(mc), 'date': today, 'main_c_sha256': sha, 'values': vals},
                                      ensure_ascii=False, indent=2), encoding='utf-8')
    return {'sha256': sha, 'values': vals}


def baseline_source_sha() -> str | None:
    """sha256 cua main.c goc luc chup moc (doc tu safety_defines.json)."""
    if not SAFETY_JSON.is_file():
        return None
    return json.loads(SAFETY_JSON.read_text(encoding='utf-8')).get('main_c_sha256')


def rebaseline(reason: str) -> None:
    old = baseline_source_sha()
    new = snapshot_baseline(reason)['sha256']
    line = f'- {datetime.datetime.now().astimezone().isoformat(timespec="seconds")}: {old} -> {new}. Ly do: {reason}\n'
    if not REBASELINE_LOG.exists():
        REBASELINE_LOG.write_text('# Lich su chup lai moc hoi quy (chi khi nguoi dung xac nhan)\n\n', encoding='utf-8')
    with REBASELINE_LOG.open('a', encoding='utf-8') as f:
        f.write(line)


# ------------------------------ tu kiem ------------------------------
def _selftest() -> int:
    fc = fw_constants()
    ok = abs(fc['CTRL_TS'] - 0.001) < 1e-12 and abs(fc['tick_s'] - 0.001) < 1e-12
    changed = check_safety_defines()
    # phat hien doi: moc gia co RPM_REF_MAX khac
    ref = json.loads(SAFETY_JSON.read_text(encoding='utf-8'))
    ref['values']['RPM_REF_MAX'] = float(ref['values']['RPM_REF_MAX']) + 1.0
    tmp = new_run_dir('selftest')
    try:
        fake = tmp / 'safety_fake.json'
        fake.write_text(json.dumps(ref), encoding='utf-8')
        detected = check_safety_defines(baseline=fake)
        m = write_manifest(tmp, 'selftest', 0, {'note': 'selftest'})
        txt = (tmp / 'manifest.json').read_text(encoding='utf-8')
        no_abs = (str(REPO) not in txt) and ('C:\\\\Users' not in txt) and ('C:/Users' not in txt)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    base_ok = BASELINE_MAIN_C.is_file()
    print(f'CTRL_TS={fc["CTRL_TS"]:g} tick_s={fc["tick_s"]:g} safety_changed={changed} '
          f'fake_detected={detected} manifest_no_abs_path={no_abs} baseline={base_ok} git_commit={m["git_commit"]}')
    good = ok and changed == [] and detected == ['RPM_REF_MAX'] and no_abs and base_ok
    print('SELFTEST', 'OK' if good else 'FAIL')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--snapshot', action='store_true', help='chup moc lan dau (R0-01), loi neu moc da ton tai')
    ap.add_argument('--rebaseline', action='store_true', help='chup lai moc - CHI khi nguoi dung da xac nhan')
    ap.add_argument('--user-approved', action='store_true')
    ap.add_argument('--reason', default='')
    a = ap.parse_args()
    if a.snapshot:
        if BASELINE_MAIN_C.exists():
            print('moc da ton tai; muon chup lai dung --rebaseline --user-approved --reason ...')
            return 2
        r = snapshot_baseline(a.reason or 'moc ban dau truoc khi them che do TEST_NN (task R0-01)')
        print('baseline sha256', r['sha256'])
        return 0
    if a.rebaseline:
        if not a.user_approved or not a.reason:
            print('--rebaseline can --user-approved va --reason (nguoi dung phai xac nhan; gioi han an toan khong duoc '
                  'noi ma khong hoi)')
            return 2
        rebaseline(a.reason)
        print('da chup lai moc; xem', rel(REBASELINE_LOG))
        return 0
    if a.selftest:
        return _selftest()
    ap.print_help()
    return 0


if __name__ == '__main__':
    sys.exit(main())
