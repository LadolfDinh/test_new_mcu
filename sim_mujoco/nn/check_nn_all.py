# -*- coding: utf-8 -*-
"""
Cong kiem tra TRUOC MOI LAN NAP firmware co mang no-ron (task R10-01). Chi bao, khong promote, khong nap.
  cd sim_mujoco && PYTHONIOENCODING=utf-8 python -m nn.check_nn_all            # day du (~10 phut)
                   python -m nn.check_nn_all --quick                           # bo buoc 2-3 (hoi quy dai) khi phat trien
                   python -m nn.check_nn_all --only 1,4,8                      # chi cac buoc chon
                   python -m nn.check_nn_all --neg                             # 3 ca am: safety, untraceable, secret
Buoc: 1 gioi han an toan | 2 hoi quy PID | 3 firmware NN | 4 header <-> models/ | 5 khop C-torch | 6 danh gia nhanh |
      7 telemetry + app PC | 8 quet bi mat | 9 bench (chay duoc) | 10 audit nap an toan + manifest.
Header giu cho (NN_MODEL_VALID 0): buoc 4-6 SKIP (placeholder) - firmware van an toan de nap (TEST_NN khong arm).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable

from nn import common

PY = sys.executable
SECRET_RE = re.compile(r'[A-Za-z]:[\\/]+Users|/home/|secrets|password|ssid', re.I)
GATE_DIR = common.RUNS_DIR / 'gate'


class Skip(Exception):
    pass


def _run(args: list[str], cwd: Path = common.SIM_DIR, py: str = PY, timeout: int = 3600) -> tuple[bool, str]:
    env = dict(os.environ, PYTHONIOENCODING='utf-8')
    r = subprocess.run([py, *args], cwd=cwd, capture_output=True, text=True, encoding='utf-8', errors='replace',
                       env=env, timeout=timeout)
    lines = [ln for ln in (r.stdout + r.stderr).splitlines() if ln.strip() and 'Warning' not in ln and 'warn(' not in ln]
    return r.returncode == 0, ' | '.join(lines[-2:])[:220]


def _header(inc_dir: str | None) -> tuple[Path, int, str]:
    p = Path(inc_dir) / 'nn_policy_weights.h' if inc_dir else common.NN_HEADER
    h = p.read_text(encoding='utf-8')
    valid = re.search(r'#define NN_MODEL_VALID\s+(\d)U', h)
    mid = re.search(r'#define NN_MODEL_ID\s+"([^"]*)"', h)
    if not valid or not mid:
        raise ValueError(f'{p.name} thieu NN_MODEL_VALID / NN_MODEL_ID')
    return p, int(valid.group(1)), mid.group(1)


class Gate:
    def __init__(self, a: argparse.Namespace) -> None:
        self.a = a
        self.hdr, self.valid, self.model_id = _header(a.inc_dir)
        self.model_pt = common.MODELS_DIR / f'{self.model_id}.pt'
        self.model_js = common.MODELS_DIR / f'{self.model_id}.json'

    def _need_model(self) -> Path:
        if self.valid == 0:
            raise Skip('placeholder')
        GATE_DIR.mkdir(parents=True, exist_ok=True)
        dst = GATE_DIR / self.model_pt.name                 # ban sao: export/ cua cac buoc sinh trong runs/, khong trong models/
        shutil.copyfile(self.model_pt, dst)
        if self.model_js.is_file():
            shutil.copyfile(self.model_js, dst.with_suffix('.json'))
        return dst

    # ---------------------------------------------------------------- cac buoc
    def s1_safety(self) -> tuple[bool, str]:
        diff = common.check_safety_defines()
        return not diff, f'gioi han khac moc: {diff}' if diff else '13 gioi han an toan = moc'

    def s2_pid_regression(self) -> tuple[bool, str]:
        ok, msg = _run(['-m', 'nn.check_pid_regression'])
        if not ok:
            msg += (' || neu nguoi dung CHU Y sua chuoi PID: hoi xac nhan roi chay '
                    '`python -m nn.common --rebaseline --user-approved --reason ...`')
        return ok, msg

    def s3_firmware_nn(self) -> tuple[bool, str]:
        return _run(['-m', 'nn.check_firmware_nn'])

    def s4_header(self) -> tuple[bool, str]:
        if self.valid == 0:
            raise Skip('placeholder')
        from nn import export_c
        if not self.model_pt.is_file() or not self.model_js.is_file():
            return False, f'khong truy duoc nguon goc: thieu models/{self.model_id}.pt / .json'
        sd = export_c.load_state(self.model_pt)
        sha8 = export_c.state_sha(sd)[:8]
        if not self.model_id.endswith('_' + sha8):
            return False, f'sha256 state_dict {sha8} khong khop duoi NN_MODEL_ID {self.model_id}'
        back = export_c.parse_header(self.hdr.read_text(encoding='ascii'))
        same = all(back[k].tobytes() == sd[k].tobytes() for k in export_c.SHAPES)
        return same, f'{self.model_id}: header {"=" if same else "KHAC"} models/{self.model_pt.name} (tung bit)'

    def s5_parity(self) -> tuple[bool, str]:
        pt = self._need_model()
        return _run(['-m', 'nn.check_c_parity', '--policy', str(pt), 'roundtrip', 'vector', 'closed_loop'])

    def s6_evaluate(self) -> tuple[bool, str]:
        pt = self._need_model()
        meta = json.loads(self.model_js.read_text(encoding='utf-8')) if self.model_js.is_file() else {}
        full = bool((meta.get('evaluation') or {}).get('pass'))
        ok, msg = _run(['-m', 'nn.evaluate', '--policy', str(pt), '--quick', '--jobs', '6'])
        return ok and full, f'quick: {msg}; ban day du trong models/*.json pass={full}'

    def s7_telemetry(self) -> tuple[bool, str]:
        ok1, m1 = _run(['-m', 'nn.check_telemetry'])
        import socket
        try:                                                 # selftest can cong UDP 4211 cua app PC
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sk:
                sk.bind(('0.0.0.0', 4211))
        except OSError:
            return ok1, f'telemetry: {m1} || selftest BO QUA: cong UDP 4211 dang ban (app.py dang chay) - dong app roi chay lai'
        py = PY
        if subprocess.run([PY, '-c', 'import PyQt6, pyqtgraph'], capture_output=True).returncode != 0:
            py = shutil.which('python') or PY               # app PC dung python he thong (run.bat cai PyQt6)
        ok2, m2 = _run(['selftest.py', '--mode', '4'], cwd=common.REPO / 'pc_monitor', py=py, timeout=120)
        return ok1 and ok2, f'telemetry: {m1} || selftest: {"OK" if ok2 else m2}'

    def s8_secrets(self) -> tuple[bool, str]:
        files = sorted(common.MODELS_DIR.glob('*.json')) if common.MODELS_DIR.is_dir() else []
        files += [Path(p) for p in (self.a.scan or [])]
        hits = []
        for f in files:
            for m in SECRET_RE.finditer(f.read_text(encoding='utf-8', errors='replace')):
                hits.append(f'{f.name}: "{m.group(0)}"')
        return not hits, f'{len(files)} file manifest, vi pham: {hits[:3] or "khong"}'

    def s9_bench(self) -> tuple[bool, str]:
        return _run(['-m', 'nn.bench', 'sim', '--envs', '1', '--seconds', '5'], timeout=600)

    def s10_audit(self) -> tuple[bool, str]:
        bad = []
        for f in sorted(common.NN_DIR.glob('*.py')):
            txt = f.read_text(encoding='utf-8')
            for i, ln in enumerate(txt.splitlines(), 1):         # moi lenh goi torch.load nam tren 1 dong trong repo
                if 'torch.load(' in ln and 'weights_only=True' not in ln:
                    bad.append(f'{f.name}:{i}: torch.load khong weights_only')
        for f in ('collect_teacher.py', 'train_bc.py', 'train_ppo.py', 'evaluate.py'):
            if 'write_manifest' not in (common.NN_DIR / f).read_text(encoding='utf-8'):
                bad.append(f'{f}: khong ghi manifest')
        if '_resume_allowed' not in (common.NN_DIR / 'train_ppo.py').read_text(encoding='utf-8'):
            bad.append('train_ppo.py: --resume khong gioi han thu muc')
        return not bad, f'vi pham: {bad}' if bad else 'torch.load weights_only, manifest, PPO.load gioi han: dat'


STEPS: list[tuple[int, str, Callable[[Gate], tuple[bool, str]]]] = [
    (1, 'gioi han an toan', Gate.s1_safety), (2, 'hoi quy PID', Gate.s2_pid_regression),
    (3, 'firmware NN + an toan', Gate.s3_firmware_nn), (4, 'header <-> models/', Gate.s4_header),
    (5, 'khop C-torch', Gate.s5_parity), (6, 'danh gia nhanh', Gate.s6_evaluate),
    (7, 'telemetry + app PC', Gate.s7_telemetry), (8, 'quet bi mat', Gate.s8_secrets),
    (9, 'bench (chay duoc)', Gate.s9_bench), (10, 'audit nap an toan', Gate.s10_audit),
]


def run_gate(a: argparse.Namespace) -> tuple[bool, list[tuple[int, str]]]:
    g = Gate(a)
    only = {int(x) for x in a.only.split(',')} if a.only else None
    print(f'header {common.rel(g.hdr)}: NN_MODEL_VALID {g.valid}, NN_MODEL_ID "{g.model_id}"', flush=True)
    res = []
    for n, name, fn in STEPS:
        if only is not None and n not in only:
            continue
        w0 = time.time()
        if a.quick and n in (2, 3):
            st, msg = 'SKIP', '(quick)'
        else:
            try:
                ok, msg = fn(g)
                st = 'OK' if ok else 'FAIL'
            except Skip as e:
                st, msg = 'SKIP', f'({e})'
            except Exception as e:                       # buoc loi = truot, ghi ro
                st, msg = 'FAIL', f'{type(e).__name__}: {e}'
        res.append((n, st))
        print(f'{st:4s} {n:2d} {name:22s} {time.time() - w0:6.0f} s  {msg}', flush=True)
    passed = all(st != 'FAIL' for _, st in res)
    return passed, res


def neg_cases() -> int:
    """3.1 safety, 3.2 untraceable, 3.3 secret: moi ca phai GATE FAIL dung buoc."""
    tmp = common.RUNS_DIR / 'gate_neg'
    shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir(parents=True)
    ok = 0
    mc, mh = common.main_paths()
    src = mc.read_text(encoding='utf-8')
    m = re.search(r'(#define\s+RPM_REF_MAX\s+)([0-9.]+)f?', src)
    (tmp / 'main.c').write_text(src.replace(m.group(0), m.group(1) + str(float(m.group(2)) * 2) + 'f', 1),
                                encoding='utf-8', newline='\n')
    old = os.environ.get('MAIN_C'), os.environ.get('MAIN_H')
    os.environ['MAIN_C'], os.environ['MAIN_H'] = str(tmp / 'main.c'), str(mh)
    try:
        p, r = run_gate(argparse.Namespace(inc_dir=None, only='1', quick=False, scan=None))
    finally:
        for k, v in zip(('MAIN_C', 'MAIN_H'), old):
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)
    print(f'  ca safety (RPM_REF_MAX x2): {"GATE FAIL buoc 1 - dung" if not p and r == [(1, "FAIL")] else "SAI"}')
    ok += (not p and r == [(1, 'FAIL')])
    h = common.NN_HEADER.read_text(encoding='utf-8')
    h = re.sub(r'#define NN_MODEL_VALID\s+\dU', '#define NN_MODEL_VALID      1U', h)
    h = re.sub(r'#define NN_MODEL_ID\s+"[^"]*"', '#define NN_MODEL_ID         "khong_co_20990101_000000_deadbeef"', h)
    (tmp / 'inc').mkdir()
    (tmp / 'inc' / 'nn_policy_weights.h').write_text(h, encoding='utf-8', newline='\n')
    p, r = run_gate(argparse.Namespace(inc_dir=str(tmp / 'inc'), only='4', quick=False, scan=None))
    print(f'  ca untraceable: {"GATE FAIL buoc 4 - dung" if not p and r == [(4, "FAIL")] else "SAI"}')
    ok += (not p and r == [(4, 'FAIL')])
    (tmp / 'leak.json').write_text(json.dumps({'data': 'C:\\Users\\x\\teacher.npz'}), encoding='utf-8')
    p, r = run_gate(argparse.Namespace(inc_dir=None, only='8', quick=False, scan=[str(tmp / 'leak.json')]))
    print(f'  ca secret: {"GATE FAIL buoc 8 - dung" if not p and r == [(8, "FAIL")] else "SAI"}')
    ok += (not p and r == [(8, 'FAIL')])
    print(f'{ok}/3 ca am dung')
    return 0 if ok == 3 else 1


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--quick', action='store_true', help='bo buoc 2-3 (hoi quy dai)')
    ap.add_argument('--only', help='chi chay cac buoc, vd 1,4,8')
    ap.add_argument('--inc-dir', help='thu muc nn_policy_weights.h thay Core/Inc (kiem tra)')
    ap.add_argument('--scan', nargs='*', help='them file manifest can quet bi mat')
    ap.add_argument('--audit', action='store_true', help='chi buoc 10')
    ap.add_argument('--neg', action='store_true', help='chay 3 ca am')
    a = ap.parse_args(argv)
    if a.neg:
        return neg_cases()
    if a.audit:
        a.only = '10'
    passed, _ = run_gate(a)
    print('GATE PASS' if passed else 'GATE FAIL')
    print('Build Keil (F7) roi nap (F8); lam theo Rollout pha 1-3 trong design.md')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
