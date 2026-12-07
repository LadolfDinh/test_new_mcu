# -*- coding: utf-8 -*-
"""
Danh gia NN (MLP C trong firmware, TEST_NN, nn_ext = 0) so voi PID (TEST_BALANCE) tren bo kich ban C7 (task R7-01).
  cd sim_mujoco && python -m nn.evaluate --policy nn/runs/<run>/<policy>.pt [--jobs 10] [--quick]
  --env-config nn/config/env_nobl.json : vat ly theo cau hinh train do (mac dinh env_default: co do ro)
  --controllers pid,pid : cot "nn" cung chay PID (kiem khong lech seed giua 2 cot)
Ket qua runs/eval_<ts>/: report.json, report.md, *.png. Thoat 0 khi moi tieu chi 7.3 dat, 1 khi co tieu chi truot.
File nay la __main__ cua tien trinh con (spawn) -> khong nap torch o muc module.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

from nn import common

# Contract C7 (t tinh tu luc tha tay). push: (t0, t1, F_N); events: ('xref', t, dx) / ('vcmd', t0, t1, v)
SCENARIOS: dict[str, dict[str, Any]] = {
    'S1': {'desc': 'dung yen', 'theta0': [-3.0, 0.0, 3.0], 'seeds': list(range(8)), 'T': 30.0},
    'S2': {'desc': 'day 1.5 N x 0.1 s tai 5 s va 15 s', 'theta0': [0.0], 'seeds': list(range(8)), 'T': 25.0,
           'push': [(5.0, 5.1, 1.5), (15.0, 15.1, -1.5)]},
    'S3': {'desc': 'buoc x_ref 0 -> 0.3 m tai 3 s', 'theta0': [0.0], 'seeds': list(range(8)), 'T': 15.0,
           'events': [('xref', 3.0, 0.3)]},
    'S4': {'desc': 'v_cmd 0.15 m/s trong 3-7 s', 'theta0': [0.0], 'seeds': list(range(8)), 'T': 15.0,
           'events': [('vcmd', 3.0, 7.0, 0.15)]},
    'S5': {'desc': 'vat ly ngau nhien C5 + nhieu loan train', 'theta0': None, 'seeds': list(range(1000, 1050)),
           'T': 20.0, 'random': True},
}
QUICK = {'S1': {'theta0': [0.0], 'seeds': [0, 1, 2]}, 'S3': {'seeds': [0, 1]}}
# S3 (nguoi dung 02/12): sai so = lech TRUNG BINH t >= 9 s < 5 cm; xe dao dong quanh diem dat trong +-10 cm la duoc phep
THRESH = {'S2_x_m': 0.10, 'S3_x_m': 0.05, 'S3_band_m': 0.10, 'S4_v': 0.15, 'S4_tol': 0.03, 'S5_fall': 0.05}
LOG_KEYS = ('t', 'angle_true', 'x_fw', 'x_ref', 'duty1')


def _band_rms_1_10(gyro_1ms: np.ndarray) -> float:
    """gyro rms 1-10 Hz bang loc FFT cua fit_real (log 2 ms -> lay 1 mau / 2 ms)."""
    import fit_real
    x = np.asarray(gyro_1ms[::int(round(fit_real.DT / 0.001))], float)
    return float(np.std(fit_real._fft_filter(x, 1.0, 10.0))) if len(x) > 50 else float('nan')


def scenario_setup(name: str, seed: int, theta0: float | None, env_cfg: str | None = None) -> dict[str, Any]:
    """Thong so + lich nhieu loan cua 1 lan chay - CHI phu thuoc (kich ban, seed, theta0) -> NN va PID giong het."""
    sc = SCENARIOS[name]
    from nn import randomize
    from nn.env import EnvConfig
    ecfg = EnvConfig.load(env_cfg)
    if sc.get('random'):
        fc = common.fw_constants().require(['NN_V_CMD_MAX_MPS'])
        rng = np.random.default_rng(seed)
        prm = ecfg.sample_params(rng)
        th0 = float(prm.pop('theta0_deg'))
        d = randomize.sample_disturbances(rng, sc['T'], ecfg.disturbance, float(fc['NN_V_CMD_MAX_MPS']))
        events = [('xref', t, dx) for t, dx in d.xref_steps] + [('vcmd', t0, t1, v) for t0, t1, v in d.vcmd]
        return {'params': prm, 'theta0': th0, 'push': list(d.pushes), 'events': events}
    prm = ecfg.sample_params(np.random.default_rng(0), nominal=True)
    prm.pop('theta0_deg', None)
    return {'params': prm, 'theta0': float(theta0 or 0.0), 'push': list(sc.get('push', [])),
            'events': list(sc.get('events', []))}


def run_case(args: tuple[str, str, str, int, float | None, str | None, str | None, str | None]) -> dict[str, Any]:
    """1 lan chay. args = (cot, bo dieu khien 'nn'|'pid', kich ban, seed, theta0, lib_tag, inc_dir, env_cfg)."""
    col, ctrl, name, seed, theta0, tag, inc, env_cfg = args
    import ctypes
    from sim_fw import FwSim
    sc = SCENARIOS[name]
    st = scenario_setup(name, seed, theta0, env_cfg)
    fc = common.fw_constants().require(['TEST_NN', 'TEST_BALANCE'])
    if ctrl == 'nn':
        s = FwSim(overrides=st['params'], seed=seed, theta0_deg=st['theta0'], mode=int(fc['TEST_NN']), nn_ext=False,
                  lib_tag=tag or '', inc_dir=inc)
    else:
        s = FwSim(overrides=st['params'], seed=seed, theta0_deg=st['theta0'], mode=int(fc['TEST_BALANCE']))
    s.push = st['push']
    s.wait_armed(t_max=s.t + 5.0)
    armed_ok = s.t_release is not None
    fw = s.fw
    done: set[int] = set()
    v_now = 0.0
    while armed_ok and s.t_rel < sc['T'] - 1e-9 and not s.fell:
        t = s.t_rel
        v = 0.0
        for i, ev in enumerate(st['events']):
            if ev[0] == 'xref' and t >= ev[1] and i not in done:
                done.add(i)
                fw.set('g_x_ref_m', fw.get('g_x_ref_m') + ev[2])
            elif ev[0] == 'vcmd' and ev[1] <= t < ev[2]:
                v = ev[3]
        if v != v_now:
            fw.set('g_v_cmd_mps', v)
            v_now = v
        s.step()
    L = {k: np.asarray(v) for k, v in s.log.items()}
    fault = int(fw.get('g_fault', ctypes.c_uint8))
    del s, fw
    keep_log = (seed == 1000) if sc.get('random') else (seed == 0 and st['theta0'] == 0.0)   # 1 lan / kich ban de ve
    return {'col': col, 'ctrl': ctrl, 'scenario': name, 'seed': seed, 'theta0': st['theta0'],
            **case_metrics(name, L, armed_ok), 'fault': fault,
            'log': {k: L[k][::10].round(5).tolist() for k in LOG_KEYS} if keep_log else None}


def case_metrics(name: str, L: dict[str, np.ndarray], armed_ok: bool) -> dict[str, Any]:
    sc = SCENARIOS[name]
    t = L.get('t', np.zeros(0))
    if not armed_ok or len(t) == 0:
        return {'fell': True, 't_fall': 0.0, 'armed_ok': False}
    fell = bool(t[-1] < sc['T'] - 0.01 or not L['armed'][-1])
    m: dict[str, Any] = {'fell': fell, 't_fall': float(t[-1]) if fell else None, 'armed_ok': True}
    s = t >= 1.0
    if s.sum() > 100:
        e = L['x_fw'] - L['x_ref']
        m.update(angle_std=float(np.std(L['angle_true'][s])), gyro_rms_1_10=_band_rms_1_10(L['gyro_est'][s]),
                 x_rms=float(np.sqrt(np.mean(e[s] ** 2))),
                 duty_abs=float(np.mean((np.abs(L['duty1'][s]) + np.abs(L['duty2'][s])) / 2)),
                 duty_sat_pct=float(np.mean(np.abs(L['duty1'][s]) >= 99.0) * 100),
                 dw_rms=float(np.sqrt(np.mean((L['rpm1'][s] - L['rpm2'][s]) ** 2))))

        def at(tt: float) -> float | None:
            return float(abs(e[np.argmin(np.abs(t - tt))])) if t[-1] >= tt - 0.01 else None
        if name == 'S2':
            m.update(x_at_10=at(10.0), x_at_20=at(20.0))
        if name == 'S3':
            w = t >= 9.0
            m.update(x_err_max_after_9=float(np.max(np.abs(e[w]))) if w.any() else None,
                     x_err_mean_after_9=float(np.mean(e[w])) if w.any() else None,
                     x_err_absmean_after_9=float(abs(np.mean(e[w]))) if w.any() else None,
                     x_err_std_after_9=float(np.std(e[w])) if w.any() else None)
        if name == 'S4':
            w = (t >= 4.0) & (t <= 7.0)
            m.update(v_mean_4_7=float(np.mean(L['v_fw'][w])) if w.any() else None)
    return m


def aggregate(runs: list[dict[str, Any]]) -> dict[str, Any]:
    out: dict[str, Any] = {'n': len(runs), 'falls': int(sum(r['fell'] for r in runs))}
    out['fall_rate'] = out['falls'] / max(1, len(runs))
    for k in ('angle_std', 'gyro_rms_1_10', 'x_rms', 'duty_abs', 'duty_sat_pct', 'dw_rms', 'v_mean_4_7'):
        v = [r[k] for r in runs if r.get(k) is not None]
        if v:
            out[k] = float(np.mean(v))
    for k in ('x_at_10', 'x_at_20', 'x_err_max_after_9', 'x_err_absmean_after_9'):
        v = [r.get(k) for r in runs]
        if any(x is not None for x in v):
            out[k + '_max'] = float('inf') if any(x is None for x in v) else float(max(v))
    return out


def criteria(agg: dict[str, dict[str, Any]], runs: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Tieu chi 7.3 (chi cac kich ban da chay)."""
    C = []

    def add(cid: str, ok: bool, value: Any, threshold: str) -> None:
        C.append({'id': cid, 'pass': bool(ok), 'value': value, 'threshold': threshold})
    if 'S1' in agg:
        n, p = agg['S1']['nn'], agg['S1']['pid']
        add('S1', n['falls'] == 0, f"{n['falls']}/{n['n']} nga", '0 nga')
        g_n, g_p = n.get('gyro_rms_1_10', float('inf')), p.get('gyro_rms_1_10', float('inf'))
        add('S1_osc', g_n <= g_p, round(g_n, 3), f'<= PID {g_p:.3f} deg/s (gyro rms 1-10 Hz)')
    if 'S2' in agg:
        n = agg['S2']['nn']
        xm = max(n.get('x_at_10_max', float('inf')), n.get('x_at_20_max', float('inf')))
        add('S2', n['falls'] == 0 and xm < THRESH['S2_x_m'], round(xm, 4), f"0 nga, |x| < {THRESH['S2_x_m']} m tai 10/20 s")
    if 'S3' in agg:
        n = agg['S3']['nn']
        xa, xm = n.get('x_err_absmean_after_9_max', float('inf')), n.get('x_err_max_after_9_max', float('inf'))
        add('S3', n['falls'] == 0 and xa < THRESH['S3_x_m'] and xm < THRESH['S3_band_m'], [round(xa, 4), round(xm, 4)],
            f"|TB(x - x_ref)| < {THRESH['S3_x_m']} m va |x - x_ref| < {THRESH['S3_band_m']} m khi t >= 9 s")
    if 'S4' in agg:
        n = agg['S4']['nn']
        v = n.get('v_mean_4_7', float('nan'))
        ok = n['falls'] == 0 and abs(v - THRESH['S4_v']) <= THRESH['S4_tol']
        add('S4', ok, round(v, 4), f"|v - {THRESH['S4_v']}| <= {THRESH['S4_tol']} m/s (TB 4-7 s)")
    if 'S5' in agg:
        n, p = agg['S5']['nn'], agg['S5']['pid']
        add('S5', n['fall_rate'] <= THRESH['S5_fall'], round(n['fall_rate'], 4), f"<= {THRESH['S5_fall']}")
        add('S5_vs_pid', n['fall_rate'] <= p['fall_rate'], round(n['fall_rate'], 4), f"<= PID {p['fall_rate']:.4f}")
    return C


def static_offset(runs: list[dict[str, Any]]) -> dict[str, Any] | None:
    """Red team #1: S3 truot ma sai so x dung yen (std t >= 9 s < 1 cm, |TB| > 5 cm) -> phai hoi nguoi dung."""
    r3 = [r for r in runs if r['scenario'] == 'S3' and r['col'] == 'nn' and r.get('x_err_std_after_9') is not None]
    if not r3:
        return None
    std = float(np.mean([r['x_err_std_after_9'] for r in r3]))
    mean = float(np.mean([r['x_err_mean_after_9'] for r in r3]))
    return {'std_m': std, 'mean_m': mean, 'detected': std < 0.01 and abs(mean) > 0.05}


def plot(run_dir: Path, runs: list[dict[str, Any]], agg: dict[str, Any]) -> list[str]:
    import matplotlib.pyplot as plt
    import plot_style as ps
    ps.setup()
    files = []
    for name in agg:
        pair = {r['col']: r for r in runs if r['scenario'] == name and r.get('log')}
        if not pair:
            continue
        fig, ax = plt.subplots(3, 1, figsize=(8, 6.5), sharex=True)
        for col, color in (('pid', ps.ORANGE), ('nn', ps.BLUE)):
            r = pair.get(col)
            if r is None:
                continue
            lg = {k: np.asarray(v) for k, v in r['log'].items()}
            lab = f"{col.upper()} ({r['ctrl']})"
            ax[0].plot(lg['t'], lg['angle_true'], color=color, label=lab)
            ax[1].plot(lg['t'], lg['x_fw'], color=color, label=lab)
            ax[2].plot(lg['t'], lg['duty1'], color=color, label=lab)
            if col == 'nn':
                ax[1].plot(lg['t'], lg['x_ref'], color=ps.TEXT2, lw=1.0, ls='--', label='x_ref')
        ax[0].set_ylabel('goc that (do)')
        ax[1].set_ylabel('x (m)')
        ax[2].set_ylabel('duty 1 (%)')
        ax[2].set_xlabel('t (s)')
        ax[0].set_title(f"{name}: {SCENARIOS[name]['desc']} (seed {pair[next(iter(pair))]['seed']})")
        ax[0].legend(loc='upper right')
        fig.tight_layout()
        f = run_dir / f'{name}.png'
        fig.savefig(f, dpi=110)
        plt.close(fig)
        files.append(f.name)
    if 'S5' in agg:
        fig, ax = plt.subplots(figsize=(4, 3))
        vals = [agg['S5']['pid']['fall_rate'] * 100, agg['S5']['nn']['fall_rate'] * 100]
        ax.bar(['PID', 'NN'], vals, color=[ps.ORANGE, ps.BLUE])
        for i, v in enumerate(vals):
            ax.text(i, v, f'{v:.0f} %', ha='center', va='bottom', color=ps.TEXT)
        ax.set_ylabel('ti le nga S5 (%)')
        ax.set_title('S5: vat ly ngau nhien')
        fig.tight_layout()
        fig.savefig(run_dir / 'S5_falls.png', dpi=110)
        plt.close(fig)
        files.append('S5_falls.png')
    return files


def report_md(rep: dict[str, Any]) -> str:
    keys = [('fall_rate', 'ti le nga', '%.3f'), ('angle_std', 'std goc (do)', '%.2f'),
            ('gyro_rms_1_10', 'gyro rms 1-10 Hz', '%.2f'), ('x_rms', 'x RMS (m)', '%.3f'),
            ('duty_abs', '|duty| TB (%)', '%.1f'), ('duty_sat_pct', 'duty bao hoa (%)', '%.1f'),
            ('dw_rms', 'dw rms (rpm)', '%.2f')]
    lines = [f"# Danh gia {rep['model_id']} ({rep['created_at']})", '',
             f"Cot NN = {rep['controllers'][0]}, cot PID = {rep['controllers'][1]}; quick = {rep['quick']}; env = {rep['env_config'] or 'env_default'}.", '',
             '| Kich ban | Chi so | NN | PID |', '|---|---|---|---|']
    for name, a in rep['scenarios'].items():
        for k, lab, f in keys:
            if k in a['nn'] or k in a['pid']:
                fmt = lambda d: (f % d[k]) if k in d else '-'  # noqa: E731
                lines.append(f"| {name} | {lab} | {fmt(a['nn'])} | {fmt(a['pid'])} |")
    lines += ['', '| Tieu chi | Dat | Gia tri | Nguong |', '|---|---|---|---|']
    lines += [f"| {c['id']} | {'DAT' if c['pass'] else 'TRUOT'} | {c['value']} | {c['threshold']} |" for c in rep['criteria']]
    lines += ['', f"**{'PASS' if rep['pass'] else 'FAIL'}**", '']
    if rep.get('static_offset', {}) and rep['static_offset'].get('detected'):
        lines.append('LECH TINH x (red team #1): can hoi nguoi dung chon huong xu ly - khong tu doi kien truc.')
    lines += [f'![{f}]({f})' for f in rep['figures']]
    return '\n'.join(lines) + '\n'


def evaluate(policy: str | None, controllers: tuple[str, str], quick: bool, jobs: int,
             run_dir: Path | None = None, env_cfg: str | None = None) -> dict[str, Any]:
    import fw_build
    from nn import export_c
    tag = inc = None
    model_id = 'pid'
    if 'nn' in controllers:
        if policy is None:
            raise ValueError('can --policy khi co cot nn')
        hdr, model_id = export_c.export(policy)
        inc, tag = str(hdr.parent), 'eval_' + model_id[-8:]
        fw_build.build(tag=tag, inc_dir=inc, quiet=True)          # dung 1 lan truoc khi chia tien trinh
    fw_build.build(quiet=True)
    run_dir = run_dir or common.new_run_dir('eval')
    run_dir.mkdir(parents=True, exist_ok=True)
    scen = ({k: dict(SCENARIOS[k], **QUICK[k]) for k in QUICK} if quick else {k: dict(v) for k, v in SCENARIOS.items()})
    jobs_list = []
    for name, sc in scen.items():
        for col, ctrl in zip(('nn', 'pid'), controllers):
            for seed in sc['seeds']:
                for th in (sc['theta0'] or [None]):
                    jobs_list.append((col, ctrl, name, seed, th, tag if ctrl == 'nn' else None,
                                      inc if ctrl == 'nn' else None, env_cfg))
    jobs_list.sort(key=lambda j: -SCENARIOS[j[2]]['T'])        # chay dai truoc - chia tai deu
    w0 = time.time()
    with mp.get_context('spawn').Pool(min(jobs, len(jobs_list))) as pool:
        runs = pool.map(run_case, jobs_list, chunksize=1)
    wall = time.time() - w0
    agg = {name: {col: aggregate([r for r in runs if r['scenario'] == name and r['col'] == col]) for col in ('nn', 'pid')}
           for name in scen}
    crit = criteria(agg, runs)
    import datetime
    rep = {'model_id': model_id, 'policy': common.rel(policy) if policy else None, 'controllers': list(controllers),
           'quick': quick, 'env_config': env_cfg, 'created_at': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
           'wall_s': wall, 'scenarios': agg, 'criteria': crit, 'pass': all(c['pass'] for c in crit),
           'static_offset': static_offset(runs) if 'S3' in agg and not all(c['pass'] for c in crit if c['id'] == 'S3') else None}
    rep['figures'] = plot(run_dir, runs, agg)
    rep['runs'] = [{k: v for k, v in r.items() if k != 'log'} for r in runs]
    (run_dir / 'report.json').write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding='utf-8')
    (run_dir / 'report.md').write_text(report_md(rep), encoding='utf-8')
    common.write_manifest(run_dir, 'eval', None, {'policy': rep['policy'], 'controllers': list(controllers),
                                                  'quick': quick, 'jobs': jobs, 'env_config': env_cfg},
                          {'model_id': model_id, 'pass': rep['pass'], 'scenarios_def': scen, 'thresholds': THRESH})
    rep['run_dir'] = run_dir
    return rep


def print_table(rep: dict[str, Any]) -> None:
    print(f"{'kich ban':8s} {'cot':4s} {'nga':>7s} {'std goc':>8s} {'gyro1-10':>9s} {'x rms':>7s} {'|duty|':>7s}")
    for name, a in rep['scenarios'].items():
        for col in ('nn', 'pid'):
            d = a[col]
            f = lambda k, fm: (fm % d[k]) if k in d else '-'  # noqa: E731
            print(f"{name:8s} {col:4s} {d['falls']:>3d}/{d['n']:<3d} {f('angle_std', '%8.2f'):>8s} "
                  f"{f('gyro_rms_1_10', '%9.2f'):>9s} {f('x_rms', '%7.3f'):>7s} {f('duty_abs', '%7.1f'):>7s}")
    for c in rep['criteria']:
        print(f"  {'DAT  ' if c['pass'] else 'TRUOT'} {c['id']:10s} {c['value']}  (nguong {c['threshold']})")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy')
    ap.add_argument('--jobs', type=int, default=10)
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--controllers', default='nn,pid')
    ap.add_argument('--env-config')
    a = ap.parse_args(argv)
    ctrls = tuple(a.controllers.split(','))
    if len(ctrls) != 2 or any(c not in ('nn', 'pid') for c in ctrls):
        print('LOI: --controllers phai la 2 gia tri nn|pid, vd nn,pid', file=sys.stderr)
        return 2
    rep = evaluate(a.policy, ctrls, a.quick, a.jobs, env_cfg=a.env_config)  # type: ignore[arg-type]
    print_table(rep)
    so = rep.get('static_offset')
    if so and so.get('detected'):
        print(f"LECH TINH x o S3: TB {so['mean_m'] * 100:.1f} cm, std {so['std_m'] * 100:.2f} cm -> dung lai, hoi nguoi dung "
              f"(a) them dau vao tich phan x, (b) bu g_bal_setpoint_deg, (c) train tiep voi he so thuong x lon hon")
    print(f"{rep['wall_s']:.0f} s; bao cao {common.rel(rep['run_dir'] / 'report.md')}")
    if rep['pass']:
        print('PASS')
        return 0
    print('FAIL: ' + ', '.join(c['id'] for c in rep['criteria'] if not c['pass']))
    return 1


if __name__ == '__main__':
    sys.exit(main())
