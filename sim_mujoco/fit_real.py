# -*- coding: utf-8 -*-
"""
Khop thong so VAT LY cua mo phong (params.py) voi log CSV xe that (pc_monitor/logs/robot_*.csv).

Chay FwSim (code C that cua main.c) voi DUNG lich vi tri dat x_ref nhu trong log, roi so cac dac trung
KHONG phu thuoc pha (dao dong tu kich ~3 Hz la hon loan, khong so tung diem duoc):
  - pho gyro: tan so trong tam 1-10 Hz, do lon dao dong, nhieu tan so cao
  - std (goc - goc dat), dao dong rpm / duty, chenh lech rpm 2 banh, |duty| trung binh
  - vi tri: x loc thap so voi log, sai so vi tri trung binh (hien tuong "dinh")
  - goc dat trung binh (lech lap MPU), duty bat dau quay (vung chet do o TEST_OPEN_LOOP = 60 %)
Toi uu: cross-entropy (lay mau quanh trung binh, giu nhom tot nhat qua cac vong), chay song song nhieu tien trinh.
DO RO HOP SO luon bat (BACKLASH_DEG, mac dinh co dinh 1 do theo nguoi dung do 29/11/2026).
Khoi luong + trong tam than xe chi duoc chay +-10 % quanh so do (MEAS_*, nguoi dung can/do 30/11/2026).

Chay:  python fit_real.py [log.csv] [--t0 5 --t1 75] [--iters 10 --pop 24] [--fit-backlash]
       python fit_real.py [log.csv] --check results/fit_<log>.json [--t0 0 --t1 1e9]   (chay lai + ve so sanh)
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

import params
from sim import motor_torque

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(HERE, '..', 'pc_monitor', 'logs')
RESULTS = os.path.join(HERE, 'results')
DT = 0.002                  # telemetry: 1 mau / 2 ms
WARM_S = 3.0                # mo phong tu dung yen -> cho on dinh truoc khi bat dau so
BREAKAWAY_REAL_PCT = 60.0   # MOTORx_DEADZONE_PCT: duty nho nhat lam banh bat dau quay (do tren xe that)

# So do nguoi dung (30/11/2026): CA XE 720 g, trong tam ca xe cach truc banh 2.5 cm, sai so ~10 %.
# Mo phong tach than xe / 2 banh: banh co trong tam tai truc -> than = tong - 2 banh, h_than = h_ca_xe * tong / than.
MEAS_TOTAL_KG, MEAS_COM_M, MEAS_TOL = 0.72, 0.025, 0.10
MEAS_BODY_KG = MEAS_TOTAL_KG - 2 * params.WHEEL_MASS
MEAS_BODY_COM_M = MEAS_COM_M * MEAS_TOTAL_KG / MEAS_BODY_KG

# ten, gia tri thap, cao, thang log?  (khong gian chuan hoa u in [0, 1])
SPACE = [
    ('BODY_MASS', MEAS_BODY_KG * (1 - MEAS_TOL), MEAS_BODY_KG * (1 + MEAS_TOL), False),
    ('COM_HEIGHT', MEAS_BODY_COM_M * (1 - MEAS_TOL), MEAS_BODY_COM_M * (1 + MEAS_TOL), False),
    ('BODY_IYY', 0.0003, 0.02, True),
    ('GEAR_FRICTION', 0.005, 0.3, True),
    ('MOTOR_L', 0.3e-3, 10e-3, True),
    # rotor quy ve truc banh (x 45^2) con lon hon quan tinh than xe -> quyet dinh tan so dao dong / nguong nga
    ('ROTOR_INERTIA_OUT', 0.2e-3, 3e-3, True),
    ('V_BATT', 7.0, 12.6, False),
    ('MOTOR_R', 5.0, 16.0, False),
    ('ROLL_FRICTION', 0.0, 0.003, False),
    ('TORQUE_NOISE_NM', 0.001, 0.1, True),
    ('VIB_GYRO_NOISE_DPS', 0.05, 20.0, True),
    ('VIB_ACC_NOISE_G', 0.005, 0.3, True),
    ('MOUNT_ERR_DEG', -3.0, 3.0, False),
]
BACKLASH_SPACE = ('BACKLASH_DEG', 0.3, 2.0, False)

# dac trung, kieu so sanh, trong so
COST_TERMS = [
    ('f_c', 'log', 3.0), ('gyro_lo', 'log', 2.0), ('gyro_hi', 'log', 1.0), ('ang_err', 'log', 2.0),
    ('rpm_osc', 'log', 2.0), ('duty_abs', 'log', 1.0), ('duty_osc', 'log', 1.0), ('dw', 'log', 1.0),
    ('x_err', 'log', 1.0), ('ang_mean', 'abs0.25', 1.0),
]
# Ghi chu: hoi quy con lac theta'' ~ theta, x'' trong vong kin chi cho lai -(2*pi*f_dao_dong)^2
# (theta'' = -w^2 theta khi dao dong tu kich) va doi dau giua cac doan log -> khong dua vao cost.
# Quy dao x: xe that "dinh" lap lai o CUNG vi tri (log 29/11: x ~ -0.16, 0.05, 0.20 m) -> do mat san / day cap,
# mo hinh chua co -> chuan hoa rong (0.15 m) de sai so nay khong keo lech cac thong so khac.
X_TRAJ_NORM_M = 0.15


# ============================ du lieu ============================
def load_real(path):
    rows = list(csv.reader(open(path, encoding='utf-8')))
    hdr, rows = rows[0], rows[1:]
    D = {h: np.array([float(r[i]) if r[i] != '' else np.nan for r in rows]) for i, h in enumerate(hdr)}
    D['t'] = D['t_s'] - D['t_s'][0]
    return D


def window(D, t0, t1):
    m = (D['t'] >= t0) & (D['t'] < t1)
    return {k: v[m] for k, v in D.items()}


def xref_schedule(R):
    """[(t tu dau cua so, x_ref)] - moi lan x_ref doi (keo thanh truot = nhieu buoc nho)."""
    xr, t = R['x_ref'], R['t'] - R['t'][0]
    sch = [(0.0, float(xr[0]))]
    for i in np.flatnonzero(np.abs(np.diff(xr)) > 1e-6) + 1:
        sch.append((float(t[i]), float(xr[i])))
    return sch


# ============================ mo phong ============================
def simulate(overrides, sched, dur, x0, seed=1):
    """Chay FwSim WARM_S + dur giay, tra ve dict giong CSV (mau 2 ms) hoac None neu nga."""
    from sim_fw import FwSim
    # Tha xe dung goc MPU doc 0 do (bu lech lap): log that bat dau khi xe DA dung, chi can khoi dong sach.
    # (Truoc 30/11/2026 firmware chay dong co ngay khi Kalman vua khoi tao -> tha lech 1 do hay nga.)
    theta0 = -{**params.as_dict(), **overrides}['MOUNT_ERR_DEG']
    s = FwSim(overrides=overrides, seed=seed, theta0_deg=theta0)
    fw_sched = [(WARM_S + t, 'g_x_ref_m', xr - x0) for t, xr in sched]
    fw_sched[0] = (0.0, 'g_x_ref_m', sched[0][1] - x0)
    L = s.run(WARM_S + dur, schedule=fw_sched)
    t = L['t']
    m = t >= WARM_S - 1e-9
    if s.fell or t[-1] < WARM_S + dur - 0.01:
        return None, float(t[-1] - WARM_S)
    g = lambda k: L[k][m][::2]          # log 1 ms -> 2 ms nhu telemetry
    D = {'t': t[m][::2] - WARM_S, 'angle': g('angle_est'), 'gyro': g('gyro_est'), 'rpm_ref': g('rpm_ref'),
         'rpm1': g('rpm1'), 'rpm2': g('rpm2'), 'duty1': g('duty1'), 'duty2': g('duty2'),
         'x': g('x_fw') + x0, 'v': g('v_fw'), 'x_ref': g('x_ref') + x0, 'ang_ref': g('ang_ref')}
    return D, dur


# ============================ dac trung ============================
def _fft_filter(x, lo, hi):
    """Loc dai thong khong lech pha (FFT)."""
    X = np.fft.rfft(x - np.mean(x))
    f = np.fft.rfftfreq(len(x), DT)
    X[(f < lo) | (f > hi)] = 0.0
    return np.fft.irfft(X, len(x))


def _smooth(x, sigma_s):
    n = int(4 * sigma_s / DT)
    k = np.exp(-0.5 * (np.arange(-n, n + 1) * DT / sigma_s) ** 2)
    return np.convolve(np.pad(x, n, mode='edge'), k / k.sum(), 'valid')


def psd(x, seg_s=4.0):
    n = int(seg_s / DT)
    w = np.hanning(n)
    segs = [x[i:i + n] for i in range(0, len(x) - n + 1, n // 2)]
    p = np.mean([np.abs(np.fft.rfft((s - s.mean()) * w)) ** 2 for s in segs], axis=0)
    return np.fft.rfftfreq(n, DT), p


def features(D):
    f, p = psd(D['gyro'])
    b = (f >= 1.0) & (f <= 10.0)
    F = {
        'f_c': float(np.sum(f[b] * p[b]) / np.sum(p[b])),
        'gyro_lo': float(np.std(_fft_filter(D['gyro'], 0.5, 15))),
        'gyro_hi': float(np.std(_fft_filter(D['gyro'], 25, 250))),
        'ang_err': float(np.std(D['angle'] - D['ang_ref'])),
        'rpm_osc': float(0.5 * (np.std(_fft_filter(D['rpm1'], 1, 250)) + np.std(_fft_filter(D['rpm2'], 1, 250)))),
        'duty_abs': float(0.5 * (np.mean(np.abs(D['duty1'])) + np.mean(np.abs(D['duty2'])))),
        'duty_osc': float(np.std(_fft_filter(D['duty1'], 1, 250))),
        'dw': float(np.std(D['rpm1'] - D['rpm2'])),
        'x_err': float(np.mean(np.abs(D['x'] - D['x_ref']))),
        'ang_mean': float(np.mean(D['ang_ref'])),
    }
    return F


def x_traj_err(Ds, Dr):
    """RMS sai lech vi tri (loc 0.5 s) giua mo phong va xe that, cung truc thoi gian."""
    n = min(len(Ds['x']), len(Dr['x']))
    return float(np.sqrt(np.mean((_smooth(Ds['x'][:n], 0.5) - _smooth(Dr['x'][:n], 0.5)) ** 2)))


def breakaway_pct(P):
    """Duty (%) nho nhat de momen dong co luc dung yen thang ma sat hop so (giong cach do vung chet)."""
    for d in np.arange(1.0, 100.01, 0.5):
        if motor_torque(d, 0.0, P) > P['GEAR_FRICTION']:
            return float(d)
    return 100.0


def cost(Fs, Fr, xerr, bpct):
    terms = {}
    for k, kind, w in COST_TERMS:
        if kind == 'log':
            e = math.log(max(Fs[k], 1e-9) / max(Fr[k], 1e-9))
        elif kind == 'rel':
            e = Fs[k] / Fr[k] - 1.0
        else:
            e = (Fs[k] - Fr[k]) / float(kind[3:])
        terms[k] = w * e * e
    terms['x_traj'] = (xerr / X_TRAJ_NORM_M) ** 2
    terms['breakaway'] = ((bpct - BREAKAWAY_REAL_PCT) / 5.0) ** 2
    return float(sum(terms.values())), terms


# ============================ toi uu ============================
def decode(u, space):
    ov = {}
    for ui, (k, lo, hi, lg) in zip(u, space):
        ui = min(max(ui, 0.0), 1.0)
        ov[k] = lo * (hi / lo) ** ui if lg else lo + (hi - lo) * ui
    return ov


def encode(ov, space):
    u = []
    for k, lo, hi, lg in space:
        v = min(max(ov[k], lo), hi)
        u.append(math.log(v / lo) / math.log(hi / lo) if lg else (v - lo) / (hi - lo))
    return np.array(u)


_W = {}


def _init_worker(sched, dur, x0, Fr, xr_real, fixed):
    _W.update(sched=sched, dur=dur, x0=x0, Fr=Fr, xr=xr_real, fixed=fixed)


def _eval(ov):
    ov = {**_W['fixed'], **ov}
    P = {**params.as_dict(), **ov}
    bpct = breakaway_pct(P)
    try:
        Ds, t_ok = simulate(ov, _W['sched'], _W['dur'], _W['x0'])
    except Exception as e:                       # mo phong no (thong so vo ly) -> phat nang
        return ov, 1e6, {'error': str(e)}, None
    if Ds is None:
        return ov, 1000.0 + 100.0 * (1 - t_ok / _W['dur']), {'fell_at': t_ok}, None
    Fs = features(Ds)
    c, terms = cost(Fs, _W['Fr'], x_traj_err(Ds, {'x': _W['xr']}), bpct)
    return ov, c, terms, Fs


def fit(R, space, fixed, iters, pop, jobs, out_json, seed=0, start=None, sigma=0.25):
    sched, dur, x0 = xref_schedule(R), float(R['t'][-1] - R['t'][0]), float(R['x'][0])
    Fr = features(R)
    print('dac trung xe that:', {k: round(v, 4) for k, v in Fr.items()}, flush=True)
    P0 = {**params.as_dict(), **(start or {}), **fixed}
    if P0.get('BODY_IYY') is None:                    # cung cong thuc voi build_xml (hop dac)
        bx, by, bz = P0['BODY_SIZE']
        P0['BODY_IYY'] = P0['BODY_MASS'] / 12 * (bx * bx + bz * bz)
    mu = encode({k: P0[k] for k, *_ in space}, space)
    sig = np.full(len(space), sigma)
    rng = np.random.default_rng(seed)
    best = (float('inf'), None, None, None)
    hist = []
    n_elite = max(2, pop // 4)
    # nhom tot nhat giu qua cac vong (mu+lambda): khong co thi tam bi keo ra xa diem tot khi ca vong deu kem
    # (bat dau tu ket qua khop truoc -> vong 2.. khong bao gio tot hon diem bat dau, 30/11/2026)
    elite_U, elite_c = np.empty((0, len(space))), np.empty(0)
    with Pool(jobs, initializer=_init_worker, initargs=(sched, dur, x0, Fr, R['x'], fixed)) as pool:
        for it in range(iters):
            t_start = time.time()
            U = np.clip(mu + sig * rng.standard_normal((pop, len(space))), 0, 1)
            U[0] = mu                                         # luon danh gia lai tam hien tai
            res = pool.map(_eval, [decode(u, space) for u in U])
            costs = np.array([r[1] for r in res])
            order = np.argsort(costs)
            all_U, all_c = np.vstack([elite_U, U]), np.r_[elite_c, costs]
            keep = np.argsort(all_c)[:n_elite]
            elite_U, elite_c = all_U[keep], all_c[keep]
            mu = elite_U.mean(axis=0)
            sig = np.maximum(0.6 * sig + 0.4 * elite_U.std(axis=0), 0.02)
            if costs[order[0]] < best[0]:
                best = (float(costs[order[0]]), res[order[0]][0], res[order[0]][2], res[order[0]][3])
            hist.append(float(costs[order[0]]))
            print('vong %d/%d  %.0f s  tot nhat vong %.3f  tot nhat %.3f  | %s' % (
                it + 1, iters, time.time() - t_start, costs[order[0]], best[0],
                ' '.join('%s=%.4g' % (k, v) for k, v in best[1].items() if k in dict((s[0], 1) for s in space))),
                flush=True)
            json.dump({'cost': best[0], 'params': best[1], 'terms': best[2], 'feat_sim': best[3], 'feat_real': Fr,
                       'history': hist, 'breakaway_pct': breakaway_pct({**params.as_dict(), **best[1]})},
                      open(out_json, 'w'), indent=1)
    return best


# ============================ ve so sanh ============================
def plot_compare(R, Ds, out_png, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(5, 1, figsize=(15, 15))
    ax[0].plot(R['t'], R['x_ref'], 'y', label='x dat')
    ax[0].plot(R['t'], R['x'], 'b', label='x xe that')
    ax[0].plot(Ds['t'] + R['t'][0], Ds['x'], 'r', label='x mo phong')
    ax[0].set_ylabel('m'); ax[0].legend(); ax[0].grid(); ax[0].set_title(title)
    ax[1].plot(R['t'], R['ang_ref'], 'b', lw=0.8, label='goc dat - xe that')
    ax[1].plot(Ds['t'] + R['t'][0], Ds['ang_ref'], 'r', lw=0.8, label='goc dat - mo phong')
    ax[1].set_ylabel('do'); ax[1].legend(); ax[1].grid()
    tz = R['t'][0] + min(25.0, 0.5 * (R['t'][-1] - R['t'][0]))
    for i, (D, off, nm) in enumerate(((R, 0.0, 'xe that'), (Ds, R['t'][0], 'mo phong'))):
        z = (D['t'] + off >= tz) & (D['t'] + off < tz + 2.0)
        a = ax[2 + i]
        a.plot(D['t'][z] + off, D['angle'][z] - D['ang_ref'][z], 'g', label='goc - goc dat (do)')
        a.plot(D['t'][z] + off, D['gyro'][z] / 20, 'r', label='gyro/20')
        a.plot(D['t'][z] + off, D['rpm1'][z] / 10, 'b', label='rpm1/10')
        a.plot(D['t'][z] + off, D['duty1'][z] / 10, 'k', lw=0.7, label='duty1/10')
        a.set_ylim(-5, 5); a.grid(); a.legend(loc='upper right'); a.set_title(nm + ' (phong to 2 s)')
    for D, c, nm in ((R, 'b', 'xe that'), (Ds, 'r', 'mo phong')):
        f, p = psd(D['gyro'])
        ax[4].semilogy(f, p, c, label=nm)
    ax[4].set_xlim(0, 60); ax[4].set_xlabel('Hz'); ax[4].set_title('pho gyro'); ax[4].legend(); ax[4].grid()
    plt.tight_layout()
    plt.savefig(out_png, dpi=80)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='?', help='log xe that (mac dinh: robot_*.csv moi nhat)')
    ap.add_argument('--t0', type=float, default=5.0)
    ap.add_argument('--t1', type=float, default=75.0)
    ap.add_argument('--iters', type=int, default=10)
    ap.add_argument('--pop', type=int, default=24)
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--fit-backlash', action='store_true', help='cho do ro thay doi (mac dinh co dinh 1 do)')
    ap.add_argument('--check', help='file .json ket qua: chay lai bo thong so do, in dac trung + ve hinh')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--start', help='file .json (khoa "params"): diem bat dau thay cho params.py')
    ap.add_argument('--sigma', type=float, default=0.25, help='do rong lay mau ban dau (khong gian chuan hoa 0..1)')
    ap.add_argument('--out', help='file .json ket qua (mac dinh results/fit_<log>.json)')
    a = ap.parse_args()

    path = a.csv or max(glob.glob(os.path.join(LOGS, 'robot_*.csv')), key=os.path.getmtime)
    name = os.path.splitext(os.path.basename(path))[0]
    os.makedirs(RESULTS, exist_ok=True)
    R = window(load_real(path), a.t0, a.t1)
    print('log:', path, '| cua so %.1f-%.1f s (%d mau)' % (R['t'][0], R['t'][-1], len(R['t'])), flush=True)

    if a.check:
        ov = json.load(open(a.check))['params']
        Ds, t_ok = simulate(ov, xref_schedule(R), float(R['t'][-1] - R['t'][0]), float(R['x'][0]), seed=a.seed)
        if Ds is None:
            print('mo phong NGA sau %.1f s' % t_ok)
            return
        Fr, Fs = features(R), features(Ds)
        bp = breakaway_pct({**params.as_dict(), **ov})
        c, terms = cost(Fs, Fr, x_traj_err(Ds, R), bp)
        print('%-10s %10s %10s' % ('dac trung', 'xe that', 'mo phong'))
        for k in Fr:
            print('%-10s %10.4g %10.4g' % (k, Fr[k], Fs[k]))
        print('x_traj RMS %.4f m | duty bat dau quay %.1f %% | cost %.3f' % (x_traj_err(Ds, R), bp, c))
        out = os.path.join(RESULTS, 'fit_%s_check_%g_%g.png' % (name, a.t0, min(a.t1, R['t'][-1])))
        plot_compare(R, Ds, out, 'xe that vs mo phong: ' + name)
        print('hinh:', out)
        return

    space = SPACE + ([BACKLASH_SPACE] if a.fit_backlash else [])
    fixed = {} if a.fit_backlash else {'BACKLASH_DEG': params.BACKLASH_DEG}
    out_json = a.out or os.path.join(RESULTS, 'fit_%s.json' % name)
    start = json.load(open(a.start))['params'] if a.start else None
    best = fit(R, space, fixed, a.iters, a.pop, a.jobs, out_json, seed=a.seed, start=start, sigma=a.sigma)
    print('XONG. cost %.3f -> %s' % (best[0], out_json))
    print('thong so:', json.dumps(best[1], indent=1))


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    main()
