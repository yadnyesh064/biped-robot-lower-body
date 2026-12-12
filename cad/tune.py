"""Quasi-static speed/torque model of the MG90S biped, used to pick the fastest safe gait parameters."""
import math, itertools, sys
import numpy as np

L1 = L2 = 70.0
SPACING = 76.0
HIPZ_TO_ROLL = 162.0
HZ_BASE = 181.0                    # hip height above ground (mm)
G = 9.81
KGCM = 10.197                      # N*m -> kg*cm
STALL = 2.0                        # kg*cm, MG90S at ~5-6 V (conservative)
PEAK_FRAC, RMS_FRAC = 0.80, 0.45   # allowed fraction of stall for peaks / RMS over a cycle
ACC_LIM = 3500.0                   # deg/s^2, keeps servo/inertial loads and jerk low
SPEED_LIM = 300.0                  # deg/s usable joint speed under load (no-load rating is ~600-750)
LIM = dict(hip=(-50, 50), knee=(0, 100), ank=(-45, 45), roll=(-20, 20), toe=(-5, 40))

def smooth(x): x = min(max(x, 0.0), 1.0); return x * x * (3 - 2 * x)

def ik(ax, az, pitch):
    d = min(math.hypot(ax, az), L1 + L2 - 0.5)
    c = max(-1, min(1, (L1**2 + L2**2 - d**2) / (2 * L1 * L2)))
    phi = math.pi - math.acos(c)
    al = math.atan2(ax, -az); be = math.atan2(L2 * math.sin(phi), L1 + L2 * math.cos(phi))
    th = al + be
    return math.degrees(th), math.degrees(phi), pitch - math.degrees(th) + math.degrees(phi)

def keyed(ph, K, V):
    for i in range(len(K) - 1):
        if ph <= K[i + 1]:
            return V[i] + (V[i + 1] - V[i]) * smooth((ph - K[i]) / (K[i + 1] - K[i]))
    return V[-1]

def foot_pitch(ph, st):    # heel strike (toes up) -> flat -> gentle heel rise while unloaded -> swing -> reach
    return keyed(ph, [0.0, 0.10, st - 0.16, st, st + 0.12, 0.90, 1.0], [8.0, 0.0, 0.0, -12.0, -4.0, 6.0, 8.0])

def toe_curve(ph, st):     # toe plate bends up during push-off, then relaxes
    return keyed(ph, [0.0, st - 0.16, st, st + 0.12, st + 0.26, 1.0], [0.0, 0.0, 10.0, 3.0, 0.0, 0.0])

def leg(ph, p):
    T, S, H, lift, st = p['T'], p['S'], p['H'], p['lift'], p['st']
    if ph < st:
        s = ph / st
        ax = S / 2 - S * s
        az = -H + p['bob'] * math.sin(math.pi * s) ** 2
    else:
        s = (ph - st) / (1 - st)
        v = -S / (st * T)                       # ankle velocity relative to hip during stance (mm/s)
        m = v * (1 - st) * T                    # same velocity as slope for the Hermite swing -> no jerk at lift-off / touch-down
        p0, p1 = -S / 2, S / 2
        ax = (2*s**3 - 3*s**2 + 1) * p0 + (s**3 - 2*s**2 + s) * m + (-2*s**3 + 3*s**2) * p1 + (s**3 - s**2) * m
        az = -H + lift * math.sin(math.pi * s) ** 2
    pitch = foot_pitch(ph, st)
    th, phi, ank = ik(ax, az, pitch)
    return dict(ax=ax, az=az, th=th, phi=phi, ank=ank, pitch=pitch, hip=th - p['lean'], toe=toe_curve(ph, st))

def sway_amp(p): return math.degrees(math.atan((SPACING / 2) / (HIPZ_TO_ROLL + p['hcom'])))

def roll(ph, p):
    return sway_amp(p) * math.sin(2 * math.pi * ph)        # + = body tilts onto the LEFT foot; feet land when it is upright

def evaluate(p, mass_kg, n=400):
    A = sway_amp(p); F = mass_kg * G
    t = np.linspace(0, p['T'], n, endpoint=False); dt = t[1] - t[0]
    names = ['hip', 'knee', 'ank', 'roll', 'toe']
    ang = {k: np.zeros((2, n)) for k in names}
    tq = {k: np.zeros((2, n)) for k in ['hip', 'knee', 'ank', 'roll', 'toe']}
    comx = p['hcom'] * math.tan(math.radians(p['lean']))
    Hc = HIPZ_TO_ROLL + p['hcom']; HZ = HZ_BASE + p['hcom']
    c_arr = np.array([Hc * math.sin(math.radians(roll(ti / p['T'], p))) for ti in t])        # lateral COM shift (mm)
    ay = (np.roll(c_arr, -1) - 2 * c_arr + np.roll(c_arr, 1)) / dt**2 * 1e-3                  # m/s^2
    for i, ti in enumerate(t):
        ph = ti / p['T']
        rho = roll(ph, p)
        # a foot is unloaded as soon as the body tilts >0.4 deg away from it (the far hip rises ~0.5 mm); both share only at the crossover
        fL = 0.5 if abs(rho) < 0.4 else (1.0 if rho > 0 else 0.0); f = (fL, 1 - fL)
        c = c_arr[i]
        u = (c - SPACING / 2, c + SPACING / 2)            # COM lateral offset from left / right foot centre (mm)
        zmp = HZ / 1000.0 / G * ay[i] * 1000.0            # ZMP shift from sideways acceleration (mm)
        for l in range(2):
            lp = (ph + 0.5 * l) % 1.0
            q = leg(lp, p)
            ang['hip'][l, i] = q['hip']; ang['knee'][l, i] = q['phi']; ang['ank'][l, i] = q['ank']
            ang['roll'][l, i] = rho; ang['toe'][l, i] = q['toe']
            fl = f[l] if lp < p['st'] else 0.0
            knee_x = -q['ax'] + L1 * math.sin(math.radians(q['th']))
            com_x = -q['ax'] + comx
            tq['ank'][l, i] = F * fl * abs(com_x) * 1e-3 * KGCM
            tq['knee'][l, i] = F * fl * abs(com_x - knee_x) * 1e-3 * KGCM * 0.6      # worst-case share of the 2 knee servos
            tq['hip'][l, i] = (F * fl * comx + 0.15 * G * (0.5 * abs(q['ax'])) * (1 if lp >= p['st'] else 0.3)) * 1e-3 * KGCM
            tq['roll'][l, i] = fl * F * abs(u[l] - zmp) * 1e-3 * KGCM
            tq['toe'][l, i] = F * fl * 25 * 1e-3 * KGCM if q['pitch'] < -3 else 0.0   # push-off load on the toe servo
    res = dict(v=p['S'] / (p['st'] * p['T']))
    ok = True; why = []
    for k in names:
        a = ang[k]; lo, hi = LIM[k]
        if a.min() < lo or a.max() > hi: ok = False; why.append(f'{k} angle {a.min():.0f}..{a.max():.0f}')
        vel = np.abs(np.gradient(a, dt, axis=1)); acc = np.abs(np.gradient(np.gradient(a, dt, axis=1), dt, axis=1))
        res[k + '_vel'] = float(vel.max()); res[k + '_acc'] = float(acc.max())
        if acc.max() > ACC_LIM: ok = False; why.append(f'{k} accel {acc.max():.0f}')
        if vel.max() > SPEED_LIM: ok = False; why.append(f'{k} speed {vel.max():.0f}')
        pk = tq[k].max(); rms = math.sqrt((tq[k] ** 2).mean())
        res[k + '_tq'] = float(pk); res[k + '_rms'] = float(rms)
        if pk > PEAK_FRAC * STALL: ok = False; why.append(f'{k} peak torque {pk:.2f}')
        if rms > RMS_FRAC * STALL: ok = False; why.append(f'{k} rms torque {rms:.2f}')
    # ZMP margin: COM must stay well inside the foot (heel at -30, toe plate to +70 from the ankle)
    xs = [(-leg(ph, p)['ax'] + comx) * -1 for ph in np.linspace(0, p['st'], 50)]
    if max(abs(x) for x in xs) > 24: ok = False; why.append('COM too far from ankle')
    res['ok'] = ok; res['why'] = why
    return res

BASE = dict(T=2.0, S=36.0, H=136.0, lift=14.0, st=0.60, bob=2.0, lean=3.0, hcom=90.0)

if __name__ == '__main__':
    for m in (0.3, 0.4, 0.5, 0.7, 0.9):
        r = evaluate(BASE, m)
        print(f'mass {m} kg  OLD gait: speed {r["v"]:.0f} mm/s ok={r["ok"]} {r["why"][:3]}')
    out = {}
    for m in (0.30, 0.35, 0.40, 0.45, 0.50):
        best = None
        for T, S, H, lift, st in itertools.product([0.8, 0.9, 1.0, 1.1, 1.2, 1.35, 1.5, 1.7, 2.0],
                                                   [20, 24, 28, 32, 36, 40, 44, 48],
                                                   [130, 132, 134, 136, 138],
                                                   [10, 12, 14],
                                                   [0.58, 0.60, 0.62, 0.65]):
            p = dict(BASE, T=T, S=S, H=H, lift=lift, st=st)
            if p['S'] / (st * T) <= (best['v'] if best else 0): continue
            r = evaluate(p, m, n=240)
            if r['ok']: best = dict(r, **p)
        out[m] = best
        if best:
            print(f'mass {m}: T={best["T"]} S={best["S"]} H={best["H"]} lift={best["lift"]} st={best["st"]} -> {best["v"]:.0f} mm/s ({best["v"]*3.6/1000:.2f} km/h)')
            print('   peak torque kg*cm: ' + ', '.join(f'{k} {best[k+"_tq"]:.2f}' for k in ['hip','knee','ank','roll','toe']))
            print('   peak speed deg/s : ' + ', '.join(f'{k} {best[k+"_vel"]:.0f}' for k in ['hip','knee','ank','roll','toe']))
        else:
            print(f'mass {m}: no safe gait found')
