import numpy as np, trimesh, itertools, json, sys
from trimesh import boolean

OUT = sys.argv[1] if len(sys.argv) > 1 else 'out'
import os; os.makedirs(OUT, exist_ok=True)

def frame(o, zdir, xdir):
    z = np.array(zdir, float); z /= np.linalg.norm(z)
    x = np.array(xdir, float); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    M = np.eye(4); M[:3, 0] = x; M[:3, 1] = y; M[:3, 2] = z; M[:3, 3] = o
    return M

def box(xr, yr, zr, M=None):
    m = trimesh.creation.box(extents=[xr[1]-xr[0], yr[1]-yr[0], zr[1]-zr[0]])
    m.apply_translation([(xr[0]+xr[1])/2, (yr[0]+yr[1])/2, (zr[0]+zr[1])/2])
    if M is not None: m.apply_transform(M)
    return m

def cyl(p0, p1, r, M=None, n=48):
    m = trimesh.creation.cylinder(radius=r, segment=[p0, p1], sections=n)
    if M is not None: m.apply_transform(M)
    return m

def U(L): return boolean.union(L, engine='manifold')
def D(a, L): return boolean.difference([a] + L, engine='manifold')

# ---------- MG90S ----------
def servo_cuts(M):
    cuts = [box((-6.35, 17.15), (-6.55, 6.55), (-22.9, -6.4), M)]
    for xl in (-8.4, 19.2):
        cuts.append(cyl((xl, 0, -11.0), (xl, 0, -6.0), 0.85, M, 16))
    return cuts

def servo_dummy(M):
    parts = [box((-6, 16.8), (-6.2, 6.2), (-22.5, 0), M),
             box((-10.85, 21.65), (-6.2, 6.2), (-6.5, -4.0), M),
             cyl((0, 0, 0), (0, 0, 2.5), 5.75, M),
             cyl((0, 0, 2.5), (0, 0, 5.4), 2.4, M)]
    body = U(parts)
    horn = U([box((-10.5, 10.5), (-2.3, 2.3), (3.0, 5.4), M),
              cyl((0, 0, 3.0), (0, 0, 5.4), 4.0, M)])
    return body, horn

def pilots(face_pts):
    return [cyl(a, b, 0.85, None, 16) for a, b in face_pts]

# ---------- parameters ----------
ZK, ZA, ZR, ZS = -70.0, -140.0, -162.0, -181.0   # knee, ankle-pitch, ankle-roll, sole heights
XT, ZT = 40.0, -166.0                            # toe hinge

M1 = frame((0, 14.4, 0),      (0, -1, 0), (0, 0, 1))      # hip pitch
M2 = frame((0, 0, -17.5),     (0, 0, -1), (1, 0, 0))      # thigh rotation
M3 = frame((0, 12.4, ZK),     (0, -1, 0), (0, 0, 1))      # knee A (outer)
M4 = frame((0, -12.4, ZK),    (0, 1, 0),  (0, 0, 1))      # knee B (inner)
M5 = frame((0, 14.4, ZA),     (0, -1, 0), (0, 0, 1))      # ankle pitch
M6 = frame((-11, 0, ZR),      (-1, 0, 0), (0, 0, 1))      # ankle roll
M7 = frame((XT, 12, ZT),      (0, 1, 0),  (-1, 0, 0))     # toe
SERVOS = dict(S1_hip=M1, S2_thigh=M2, S3_knee_A=M3, S4_knee_B=M4, S5_ankle_pitch=M5, S6_ankle_roll=M6, S7_toe=M7)

# ---------- 1. hip block (fixed to pelvis) ----------
hip = U([box((-8, 8), (20.9, 25.9), (-12.5, 32)),
         box((-14, 14), (-38, 25.9), (29, 32))])
cut = servo_cuts(M1)
for x in (-9, 9):
    for y in (-32, -6):
        cut.append(cyl((x, y, 27), (x, y, 34), 1.7, None, 24))
hip = D(hip, cut)

# ---------- 2. thigh upper (holds thigh-rotation servo) ----------
t_up = box((-12, 22.5), (-9, 9), (-11, 11))
cut = servo_cuts(M2)
cut += [cyl((0, 8.0, z), (0, 9.5, z), 0.85, None, 16) for z in (-8.5, 8.5)]
cut += [cyl((0, 6.9, 0), (0, 9.5, 0), 3.0, None, 32)]
t_up = D(t_up, cut)

# ---------- 3. thigh lower (knee fork) ----------
t_lo = U([cyl((0, 0, -25.9), (0, 0, -22.9), 12, None, 64),
          box((-8, 8), (-8, 8), (-48.5, -24)),
          box((-8, 8), (-23.9, 23.9), (-48.0, -41.0)),
          box((-8, 8), (18.9, 23.9), (-82, -47.5)),
          box((-8, 8), (-23.9, -18.9), (-82, -47.5))])
t_lo = D(t_lo, servo_cuts(M3) + servo_cuts(M4) +
         [cyl((0, 0, -26.5), (0, 0, -22.0), 3.0, None, 32)] +
         [cyl((x, y, -26.5), (x, y, -24.5), 0.85, None, 16) for x in (-8.5, 8.5) for y in (0,)])

# ---------- 4. shin (knee boss + ankle fork) ----------
shin = U([cyl((0, -7, ZK), (0, 7, ZK), 11, None, 64),
          box((-8, 8), (-7, 7), (-112, ZK)),
          box((-8, 8), (-23.9, 23.9), (-118.0, -111.0)),
          box((-8, 8), (20.9, 25.9), (-152, -117.5)),
          box((-8, 8), (-25.9, -20.9), (-152, -117.5))])
cut = servo_cuts(M5)
cut += [cyl((0, -26.5, ZA), (0, -20.0, ZA), 1.7, None, 24)]
# knee horn pilots (both sides)
for z in (ZK-8.5, ZK+8.5):
    cut.append(cyl((0, 5.0, z), (0, 7.5, z), 0.85, None, 16))
    cut.append(cyl((0, -7.5, z), (0, -5.0, z), 0.85, None, 16))
cut += [cyl((0, 4.0, ZK), (0, 7.5, ZK), 3.0, None, 32), cyl((0, -7.5, ZK), (0, -4.0, ZK), 3.0, None, 32)]
shin = D(shin, cut)

# ---------- 5. ankle block (pitch horn on right, roll servo inside) ----------
ank = U([box((-4.5, 14), (-9, 9), (-174, -130)),
         cyl((0, -20.4, ZA), (0, -8, ZA), 3.5, None, 32)])
cut = servo_cuts(M6)
cut += [cyl((0, 7.0, z), (0, 9.5, z), 0.85, None, 16) for z in (ZA-8.5, ZA+8.5)]
cut += [cyl((0, 6.9, ZA), (0, 9.5, ZA), 3.0, None, 32)]
cut += [cyl((0, -22, ZA), (0, -10, ZA), 1.6, None, 24)]
ank = D(ank, cut)

# ---------- 6. foot + toe ----------
foot = U([box((-30, 28), (-23, 23), (ZS, ZS+4)),
          box((-19.4, -16.4), (-12, 12), (ZS, ZR+11)),
          cyl((-19.4, 0, ZR), (-16.4, 0, ZR), 11, None, 48),
          box((17.5, 28), (0.5, 5.5), (-177.5, -174)),
          box((17.5, 52.5), (0.5, 5.5), (-174, -158))])
cut = servo_cuts(M7)
cut += [cyl((-19.9, 0, ZR+dz), (-18.0, 0, ZR+dz), 0.85, None, 16) for dz in (-8.5, 8.5)]
cut += [cyl((-19.9, 0, ZR), (-17.5, 0, ZR), 3.0, None, 32)]
foot = D(foot, cut)

toe = U([box((XT, 70), (-14, 20.4), (ZS, ZS+3)),
         box((XT-10, XT+10), (17.4, 20.4), (ZS, ZT)),
         cyl((XT, 17.4, ZT), (XT, 20.4, ZT), 10, None, 48)])
toe = D(toe, [cyl((XT, 16.9, ZT), (XT, 20.9, ZT), 3.0, None, 32)] +
        [cyl((XT+dx, 17.0, ZT), (XT+dx, 18.5, ZT), 0.85, None, 16) for dx in (-8.5, 8.5)])

PRINT = dict(hip_block=hip, thigh_upper=t_up, thigh_lower=t_lo, shin=shin, ankle_block=ank, foot=foot, toe_plate=toe)

HOST = dict(S1_hip='hip_block', S2_thigh='thigh_upper', S3_knee_A='thigh_lower', S4_knee_B='thigh_lower',
            S5_ankle_pitch='shin', S6_ankle_roll='ankle_block', S7_toe='foot')

SERV = {k: servo_dummy(M) for k, M in SERVOS.items()}

if __name__ == '__main__':
    import pickle
    for k, m in PRINT.items():
        m.export(f'{OUT}/{k}.stl')
        print(f'{k:14s} watertight={m.is_watertight} vol={m.volume/1000:.1f} cm3 bbox={np.round(m.extents,1)}')
    pickle.dump(dict(PRINT=PRINT, SERV=SERV, HOST=HOST), open(f'{OUT}/model.pkl', 'wb'))
    # interference checks
    names = list(PRINT)
    print('--- printed part vs printed part overlap (mm3) ---')
    for a, b in itertools.combinations(names, 2):
        v = boolean.intersection([PRINT[a], PRINT[b]], engine='manifold').volume
        if v > 0.01: print(' OVERLAP', a, b, round(v, 2))
    print('--- servo vs printed parts ---')
    for s, (body, horn) in SERV.items():
        for n in names:
            for nm, g in (('body', body), ('horn', horn)):
                v = boolean.intersection([g, PRINT[n]], engine='manifold').volume
                if v > 0.01: print(' HIT', s, nm, n, round(v, 2))
    print('--- servo vs servo ---')
    for (a, (ab, ah)), (b, (bb, bh)) in itertools.combinations(SERV.items(), 2):
        v = boolean.intersection([ab, bb], engine='manifold').volume
        if v > 0.01: print(' HIT', a, b, round(v, 2))
    print('done')
