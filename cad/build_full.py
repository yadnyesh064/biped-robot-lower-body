import sys, os, itertools, pickle
import numpy as np, trimesh
sys.argv = ['x', 'out']
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build as B
from build import box, cyl, U, D, servo_cuts, servo_dummy, frame, boolean

OUT = 'out/full'; os.makedirs(OUT, exist_ok=True)
SPACING = 76.0                       # leg centre to leg centre
YC = -SPACING / 2                    # pelvis centre plane
MIR = np.eye(4); MIR[1, 1] = -1; MIR[1, 3] = -SPACING

def mirror(m):
    m2 = m.copy(); m2.apply_transform(MIR)
    if m2.volume < 0: m2.invert()
    return m2

# ---------------- pelvis plate + waist servo housing (one printed part)
M8 = frame((0, YC, 58.5), (0, 0, 1), (1, 0, 0))          # waist twist servo, shaft up
plate = box((-14, 14), (YC - 63.9, 25.9), (32, 36))
house = box((-12, 22.5), (YC - 9, YC + 9), (36, 52))
pelvis = U([plate, house])
cut = servo_cuts(M8)
for x in (-9, 9):
    for y in (-32, -6, -44, -70):
        cut.append(cyl((x, y, 31), (x, y, 37), 1.7, None, 24))
pelvis = D(pelvis, cut)

waist_plate = U([cyl((0, YC, 63.9), (0, YC, 66.9), 22, None, 64)])
wc = [cyl((0, YC, 63.8), (0, YC, 66.0), 3.0, None, 32)]
wc += [cyl((x, YC, 63.8), (x, YC, 66.3), 0.85, None, 16) for x in (-8.5, 8.5)]
wc += [cyl((x, y, 62), (x, y, 68), 1.7, None, 24) for x, y in ((16, YC), (-16, YC), (0, YC + 16), (0, YC - 16))]
waist_plate = D(waist_plate, wc)

# ---------------- assemble
PARTS, SERV = {}, {}
for n, m in B.PRINT.items():
    PARTS['L_' + n] = m
    PARTS['R_' + n] = mirror(m)
PARTS['pelvis'] = pelvis
PARTS['waist_plate'] = waist_plate
for n, (b, h) in B.SERV.items():
    SERV['L_' + n] = (b, h)
    SERV['R_' + n] = (mirror(b), mirror(h))
SERV['S8_waist'] = servo_dummy(M8)

HOSTMAP = {('L_' + k): 'L_' + v for k, v in B.HOST.items()}
HOSTMAP.update({('R_' + k): 'R_' + v for k, v in B.HOST.items()})
HOSTMAP['S8_waist'] = 'pelvis'

if __name__ == '__main__':
    for n, m in PARTS.items():
        m.export(f'{OUT}/{n}.stl')
        print(f'{n:22s} watertight={m.is_watertight} vol={m.volume/1000:6.1f} cm3  bbox={np.round(m.extents,0)}')
    tot = sum(m.volume for m in PARTS.values()) / 1000
    print(f'total printed volume {tot:.0f} cm3 -> ~{tot*1.24:.0f} g solid, ~{tot*1.24*0.45:.0f} g at ~25% infill')
    pickle.dump(dict(PARTS=PARTS, SERV=SERV, HOST=HOSTMAP), open(f'{OUT}/full.pkl', 'wb'))

    def overlap(a, b):
        ea, eb = a.bounds, b.bounds
        if np.any(ea[1] < eb[0]) or np.any(eb[1] < ea[0]): return 0.0
        return boolean.intersection([a, b], engine='manifold').volume
    bad = 0
    names = list(PARTS)
    for a, b in itertools.combinations(names, 2):
        v = overlap(PARTS[a], PARTS[b])
        if v > 0.01: print(' PART OVERLAP', a, b, round(v, 2)); bad += 1
    for s, (body, horn) in SERV.items():
        for n in names:
            for nm, g in (('body', body), ('horn', horn)):
                v = overlap(g, PARTS[n])
                if v > 0.01: print(' SERVO HIT', s, nm, n, round(v, 2)); bad += 1
    for (a, (ab, _)), (b, (bb, _)) in itertools.combinations(SERV.items(), 2):
        v = overlap(ab, bb)
        if v > 0.01: print(' SERVO/SERVO', a, b, round(v, 2)); bad += 1
    print('interference problems:', bad)
    # closest approach between the two legs (the hip blocks touch at the centre line by design, so they are excluded)
    from scipy.spatial import cKDTree
    def pts(side):
        L = [m for k, m in PARTS.items() if k.startswith(side) and 'hip_block' not in k] + \
            [b for k, (b, h) in SERV.items() if k.startswith(side) and 'S1_hip' not in k]
        return np.vstack([m.sample(20000) for m in L])
    dist, _ = cKDTree(pts('L_')).query(pts('R_'))
    print(f'closest approach between the legs below the hips: {dist.min():.1f} mm')
    # shaft directions -> servo sign check for the mirrored leg
    for nm, M in B.SERVOS.items():
        zl = M[:3, 2]; zr = (MIR[:3, :3] @ zl)
        print(f'{nm:15s} shaft L {np.round(zl,0)}  R {np.round(zr,0)}  same-direction={bool(np.dot(zl,zr)>0)}')
