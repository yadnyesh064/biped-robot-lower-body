"""Electronics box for 2x NodeMCU (ESP8266) + 1x MPU6050 (GY-521).  Bolts to the waist plate (4x M3 on a 16 mm radius).
Box frame: origin at box centre on the floor underside, +X = robot forward, USB ends face the rear (-X)."""
import sys, os, itertools, pickle
import numpy as np, trimesh
sys.argv = ['x', 'out']
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build as B
from build import box, cyl, U, D, boolean

OUT = 'out/box'; os.makedirs(OUT, exist_ok=True)

# ---------------- parameters (mm)
F = 4.0                      # floor thickness
HB = 24.0                    # height of base rim
IX, IY = 31.0, 44.0          # half inner size  (62 x 88 cavity)
WALL = 3.0
OX, OY = IX + WALL, IY + WALL
EAR_R, EAR_X, EAR_Y = 4.2, OX, OY      # screw ears sit on the outer corners
SHELF_T, SHELF_D = 5.0, 8.0            # board shelf: height under board support, depth from end wall
BOARD_Z = F + 12.0           # underside of NodeMCU boards (pins hang 11 mm into the space below)
BOARD_L, BOARD_W, PCB_T = 58.0, 31.0, 1.6
BY = 27.5                    # board centre line (+/-)
GYRO_PAD_H = 10.0

def tri_prism(pts, z0, z1):
    n = len(pts)
    v = [(x, y, z0) for x, y in pts] + [(x, y, z1) for x, y in pts]
    f = [(0, 2, 1), (3, 4, 5)]
    for i in range(n):
        j = (i + 1) % n
        f += [(i, j, n + j), (i, n + j, n + i)]
    m = trimesh.Trimesh(vertices=v, faces=f); m.fix_normals(); return m

# ================= BASE =================
base = U([box((-OX, OX), (-OY, OY), (0, HB))] +
         [cyl((sx * EAR_X, sy * EAR_Y, 0), (sx * EAR_X, sy * EAR_Y, HB), EAR_R, None, 48) for sx in (-1, 1) for sy in (-1, 1)] +
         [box((-IX if s < 0 else IX - SHELF_D, -IX + SHELF_D if s < 0 else IX), (-IY, IY), (BOARD_Z - SHELF_T, BOARD_Z)) for s in (-1, 1)] +
         [box((-11.5, 11.5), (-11, 11), (F - 0.5, F + GYRO_PAD_H))])
cuts = [box((-IX, IX), (-IY, IY), (F, HB + 1))]                                         # cavity
# cavity must not eat the pad / shelves: re-add them after the cut (done by building them as separate union below)
base = D(U([box((-OX, OX), (-OY, OY), (0, HB))] +
           [cyl((sx * EAR_X, sy * EAR_Y, 0), (sx * EAR_X, sy * EAR_Y, HB), EAR_R, None, 48) for sx in (-1, 1) for sy in (-1, 1)]), cuts)
base = U([base] +
         [box((-IX - 0.5, -IX + SHELF_D), (-IY, IY), (BOARD_Z - SHELF_T, BOARD_Z)),
          box((IX - SHELF_D, IX + 0.5), (-IY, IY), (BOARD_Z - SHELF_T, BOARD_Z)),
          box((-11.5, 11.5), (-11, 11), (F - 0.5, F + GYRO_PAD_H))])
cut = []
for sx in (-1, 1):
    for sy in (-1, 1):
        cut.append(cyl((sx * EAR_X, sy * EAR_Y, 8), (sx * EAR_X, sy * EAR_Y, HB + 1), 1.3, None, 24))      # M3 self-tap (2.6 mm)
for (x, y) in ((16, 0), (-16, 0), (0, 16), (0, -16)):                                                       # waist-plate bolts
    cut.append(cyl((x, y, -1), (x, y, F + 1), 1.7, None, 32))
    cut.append(cyl((x, y, F - 2.4), (x, y, F + 1), 3.3, None, 32))                                           # screw-head counterbore
cut.append(box((-10.9, 10.9), (-8.5, 8.5), (F + GYRO_PAD_H - 1.8, F + GYRO_PAD_H + 1)))                     # gyro pocket (GY-521 21.2x16.4)
cut.append(box((-11.3, 11.3), (-8.7, -4.9), (F + 1.0, F + GYRO_PAD_H + 1)))                                  # gyro header slot, pins down
for sx in (-1, 1):
    cut.append(box((sx * (IX - 0.5) - 0.0 if False else min(sx * (IX - 0.5), sx * (OX + 1)), max(sx * (IX - 0.5), sx * (OX + 1))),
                   (-30, 30), (F, F + 6)))                                                                  # wire slots both ends
for sy in (-1, 1):
    cut.append(box((-OX - 1, -IX + 0.5), (sy * BY - 7, sy * BY + 7), (BOARD_Z + 0.3, HB + 1)))               # USB micro cut-outs (rear)
base = D(base, cut)

# ================= LID =================
lid = U([box((-OX, OX), (-OY, OY), (HB, HB + 3))] +
        [cyl((sx * EAR_X, sy * EAR_Y, HB), (sx * EAR_X, sy * EAR_Y, HB + 3), EAR_R, None, 48) for sx in (-1, 1) for sy in (-1, 1)])
lip = D(box((-IX + 0.3, IX - 0.3), (-IY + 0.3, IY - 0.3), (HB - 3, HB + 0.01)),
        [box((-IX + 2.3, IX - 2.3), (-IY + 2.3, IY - 2.3), (HB - 4, HB + 1))])
holds = []
for sy in (-1, 1):
    for sx in (-1, 1):
        for dy in (-11, 11):
            holds.append(box((sx * 24.0 if sx > 0 else -26.0, sx * 26.0 if sx > 0 else -24.0), (sy * BY + dy - 2, sy * BY + dy + 2), (BOARD_Z + PCB_T + 0.2, HB + 0.01)))
posts = [cyl((sx * 8.5, 6.5, F + GYRO_PAD_H + 0.2), (sx * 8.5, 6.5, HB + 0.01), 1.5, None, 24) for sx in (-1, 1)]
arrow = tri_prism([(24, 0), (12, -6), (12, 6)], HB + 3 - 0.01, HB + 3.8)
lid = U([lid, lip, arrow] + holds + posts)
lc = [cyl((sx * EAR_X, sy * EAR_Y, HB - 1), (sx * EAR_X, sy * EAR_Y, HB + 4), 1.7, None, 24) for sx in (-1, 1) for sy in (-1, 1)]
for sy in (-1, 1):                                                                                           # vents over the NodeMCUs
    for x in (-18, -9, 0, 9, 18):
        lc.append(box((x - 1, x + 1), (sy * BY - 11, sy * BY + 11), (HB - 1, HB + 4)))
lid = D(lid, lc)

# print orientation of the lid: plate on the bed
lid_print = lid.copy()
lid_print.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
lid_print.apply_translation([0, 0, -lid_print.bounds[0][2]])

# ================= electronics dummies (for fit check + pictures) =================
def nodemcu(sy):
    pcb = box((-BOARD_L / 2, BOARD_L / 2), (sy * BY - BOARD_W / 2, sy * BY + BOARD_W / 2), (BOARD_Z, BOARD_Z + PCB_T))
    usb = box((-BOARD_L / 2 - 1.3, -BOARD_L / 2 + 4.5), (sy * BY - 3.8, sy * BY + 3.8), (BOARD_Z + PCB_T, BOARD_Z + PCB_T + 3.0))
    shield = box((BOARD_L / 2 - 16, BOARD_L / 2 - 1), (sy * BY - 8, sy * BY + 8), (BOARD_Z + PCB_T, BOARD_Z + PCB_T + 3.2))
    pins = [box((-19.05, 19.05), (sy * BY + s * 11.43 - 1.27, sy * BY + s * 11.43 + 1.27), (BOARD_Z - 8.5, BOARD_Z)) for s in (-1, 1)]
    return pcb, [usb, shield], pins
def gyro():
    pcb = box((-10.6, 10.6), (-8.2, 8.2), (F + GYRO_PAD_H - 1.8, F + GYRO_PAD_H - 0.2))
    chip = box((-2, 2), (-2, 2), (F + GYRO_PAD_H - 0.2, F + GYRO_PAD_H + 0.8))
    pins = box((-10.16, 10.16), (-7.67, -5.13), (F + 1.2, F + GYRO_PAD_H - 1.8))
    return pcb, [chip], [pins]

PARTS = dict(box_base=base, box_lid=lid)
DUMMY = {}
for nm, sy in (('nodemcu_A', 1), ('nodemcu_B', -1)):
    DUMMY[nm] = nodemcu(sy)
DUMMY['gyro'] = gyro()

if __name__ == '__main__':
    base.export(f'{OUT}/box_base.stl'); lid_print.export(f'{OUT}/box_lid_print_orientation.stl'); lid.export(f'{OUT}/box_lid_assembled.stl')
    for n, m in (('base', base), ('lid', lid)):
        print(f'{n:5s} watertight={m.is_watertight} vol={m.volume/1000:.1f} cm3 bbox={np.round(m.extents,1)}')
    print(f'~{(base.volume+lid.volume)/1000*1.24*0.5:.0f} g at ~25% infill / ~{(base.volume+lid.volume)/1000*1.24:.0f} g solid')
    def vol(a, b):
        if np.any(a.bounds[1] < b.bounds[0]) or np.any(b.bounds[1] < a.bounds[0]): return 0.0
        return boolean.intersection([a, b], engine='manifold').volume
    bad = 0
    elec = {}
    for n, (pcb, tops, pins) in DUMMY.items():
        for k, g in [(n + '_pcb', pcb)] + [(n + f'_top{i}', t) for i, t in enumerate(tops)] + [(n + f'_pin{i}', p) for i, p in enumerate(pins)]:
            elec[k] = g
            for pn, part in PARTS.items():
                v = vol(g, part)
                if v > 0.01: print(' HIT', k, pn, round(v, 2)); bad += 1
    for a, b in itertools.combinations(elec, 2):
        if a.split('_')[0] + a.split('_')[1] == b.split('_')[0] + b.split('_')[1]: continue
        v = vol(elec[a], elec[b])
        if v > 0.01: print(' ELEC/ELEC', a, b, round(v, 2)); bad += 1
    v = vol(base, lid); print('base/lid overlap', round(v, 2)); bad += v > 0.01
    print('interference problems:', bad)
    # lid z-clearance over tallest part
    tall = max(t.bounds[1][2] for n, (p, ts, pi) in DUMMY.items() for t in ts)
    print(f'tallest component top z={tall:.1f}, lid underside z={HB:.1f} -> clearance {HB - tall:.1f} mm')
    pickle.dump(dict(base=base, lid=lid, DUMMY=DUMMY), open(f'{OUT}/box.pkl', 'wb'))
