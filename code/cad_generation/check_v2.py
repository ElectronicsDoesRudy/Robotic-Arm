#V2 checks: overlaps in the home pose + joint sweeps (shoulder, elbow, gripper, base yaw)
import glob, os, json, itertools, math, numpy as np, trimesh, manifold3d as m3
from model import GRIP2
P = json.load(open('out/params.json'))['P']; Zs, Ze = P['Zs'], P['Ze']
M = {os.path.basename(f)[:-4]: trimesh.load(f) for f in glob.glob('out/stl_assembly/*.stl')}
def man(tm): return m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
MM = {k: man(v) for k, v in M.items()}
def grp(keys): return trimesh.util.concatenate([M[k] for k in M if any(k.startswith(x) for x in keys)])
def rot(m, ang, axis, pt): return m.copy().apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang), axis, pt))
def gap(a, b):
    A, B = man(a), man(b)
    v = (A ^ B).volume()
    if v > 2.0: return -round(v, 1)
    return round(A.min_gap(B, 10.0), 2)
out = {}
#1 home pose overlaps
ov = []
for a, b in itertools.combinations(sorted(M), 2):
    ba, bb = M[a].bounds, M[b].bounds
    if np.any(ba[1] < bb[0]-0.01) or np.any(bb[1] < ba[0]-0.01): continue
    v = (MM[a] ^ MM[b]).volume()
    if v > 0.5: ov.append((a, b, round(v, 1)))
out['home_overlaps'] = ov
#2 sweeps
armkeys = ['upperarm', 'forearm', 'jaw_', 'rack', 'servo_pinion', 'servo_elbow', 'servo_gripper', 'bearing', 'axle_6mm_231']
upper = grp(['upperarm']); fore = grp(['forearm', 'jaw_', 'rack', 'servo_pinion', 'servo_gripper'])
fixed = grp(['tower', 'disc_', 'top_plate', 'base_skirt', 'electronics_lid', 'wall_'])
movingS = trimesh.util.concatenate([upper, fore])
out['shoulder_upper_only'] = [(a, gap(rot(upper, a, [0, 1, 0], [0, 0, Zs]), fixed)) for a in range(-100, 116, 5)]
out['elbow'] = [(a, gap(rot(fore, a, [0, 1, 0], [0, 0, Ze]), upper)) for a in range(-180, 21, 5)]
G = GRIP2; housing = grp(['forearm']); g0 = 25
res = []
for g in range(0, 61, 5):
    d = g - g0
    A = rot(M['jaw_gear_A'], -d, [0, 0, 1], [G['xA'], G['yA'], 0]); B = rot(M['jaw_gear_B'], d, [0, 0, 1], [G['xA'], G['yB'], 0])
    R = M['rack'].copy(); R.apply_translation([-G['zg']/2*math.radians(d), 0, 0])
    res.append((g, gap(A, B), gap(A, housing), gap(B, housing), gap(A, R), gap(R, housing)))
out['grip(g, A-B, A-housing, B-housing, A-rack, rack-housing)'] = res
arm_all = grp(['tower', 'disc_'] + armkeys)
base_fixed = grp(['top_plate', 'base_skirt', 'electronics_lid', 'base_servo_mount'])
out['base_yaw'] = [(a, gap(rot(arm_all, a, [0, 0, 1], [0, 0, 0]), base_fixed)) for a in range(-90, 91, 15)]
json.dump(out, open('out/v2_checks.json', 'w'), indent=0)
for k, v in out.items(): print(k, v)
