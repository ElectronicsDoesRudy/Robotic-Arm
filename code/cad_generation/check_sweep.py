import glob, os, json, numpy as np, trimesh, manifold3d as m3
P = json.load(open('out/params.json'))['P']; Zs, Ze = P['Zs'], P['Ze']
M = {os.path.basename(f)[:-4]: trimesh.load(f) for f in glob.glob('out/stl_assembly/*.stl')}
def man(tm): return m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
def grp(keys): return trimesh.util.concatenate([M[k] for k in M if any(k.startswith(x) for x in keys)])
def rot(m, ang, axis, pt):
    return m.copy().apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang), axis, pt))
def gap(a, b):
    A, B = man(a), man(b)
    if (A ^ B).volume() > 2.0: return -1.0
    return round(A.min_gap(B, 10.0), 2)
out = {}
upper = grp(['upperarm']); fore = grp(['forearm', 'gear_'])
tower = grp(['tower']); base = grp(['disc_', 'top_plate', 'wall_', 'electronics_lid', 'electronics_tray'])
fixed = trimesh.util.concatenate([tower, base])
out['shoulder'] = [(a, gap(rot(upper, a, [0, 1, 0], [0, 0, Zs]), fixed)) for a in range(-95, 111, 5)]
out['elbow'] = [(a, gap(rot(fore, a, [0, 1, 0], [0, 0, Ze]), upper)) for a in range(-180, 11, 5)]
#gripper: rotate fingers about their own pivots
from model import GR
fi = json.load(open('out/params.json'))['finfo']
A0, B0 = M['gear_finger_A'], M['gear_finger_B']; fa = grp(['forearm'])
res = []
for g in range(-10, 56, 5):   #extra half-angle beyond the 25deg modelled pose
    a = rot(A0, -(g-25), [0, 0, 1], [GR['xg'], GR['y1'], 0]); b = rot(B0, (g-25), [0, 0, 1], [GR['xg'], GR['y2'], 0])
    res.append((g, gap(a, b), min(gap(a, fa), gap(b, fa))))
out['gripper_halfangle_AvsB_fingersvsforearm'] = res
json.dump(out, open('out/sweep_gaps.json', 'w'))
for k, v in out.items(): print(k, v)
arm = grp(['tower', 'upperarm', 'forearm', 'gear_', 'disc_']); stat = grp(['top_plate', 'electronics_lid', 'electronics_tray', 'base_servo_mount', 'wall_'])
out['base'] = [(a, gap(rot(arm, a, [0, 0, 1], [0, 0, 0]), stat)) for a in range(-90, 91, 15)]
print('base', out['base']); json.dump(out, open('out/sweep_gaps.json', 'w'))
