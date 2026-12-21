#minimum gaps between every pair of assembled parts + fastener stand-ins (home pose)
import glob, os, itertools, json, math, numpy as np, trimesh, manifold3d as m3
import cadquery as cq
from model import *
import mdf
def to_man(tm):
    return m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
def cq_tm(s):
    v, f = s.tessellate(0.05, 0.3)
    return trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f)
def hexz(x, y, z0, z1, flats):
    return fuse(prism_xy(hexagon(x, y, flats), z0, z1))
F = {}
tb = P['tt_bot']
for i, (x, y) in enumerate(TOWER_BOLTS):
    F[f'm3_foot_head_{i}'] = cyl_z(x, y, 92, 95, 5.7)
    F[f'm3_foot_nut_{i}'] = hexz(x, y, tb-2.4, tb, 5.5)
for i, (x, y) in enumerate([(a, b) for a in (-29, 29) for b in (-29, 29)]):
    F[f'm4_top_head_{i}'] = cyl_z(x, y, tb-0.8-2.2, tb-0.8, 7.6)
    F[f'm4_top_nut_{i}'] = hexz(x, y, P['tt_top']-3.2, P['tt_top'], 7.0)
    F[f'm4_bot_head_{i}'] = cyl_z(x, y, P['swivel_bot']+0.8, P['swivel_bot']+3.0, 7.6)
    F[f'm4_bot_nut_{i}'] = hexz(x, y, P['plate_top']-4-3.2, P['plate_top']-4, 7.0)
for k in range(4):
    a = math.pi/4 + k*math.pi/2
    F[f'm3_horn_head_{k}'] = cyl_z(8*math.cos(a), 8*math.sin(a), P['tt_top'], P['tt_top']+3, 5.7)
#gear B pin: head on gear, two nuts under the deck
info = json.load(open('out/params.json'))['finfo']
dt = info['deck_top']
F['m3_gearB_head'] = cyl_z(GR['xg'], GR['y2'], dt+4+6, dt+4+6+1.7, 5.7)
F['m3_gearB_nuts'] = hexz(GR['xg'], GR['y2'], dt-2.5-4.8, dt-2.5, 5.5)
F['m3_gearB_shank'] = cyl_z(GR['xg'], GR['y2'], dt-2.5-6, dt+10, 2.9)
M = {os.path.basename(f)[:-4]: trimesh.load(f) for f in glob.glob('out/stl_assembly/*.stl')}
for n, s in F.items(): M[n] = cq_tm(s)
MM = {n: to_man(m) for n, m in M.items()}
names = sorted(M); res = []
for a, b in itertools.combinations(names, 2):
    A, B = M[a].bounds, M[b].bounds
    if np.any(A[0] > B[1] + 1.5) or np.any(B[0] > A[1] + 1.5): continue
    g = MM[a].min_gap(MM[b], 1.5)
    if g < 1.0:
        inter = MM[a] ^ MM[b]
        res.append((round(g, 2), round(inter.volume(), 1), a, b))
for r in sorted(res): print(r)
json.dump(res, open('out/clearance_pairs.json', 'w'))
