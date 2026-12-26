import glob, os, numpy as np, trimesh, json
RHO = 1.27  #PETG g/cm3
rows = []
for f in sorted(glob.glob('out/stl_print/*.stl')):
    n = os.path.basename(f)[:-4]; m = trimesh.load(f)
    ext = m.extents
    nz = m.face_normals[:, 2]; cz = m.triangles_center[:, 2]; A = m.area_faces
    down = nz < -0.01
    onbed = cz < 0.05
    flat = (nz < -0.999) & ~onbed           #horizontal ceilings (bridges / overhang ledges)
    steep = down & (nz > -0.999) & (nz < -0.7072) & ~onbed   #>45 deg from vertical, not flat
    V = m.volume/1000; S = m.area/100     #cm3, cm2
    shell = min(V, S*0.10)                 #~1.0mm skin (3 walls 0.42 / 4-5 top-bottom layers)
    mass = RHO*(shell + 0.15*(V-shell))    #15% gyroid infill
    rows.append(dict(part=n, x=round(ext[0],1), y=round(ext[1],1), z=round(ext[2],1), fits_A1mini=bool(max(ext[0], ext[1]) <= 180 and ext[2] <= 180),
                     solid_cm3=round(V,1), est_g=round(mass,1), bridge_mm2=round(A[flat].sum(),0), steep_overhang_mm2=round(A[steep].sum(),0),
                     watertight=m.is_watertight))
tot = sum(r['est_g'] for r in rows)
pet = sum(r['est_g'] for r in rows if r['part'] != 'tpu_pad')
for r in rows: print(r)
print('PETG estimate g:', round(pet), ' (+10% purge/supports margin ->', round(pet*1.1), ')')
json.dump(rows, open('out/print_check.json', 'w'), indent=1)
