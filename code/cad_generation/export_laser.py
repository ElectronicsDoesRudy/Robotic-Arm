#writes DXF (R2010, mm) + SVG for the laser. CUT = red, ENGRAVE = blue.
import sys, os, math
import ezdxf
from shapely.geometry import Polygon, MultiPolygon, LineString
from shapely import affinity
import mdf

KERF = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15
OUT = 'out/laser'; os.makedirs(OUT, exist_ok=True)
MIRROR = {'wall_back', 'wall_side_pos'}   #drawn as seen from outside

def comp(poly):
    return poly.buffer(KERF/2, join_style=2, mitre_limit=3) if KERF > 0 else poly

def rings(poly):
    polys = list(poly.geoms) if isinstance(poly, MultiPolygon) else [poly]
    for p in polys:
        yield list(p.exterior.coords)
        for i in p.interiors: yield list(i.coords)

def bounds_of(geoms):
    xs=[];ys=[]
    for g in geoms:
        b=g.bounds; xs+= [b[0],b[2]]; ys+=[b[1],b[3]]
    return min(xs),min(ys),max(xs),max(ys)

def prepared():
    P = mdf.panels(); E = mdf.engraves()
    out = {}
    for name, poly in P.items():
        if name in MIRROR: poly = affinity.scale(poly, -1, 1, origin=(0, 0))
        out[name] = (comp(poly), E.get(name, []))
    kt, widths = mdf.kerf_test()
    lbl = []
    for i, w in enumerate(widths):
        lbl += mdf.text_lines(f'{w:.1f}', 8+14*i, 5, 3)
    lbl += mdf.text_lines(f'kerf test  k={KERF}', 4, 54, 3)
    out['kerf_test'] = (comp(kt), lbl)   #engrave text sits under/over parts, fine
    return out

def place(geom, dx, dy):
    return affinity.translate(geom, dx, dy)

def layout(parts):
    """pack into 1000 x 500 bed, 8mm gaps. returns name -> (poly, lines) moved."""
    order = [('top_plate', 5, 5), ('bottom_plate', 330, 5), ('disc_top', 655, 5), ('disc_bottom', 825, 5),
             ('wall_side_pos', 5, 280), ('wall_side_neg', 315, 280), ('wall_back', 625, 280),
             ('wall_front', 5, 362), ('kerf_test', 265, 362)]
    out = {}
    for name, x, y in order:
        poly, lines = parts[name]
        b = poly.bounds
        dx, dy = x-b[0], y-b[1]
        out[name] = (place(poly, dx, dy), [place(l, dx, dy) for l in lines])
    return out

def write_dxf(path, items):
    doc = ezdxf.new('R2010', setup=False)
    doc.header['$INSUNITS'] = 4; doc.header['$MEASUREMENT'] = 1
    doc.layers.add('CUT', color=1); doc.layers.add('ENGRAVE', color=5)
    msp = doc.modelspace()
    for name, (poly, lines) in items.items():
        for r in rings(poly):
            msp.add_lwpolyline([(x, y) for x, y in r[:-1]], close=True, dxfattribs={'layer': 'CUT', 'color': 1})
        for l in lines:
            msp.add_lwpolyline(list(l.coords), close=False, dxfattribs={'layer': 'ENGRAVE', 'color': 5})
    doc.saveas(path)

def write_svg(path, items, W=None, Hh=None):
    geoms = [p for p, _ in items.values()]
    x0, y0, x1, y1 = bounds_of(geoms)
    if W is None: W, Hh = x1+5, y1+5
    def pth(coords):
        return 'M' + ' L'.join(f'{x:.3f},{Hh-y:.3f}' for x, y in coords)
    body = []
    for name, (poly, lines) in items.items():
        d = ' '.join(pth(r) + ' Z' for r in rings(poly))
        body.append(f'<g id="{name}"><path d="{d}" fill="none" stroke="#FF0000" stroke-width="0.025"/>')
        for l in lines:
            body.append(f'<path d="{pth(l.coords)}" fill="none" stroke="#0000FF" stroke-width="0.025"/>')
        body.append('</g>')
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.1f}mm" height="{Hh:.1f}mm" viewBox="0 0 {W:.3f} {Hh:.3f}">\n' + '\n'.join(body) + '\n</svg>\n'
    open(path, 'w').write(svg)

parts = prepared()
lay = layout(parts)
#check fits
x0,y0,x1,y1 = bounds_of([p for p,_ in lay.values()])
print('layout extents', round(x1,1), round(y1,1))
assert x1 <= 1000 and y1 <= 500
tag = f'k{int(round(KERF*100)):03d}'
write_dxf(f'{OUT}/base_all_parts_1000x500_{tag}.dxf', lay)
write_svg(f'{OUT}/base_all_parts_1000x500_{tag}.svg', lay, 1000, 500)
os.makedirs(f'{OUT}/single_parts', exist_ok=True)
for name, (poly, lines) in parts.items():
    b = poly.bounds
    item = {name: (place(poly, 5-b[0], 5-b[1]), [place(l, 5-b[0], 5-b[1]) for l in lines])}
    write_dxf(f'{OUT}/single_parts/{name}_{tag}.dxf', item)
    write_svg(f'{OUT}/single_parts/{name}_{tag}.svg', item)
#cut length estimate
L = sum(p.length for p,_ in lay.values())
print('total cut length m', round(L/1000,2))
for n,(p,_) in lay.items(): print(n, [round(v,1) for v in p.bounds])
