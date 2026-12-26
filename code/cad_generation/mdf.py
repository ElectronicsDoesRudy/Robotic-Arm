#laser-cut MDF parts (4mm) for the base box + turntable. shared by DXF export and 3D assembly.
import math
from shapely.geometry import Polygon, Point, box as sbox, LineString
from shapely.ops import unary_union
from shapely import affinity
from model import TOWER_BOLTS, TT_WIRE_HOLE, TT_ENTRY, TT_CHANNEL, TT_D2, CORNERS, TRAY, P

T = 4.0                         #MDF thickness
BX0, BX1, BY = -180.0, 120.0, 125.0   #wall outer faces
LIP = 6.0                       #plates overhang the walls so tab slots stay closed
H = 62.0                        #wall height between plates
Z0 = 4.0                        #wall bottom (top of bottom plate)
NSEG = 5; SEG = H/NSEG
TAB = 30.0                      #tab width
SLOT_CLR = 0.05                 #extra per side on slots
ESTOP = (78.0, 82.0, 22.5)      #x, y, hole dia
DC_JACK = (-103.0, 30.0, 11.2)  #on back wall: y, z, dia
USB_SLOT = (54.0, 68.0, 35.0, 47.0)   #back wall: y0,y1,z0,z1
TT_D = TT_D2   #V2: 150 (V1 was 160)

TABS = {  #wall -> tab centre positions along the wall (u)
    'back': [-105.0, 105.0], 'front': [-70.0, 70.0],
    'side_pos': [-130.0, 40.0], 'side_neg': [-130.0, 40.0],
}

def R(x0, y0, x1, y1): return sbox(min(x0,x1), min(y0,y1), max(x0,x1), max(y0,y1))
def C(x, y, d): return Point(x, y).buffer(d/2, resolution=48)

#---------------- walls (local u along wall, v = global z) ----------------
def wall(kind):
    if kind in ('back', 'front'):
        u0, u1 = -BY, BY; own_even = True
    else:
        u0, u1 = BX0, BX1; own_even = False
    core = R(u0+T, Z0, u1-T, Z0+H)
    parts = [core]
    for k in range(NSEG):
        owned = (k % 2 == 0) == own_even
        if owned:
            v0 = Z0 + k*SEG; v1 = v0 + SEG
            parts.append(R(u0, v0, u0+T, v1)); parts.append(R(u1-T, v0, u1, v1))
    for uc in TABS[kind]:
        parts.append(R(uc-TAB/2, Z0-T, uc+TAB/2, Z0))
        parts.append(R(uc-TAB/2, Z0+H, uc+TAB/2, Z0+H+T))
    poly = unary_union(parts)
    if kind == 'back':
        y, z, d = DC_JACK; poly = poly.difference(C(y, z, d))
        a, b, c, e = USB_SLOT
        slot = R(a+2, c, b-2, e).union(C(a+2, (c+e)/2, e-c).intersection(R(a, c, a+2, e))).union(C(b-2, (c+e)/2, e-c).intersection(R(b-2, c, b, e)))
        poly = poly.difference(R(a, c, b, e))
    return poly

def wall_footprints():
    """global XY rectangles of each tab (for plate slots)."""
    out = []
    for uc in TABS['back']:  out.append(R(BX0, uc-TAB/2, BX0+T, uc+TAB/2))
    for uc in TABS['front']: out.append(R(BX1-T, uc-TAB/2, BX1, uc+TAB/2))
    for uc in TABS['side_pos']: out.append(R(uc-TAB/2, BY-T, uc+TAB/2, BY))
    for uc in TABS['side_neg']: out.append(R(uc-TAB/2, -BY, uc+TAB/2, -BY+T))
    return [f.buffer(SLOT_CLR, join_style=2) for f in out]

def plate_outline():
    return R(BX0-LIP, -BY-LIP, BX1+LIP, BY+LIP)

def bottom_plate():
    p = plate_outline()
    for f in wall_footprints(): p = p.difference(f)
    return p

def arc_slot(r0, r1, a0, a1, n=80):
    pts = []
    for i in range(n+1):
        a = math.radians(a0 + (a1-a0)*i/n); pts.append((r1*math.cos(a), r1*math.sin(a)))
    for i in range(n, -1, -1):
        a = math.radians(a0 + (a1-a0)*i/n); pts.append((r0*math.cos(a), r0*math.sin(a)))
    poly = Polygon(pts)
    rc = (r0+r1)/2; w = (r1-r0)
    for a in (a0, a1):
        poly = poly.union(C(rc*math.cos(math.radians(a)), rc*math.sin(math.radians(a)), w))
    return poly

def mount_hole():
    sx0 = -P['sv_shaft']
    return R(-20.3, -13.3, 40.6, 13.3)

def tray_hole():
    m = 5.3
    return R(TRAY['x0']-m, TRAY['y0']-m, TRAY['x1']+m, TRAY['y1']+m)

def top_plate():
    p = plate_outline()
    for f in wall_footprints(): p = p.difference(f)
    holes = [mount_hole(), tray_hole(), arc_slot(58, 70, 70, 290), C(ESTOP[0], ESTOP[1], ESTOP[2])]
    for x in (-29, 29):
        for y in (-29, 29): holes.append(C(x, y, 4.5))
    for (x, y) in CORNERS: holes.append(C(x, y, 3.4))
    for h in holes: p = p.difference(h)
    return p

def hexagon_xy(x, y, flats):
    r = flats/2/math.cos(math.pi/6)
    return Polygon([(x+r*math.cos(math.pi/6+k*math.pi/3), y+r*math.sin(math.pi/6+k*math.pi/3)) for k in range(6)])

def turntable_disc(top=False):
    """V2 hole map, every hole has one job:
    centre 8mm = screwdriver access to the base servo horn screw; 4 x 3.4 on r8 = horn to turntable screws;
    4 x (hex top / 4.5 bottom) on the 58mm square = swivel top ring bolts, nuts flush in the top disc;
    4 x 10mm on r41 = screwdriver access to the swivel bottom ring screws (the top ring is turned 45 deg);
    4 x 3.4 at the tower foot corners = tower bolts; top disc slot = wire entry under the tower;
    bottom disc slot = radial wire channel, the wires run hidden between the two discs and drop out past the swivel ring."""
    p = C(0, 0, TT_D)
    holes = [C(0, 0, 8.0)]
    for k in range(4):
        a = math.pi/4 + k*math.pi/2; holes.append(C(8*math.cos(a), 8*math.sin(a), 3.4))
    for x in (-29, 29):
        for y in (-29, 29):
            holes.append(hexagon_xy(x, y, 7.2) if top else C(x, y, 4.5))
    for (x, y) in [(41, 0), (-41, 0), (0, 41), (0, -41)]: holes.append(C(x, y, 10.0))
    for (x, y) in TOWER_BOLTS: holes.append(C(x, y, 3.4))
    if top:
        holes.append(R(*TT_ENTRY))
    else:
        x0, y0, x1, y1 = TT_CHANNEL
        holes.append(R(x0+7, y0, x1, y1).union(C(x0+7, 0, y1-y0)))
    for h in holes: p = p.difference(h)
    return p

def kerf_test():
    """comb with slots 3.8..4.3 and a tab strip; cut both, try which slot grips the 4mm strip."""
    w = [3.8, 3.9, 4.0, 4.1, 4.2, 4.3]
    comb = R(0, 0, 8+14*len(w), 30)
    for i, s in enumerate(w):
        x = 8 + 14*i
        comb = comb.difference(R(x, 15, x+s, 31))
    strip = R(0, 40, 60, 52)
    return unary_union([comb, strip]), w

#---------------- engrave geometry (lines) ----------------
def text_lines(s, x, y, h, rot=0):
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    tp = TextPath((0, 0), s, size=h, prop=FontProperties(family='DejaVu Sans'))
    polys = tp.to_polygons()
    out = []
    for pts in polys:
        ls = LineString(list(pts) + [pts[0]])
        if rot: ls = affinity.rotate(ls, rot, origin=(0, 0))
        out.append(affinity.translate(ls, x, y))
    return out

def arrow(x, y, ang, L=20):
    a = math.radians(ang)
    tip = (x+L*math.cos(a), y+L*math.sin(a))
    l = [LineString([(x, y), tip])]
    for d in (150, -150):
        b = a + math.radians(d)
        l.append(LineString([tip, (tip[0]+6*math.cos(b), tip[1]+6*math.sin(b))]))
    return l

def engraves():
    E = {}
    E['top_plate'] = text_lines('TOP PLATE  (this face up)', -150, 105, 6) + arrow(60, -100, 0) + text_lines('FRONT', 84, -102, 5) \
        + text_lines('E-STOP', 66, 100, 4) + text_lines('ELECTRONICS TRAY', -165, 92, 4)
    E['bottom_plate'] = text_lines('BOTTOM PLATE  (this face up)', -150, 105, 6) + arrow(60, -100, 0) + text_lines('FRONT', 84, -102, 5)
    E['disc_top'] = text_lines('TOP V2', -18, 52, 6) + arrow(48, 0, 0, 22) + [LineString([(-74, 0), (-68, 0)]), LineString([(68, 0), (74, 0)])]
    E['disc_bottom'] = text_lines('BOTTOM V2', -28, 52, 6) + arrow(48, 0, 0, 22)
    E['wall_back'] = text_lines('BACK (outside)', -40, 50, 6) + text_lines('12V', 92, 40, 4) + text_lines('USB', -72, 40, 4)
    E['wall_front'] = text_lines('FRONT (outside)', -42, 50, 6)
    E['wall_side_pos'] = text_lines('LEFT SIDE +Y (outside)', -110, 50, 6)
    E['wall_side_neg'] = text_lines('RIGHT SIDE -Y (outside)', -110, 50, 6)
    return E

def panels():
    """name -> polygon in its own local 2D frame"""
    return {
        'top_plate': top_plate(), 'bottom_plate': bottom_plate(),
        'disc_top': turntable_disc(top=True), 'disc_bottom': turntable_disc(),
        'wall_back': wall('back'), 'wall_front': wall('front'),
        'wall_side_pos': wall('side_pos'), 'wall_side_neg': wall('side_neg'),
    }
