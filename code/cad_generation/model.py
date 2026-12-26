#robotic arm (no-wrist) parametric model, VERSION 2 (from Rudy's design 2 sketches, 26 Dec 2026)
#units: mm. global frame: X forward, Y left, Z up. rotation axis of base = Z axis through origin.
#every printed part is built as "layers": an XZ profile (shapely) extruded over a Y range,
#so every clamshell half prints lying on its outer Y face with no overhangs.
import math, json
import cadquery as cq
from shapely.geometry import Polygon, Point, box as sbox, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity

RES = 64  #circle segments
TOWER_BOLTS = [(46, -17), (46, 17), (-46, -17), (-46, 17)]   #V2: 4 bolts at the 4 corners of the tower foot, all outside the swivel ring (square +-38)
TT_WIRE_HOLE = (-63.0, 0.0, 14.0)   #V1 only (kept for reference)
TT_ENTRY = (-18.0, -8.0, -9.0, 8.0)   #V2 top disc wire entry slot x0,y0,x1,y1 (under the tower foot slot)
TT_CHANNEL = (-69.0, -7.0, -13.0, 7.0) #V2 bottom disc radial wire channel, wires run hidden inside the turntable
TT_D2 = 150.0                         #V2 turntable diameter (was 160)
#MG90S micro servo (gripper, V2). MEASURE YOURS: these are typical datasheet values
M9 = dict(sv_L=22.8, sv_W=12.2, sv_Hb=24.0, sv_Htot=28.5, sv_shaft=6.0, sv_flange_len=32.5, sv_flange_t=2.5, sv_flange_z=16.0, horn_gap=0.5)
GRIP2 = dict(xs=62.0, ys=-9.0, xA=112.0, yA=-5.0, yB=13.0, m=1.0, zp=10, zg=18, x_front=125.0, rack_x0=50.6, rack_len=72.0, pinion_phase=31.0)

#---------------- parameters ----------------
P = dict(
    #servo (MG996R, DS3235 assumed same envelope - MEASURE YOURS)
    sv_L=40.7, sv_W=19.7, sv_Hb=36.8, sv_Htot=42.9, sv_shaft=10.2,
    sv_flange_len=54.5, sv_flange_t=2.5, sv_flange_z=26.8, sv_hole_dx=49.5, sv_hole_dy=10.0,
    horn_gap=3.5,          #spline top -> outer face of horn disc
    #stack heights
    box_floor=4.0, wall_h=62.0, plate=4.0, mount_flange=3.0, swivel_h=8.0, turntable=8.0,
    #arm
    Zs=131.0, link=100.0, elbow_to_grip=160.0,
    axle=6.0, brg_od=19.0, brg_w=6.0, fit=0.15,
    clr=0.3,
)
P['plate_top'] = P['box_floor'] + P['wall_h'] + P['plate']                 #70
P['swivel_bot'] = P['plate_top'] + P['mount_flange']                       #73
P['tt_bot'] = P['swivel_bot'] + P['swivel_h']                              #81
P['tt_top'] = P['tt_bot'] + P['turntable']                                 #89
P['Ze'] = P['Zs'] + P['link']                                              #231

#inner-link Y layout (servo shaft points -Y)
Y = dict(sv_bot=19.0, in_lo=-19.5, in_hi=19.5, wall_lo=-22.5, wall_hi=25.5)
Y['top_face'] = Y['sv_bot'] - P['sv_Hb']                                  #-17.8
Y['split'] = Y['sv_bot'] - P['sv_flange_z']                                #-7.8  (flange underside)
Y['flange_top'] = Y['split'] - P['sv_flange_t'] - 0.2                      #-10.5
Y['spline'] = Y['sv_bot'] - P['sv_Htot']                                   #-23.9
Y['horn_face'] = Y['spline'] - P['horn_gap']                               #-27.4
#outer link (upper arm)
Y['pad_face'] = -27.5; Y['cheekL_in'] = -30.5; Y['cheekL_out'] = -34.0
Y['boss_face'] = 26.5; Y['cheekR_in'] = 30.5; Y['cheekR_out'] = 34.0
Y['pocket_end'] = Y['boss_face'] + P['brg_w']                              #32.5

def circ(x, z, r): return Point(x, z).buffer(r, resolution=RES)
def rect(x0, x1, z0, z1): return sbox(min(x0,x1), min(z0,z1), max(x0,x1), max(z0,z1))
def hexagon(x, z, flats):
    r = flats/2/math.cos(math.pi/6)
    return Polygon([(x+r*math.cos(math.pi/6+k*math.pi/3), z+r*math.sin(math.pi/6+k*math.pi/3)) for k in range(6)])

#---------------- shapely -> cadquery ----------------
def _wire(coords):
    pts = [cq.Vector(x, y, 0) for x, y in list(coords)[:-1]]
    return cq.Wire.makePolygon(pts, close=True)

def face_from_poly(poly):
    poly = poly.buffer(0)
    polys = list(poly.geoms) if isinstance(poly, MultiPolygon) else [poly]
    faces = []
    for p in polys:
        if p.area < 1e-3: continue
        outer = _wire(p.exterior.coords)
        inners = [_wire(i.coords) for i in p.interiors]
        faces.append(cq.Face.makeFromWires(outer, inners))
    return faces

def prism_xz(poly, y0, y1):
    """extrude XZ profile over Y in [y0,y1]"""
    h = y1 - y0
    solids = []
    for f in face_from_poly(poly):
        s = cq.Solid.extrudeLinear(f, cq.Vector(0, 0, h))
        #(x, zp, e) -> rotate +90 about X -> (x, -e, zp) -> translate y1
        s = s.rotate(cq.Vector(0,0,0), cq.Vector(1,0,0), 90).translate(cq.Vector(0, y1, 0))
        solids.append(s)
    return solids

def prism_xy(poly, z0, z1):
    solids = []
    for f in face_from_poly(poly):
        s = cq.Solid.extrudeLinear(f, cq.Vector(0, 0, z1 - z0)).translate(cq.Vector(0, 0, z0))
        solids.append(s)
    return solids

def fuse(solids):
    solids = [s for s in solids if s is not None]
    out = solids[0]
    if len(solids) > 1:
        out = out.fuse(*solids[1:]).clean()
    return out

def build_layers(layers, yrange=None):
    """layers: list of (y0,y1,poly). clipped to yrange."""
    sols = []
    for y0, y1, poly in layers:
        if yrange:
            y0c, y1c = max(y0, yrange[0]), min(y1, yrange[1])
            if y1c - y0c < 1e-6: continue
        else:
            y0c, y1c = y0, y1
        sols += prism_xz(poly, y0c, y1c)
    return fuse(sols)

def cyl_z(x, y, z0, z1, d):
    return cq.Solid.makeCylinder(d/2, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))
def cyl_y(x, z, y0, y1, d):
    return cq.Solid.makeCylinder(d/2, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))
def cbox(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, cq.Vector(x0, y0, z0))

def cut(solid, cutters):
    cutters = [c for c in cutters if c is not None]
    if not cutters: return solid
    return solid.cut(*cutters).clean()

#horn mounting pattern: centre access hole + 4 radial slots (fits most 25T metal disc horns)
def horn_pattern(x, z, centre_d=8.0, r0=6.5, r1=10.5, w=3.4):
    g = [circ(x, z, centre_d/2)]
    for k in range(4):
        a = math.pi/4 + k*math.pi/2
        seg = rect(r0, r1, -w/2, w/2).union(circ(r0, 0, w/2)).union(circ(r1, 0, w/2))
        seg = affinity.rotate(seg, a, origin=(0, 0), use_radians=True)
        g.append(affinity.translate(seg, x, z))
    return unary_union(g)

#=====================================================================
# INNER LINK generic builder (tower + forearm root share the same servo pocket logic)
#=====================================================================
def servo_flange_holes(cx_body, cz, along_x=True):
    """returns list of (x,z) of flange holes; body centre cx_body; servo length along X (or Z)."""
    hx = P['sv_hole_dx']/2; hy = P['sv_hole_dy']/2
    if along_x:
        return [(cx_body+sx*hx, cz+sz*hy) for sx in (-1, 1) for sz in (-1, 1)]
    return [(cz+sz*hy, cx_body+sx*hx) for sx in (-1, 1) for sz in (-1, 1)]

#=====================================================================
# TOWER (shoulder inner link, holds DS3235, sits on turntable)
#=====================================================================
def tower_layers():
    """V2: symmetric about the rotation axis (x=0), rear wire duct removed, chamfered flare down to a wide foot."""
    Zs = P['Zs']; zb = P['tt_top']
    W = 19.0
    flare = Polygon([(-40, zb+4), (40, zb+4), (W, zb+28), (-W, zb+28)])
    outline = unary_union([rect(-W, W, zb, Zs), circ(0, Zs, W+0.5).intersection(rect(-W-1, W+1, Zs-30, Zs+30)), flare])
    foot = rect(-52, 52, zb, zb+4)
    bz1 = Zs + P['sv_shaft']; bz0 = bz1 - P['sv_L']; bzc = (bz0+bz1)/2
    pocket = rect(-10.3, 10.3, bz0-0.4, bz1+0.4)
    channel = rect(-16.5, -10.3, zb+1, Zs+12)          #wire channel inside the tower, runs down into the foot
    cavity = unary_union([pocket, channel])
    fl_half = P['sv_flange_len']/2
    flange = rect(-10.3, 10.3, bzc-fl_half-0.3, bzc+fl_half+0.3)
    L = []
    L.append((Y['wall_lo'], Y['in_lo'], outline.difference(circ(0, Zs, 9.0))))
    L.append((Y['in_lo'], Y['flange_top'], outline.difference(cavity)))
    L.append((Y['flange_top'], Y['split'], outline.difference(cavity.union(flange))))
    L.append((Y['split'], Y['in_hi'], outline.difference(cavity)))
    L.append((Y['in_hi'], Y['wall_hi'], outline.difference(circ(0, Zs, (P['axle']-0.1)/2))))
    L.append((Y['wall_lo'], Y['wall_hi'], foot.difference(channel)))
    holes = servo_flange_holes(bzc, 0, along_x=False)
    return L, holes, bzc

def tower_parts():
    L, holes, bzc = tower_layers()
    zb = P['tt_top']; Zs = P['Zs']
    cut_common = []
    #wire window near top on -X side, open across the split plane
    cut_common.append(cbox(-25, -10.3, -15, 15, Zs-3, Zs+13))
    #V2 wire exit through the foot, straight down into the turntable entry slot
    cut_common.append(cbox(-16.5, -10.3, -8, 8, zb-1, zb+5))
    #cable grooves from servo pocket ends into the side channel (servo lead exits near its bottom face, +Y side)
    cut_common.append(cbox(-16.6, 0, 9, Y['in_hi'], Zs+P['sv_shaft']-P['sv_L']-4.5, Zs+P['sv_shaft']-P['sv_L']+0.5))
    cut_common.append(cbox(-16.6, 0, 9, Y['in_hi'], Zs+P['sv_shaft']-0.5, Zs+P['sv_shaft']+2.5))
    #foot bolts
    for (x, y) in TOWER_BOLTS:   #M3x16 from the top of the foot ledge, nut under the bottom disc
        cut_common.append(cyl_z(x, y, zb-1, zb+5, 3.4))
    #recesses for the 4 horn->turntable bolt heads
    for k in range(4):
        a = math.pi/4 + k*math.pi/2
        cut_common.append(cyl_z(8*math.cos(a), 8*math.sin(a), zb-1, zb+6, 7.0))
    halves = {}
    for name, yr in [('tower_L', (Y['wall_lo'] - 10, Y['split'])), ('tower_R', (Y['split'], 40))]:
        s = build_layers(L, yr)
        cs = list(cut_common)
        for (x, z) in holes:
            if name == 'tower_L':
                cs.append(cyl_y(x, z, -40, Y['split']+0.01, 3.4))
                cs.append(cyl_y(x, z, -40, Y['wall_lo']+3.0, 6.2))          #counterbore
            else:
                cs.append(cyl_y(x, z, Y['split']-1, Y['split']+12, 3.4))
                cs += prism_xz(hexagon(x, z, 5.7), Y['split']-1, Y['split']+2.6)  #nut trap at mating face
        halves[name] = cut(s, cs)
    return halves

#=====================================================================
# UPPER ARM (outer link, two clamshell halves split at y=0)
#=====================================================================
def upper_layers():
    z0, z1 = P['Zs'], P['Ze']
    cheek = unary_union([circ(0, z0, 20), circ(0, z1, 20), rect(-20, 20, z0, z1)])
    hp0 = horn_pattern(0, z0); hp1 = horn_pattern(0, z1)
    pads = unary_union([circ(0, z0, 14), circ(0, z1, 14)])
    bosses = unary_union([circ(0, z0, 15), circ(0, z1, 15)])
    pocket = (P['brg_od'] + P['fit'])/2
    box_outer = rect(-20, 20, z0+24, z1-24)
    box_inner = rect(-18, 18, z0+26, z1-26)
    ring = box_outer.difference(box_inner)
    bpos = [(sx*13, z) for sx in (-1, 1) for z in (z0+32, z1-32)]
    bosses_b = unary_union([circ(x, z, 4.0) for x, z in bpos])
    walls = ring.union(bosses_b)
    L = []
    #-Y side
    L.append((Y['cheekL_out'], Y['cheekL_in'], cheek.difference(hp0).difference(hp1)))
    L.append((Y['cheekL_in'], Y['pad_face'], pads.difference(hp0).difference(hp1)))
    L.append((Y['cheekL_in'], 0, walls))
    #+Y side
    L.append((0, Y['cheekR_in'], walls))
    L.append((Y['boss_face'], Y['cheekR_in'], bosses.difference(circ(0, z0, pocket)).difference(circ(0, z1, pocket))))
    L.append((Y['cheekR_in'], Y['pocket_end'], cheek.difference(circ(0, z0, pocket)).difference(circ(0, z1, pocket))))
    L.append((Y['pocket_end'], Y['cheekR_out'], cheek.difference(circ(0, z0, 7.5)).difference(circ(0, z1, 7.5))))
    return L, bpos

def upper_parts():
    L, bpos = upper_layers()
    z0, z1 = P['Zs'], P['Ze']
    common = [cbox(-10, 10, -14, 14, z0+20, z0+30), cbox(-10, 10, -14, 14, z1-30, z1-20)]
    out = {}
    for name, yr in [('upperarm_L', (-60, 0)), ('upperarm_R', (0, 60))]:
        s = build_layers(L, yr)
        cs = list(common)
        for (x, z) in bpos:
            cs.append(cyl_y(x, z, -40, 40, 3.4))
            if name == 'upperarm_L':
                cs.append(cyl_y(x, z, -40, Y['cheekL_out']+3.0, 6.2))
            else:
                cs += prism_xz(hexagon(x, z, 5.7), -0.5, 2.6)
        out[name] = cut(s, cs)
    return out

#=====================================================================
# FOREARM (inner link at elbow + gripper housing), clamshell split at flange plane
#=====================================================================
GR = dict(xg=110.0, y1=-9.5, y2=10.5)   #V1 gear centres

def forearm_layers():
    """V2: straight, slim box beam. elbow MG996R stays at the root, MG90S upright behind the gripper drives a rack
    that turns jaw gear A, gear A turns gear B (the V1 gear idea kept)."""
    Ze = P['Ze']; G = GRIP2
    zt, zbm = Ze + 14.0, Ze - 22.0              #straight top and bottom
    xf = G['x_front']
    outline = unary_union([circ(0, Ze, 21.5), rect(0, xf, zbm, zt)])
    cavity = unary_union([outline.buffer(-2.5, join_style=2)])
    bx0 = -P['sv_shaft']; bx1 = bx0 + P['sv_L']; bxc = (bx0+bx1)/2
    fl_half = P['sv_flange_len']/2
    eblocks = unary_union([rect(-21.5, bx0-0.3, Ze-12, Ze+10.8),
                           rect(bx1+0.3, bxc+fl_half+0.3+0.5, Ze-12, Ze+10.8)])
    eflange = rect(bxc-fl_half-0.3, bxc+fl_half+0.3, Ze-10.3, Ze+10.3)
    solid_inside = eblocks.intersection(outline)
    front_open = rect(100, xf+5, Ze-2, Ze+11.5)  #jaws swing out here (side walls removed between the top wall and the chin)
    L = []
    L.append((Y['wall_lo'], Y['in_lo'], outline.difference(circ(0, Ze, 9.0)).difference(front_open)))
    L.append((Y['in_lo'], Y['flange_top'], outline.difference(cavity).union(solid_inside).difference(front_open)))
    L.append((Y['flange_top'], Y['split'], outline.difference(cavity).union(solid_inside).difference(eflange).difference(front_open)))
    L.append((Y['split'], Y['in_hi'], outline.difference(cavity).union(solid_inside).difference(front_open)))
    #+Y wall: full 6mm at the elbow (axle press fit), thinned to 2.5 where gear B needs room
    thin = rect(75, xf+5, Ze-19.5, Ze+11.5)
    L.append((Y['in_hi'], 23.0, outline.difference(circ(0, Ze, (P['axle']-0.1)/2)).difference(thin).difference(front_open)))
    L.append((23.0, Y['wall_hi'], outline.difference(circ(0, Ze, (P['axle']-0.1)/2)).difference(front_open)))
    #MG90S geometry (upright, shaft up at xs,ys, body toward the elbow)
    sb = Ze - 19.5                                   #servo bottom on the floor
    x1s = G['xs'] + M9['sv_shaft']; x0s = x1s - M9['sv_L']; xcs = (x0s+x1s)/2
    f0 = sb + M9['sv_flange_z']; f1 = f0 + M9['sv_flange_t']; fh = M9['sv_flange_len']/2
    info = dict(zt=zt, zbm=zbm, servo_bot=sb, spline_top=sb+M9['sv_Htot'], case_top=sb+M9['sv_Hb'],
                gs=(x0s, x1s, f0, f1, xcs, fh), zg0=Ze-1.0, zg1=Ze+11.0)   #jaw part: claw layer Ze-1..Ze+5, gear layer Ze+5..Ze+11 (same level as rack and pinion)
    return L, info

def forearm_internals(info):
    """ribs, ledges, posts and the chin, as solids (fused before the clamshell split)."""
    Ze = P['Ze']; G = GRIP2
    x0s, x1s, f0, f1, xcs, fh = info['gs']; fl = Ze - 19.5
    S = []
    S.append(cbox(40.0, 100.0, -19.6, -16.0, fl, Ze+5.0 - 0.3))                 #rack guide rib, rack slides on its top (stops before the jaw swing zone)
    S.append(cbox(38.5, x0s-0.3, -16.0, -2.5, fl, f0))                          #MG90S rear ledge under the flange
    S.append(cbox(x1s+0.3, 80.0, -16.0, -2.5, fl, f0))                          #front ledge
    S.append(cbox(38.5, x0s-0.3, -16.0, -2.5, f1+0.2, info['case_top']-0.5))    #retainers above the flange
    S.append(cbox(x1s+0.3, 80.0, -16.0, -2.5, f1+0.2, info['case_top']-0.5))
    S.append(cbox(x0s, x1s, -2.6, 0.5, fl, Ze-8.0))                             #side stop on the +Y face
    S.append(cbox(85.0, 122.5, -19.6, 20.6, fl, Ze-8.0))                        #chin: solid lower front, holds the joining bolts
    for y in (G['yA'], G['yB']):
        S.append(cyl_z(G['xA'], y, fl, info['zg0']-0.5, 8.0))                   #posts the gears sit on
    return S

FA_BOLTS = None
def forearm_parts():
    L, info = forearm_layers()
    Ze = P['Ze']; G = GRIP2
    whole = build_layers(L)
    whole = whole.fuse(*forearm_internals(info)).clean()
    x0s, x1s, f0, f1, xcs, fh = info['gs']
    cs = []
    cs.append(cbox(2, 16, -12, 12, Ze-24, Ze-17))                               #wire slot down into the upper arm
    cs.append(cbox(-21.6, -10.0, 9, Y['in_hi'], Ze-13, Ze-4))                   #elbow servo lead groove
    cs.append(cyl_z(G['xs'], G['ys'], info['zt']-4, info['zt']+1, 6.0))           #screwdriver hole over the pinion screw
    for y in (G['yA'], G['yB']):                                                #M3x40 gear axles ("pins"), nut trapped in the floor
        cs.append(cyl_z(G['xA'], y, info['zbm']-1, info['zt']+1, 3.4))
        cs += prism_xy(hexagon(G['xA'], y, 5.7), info['zbm']-1, info['zbm']+2.5)
    for x in (x0s - 3.5, x1s + 6.0):                                            #MG90S flange screw pilots (2mm self tappers)
        cs.append(cyl_z(x, -8.7, f0-6, f1+0.1, 1.6))
    whole = cut(whole, cs)
    bxc = -P['sv_shaft'] + P['sv_L']/2
    ehx = [(x, Ze+dz) for x in (bxc-P['sv_hole_dx']/2, bxc+P['sv_hole_dx']/2) for dz in (-5, 5)]
    jb = [(41.5, Ze-12), (74.0, Ze-12), (92.0, Ze-14), (104.0, Ze-14)]
    out = {}
    for name, yr in [('forearm_L', (-60, Y['split'])), ('forearm_R', (Y['split'], 60))]:
        s = whole.intersect(cbox(-40, 200, yr[0], yr[1], Ze-60, Ze+60)).clean()
        hs = []
        for (x, z) in ehx + jb:
            if name == 'forearm_L':
                hs.append(cyl_y(x, z, -40, Y['split']+0.01, 3.4))
                hs.append(cyl_y(x, z, -40, Y['wall_lo']+3.0, 6.2))
            else:
                hs.append(cyl_y(x, z, Y['split']-1, Y['split']+12, 3.4))
                hs += prism_xz(hexagon(x, z, 5.7), Y['split']-1, Y['split']+2.6)
        out[name] = cut(s, hs)
    return out, info

#=====================================================================
# GRIPPER V2: jaw gears (18T m1) w/ serrated claws, MG90S pinion (10T), rack
#=====================================================================
def involute_gear(z=20, m=1.0, pa=20.0, steps=8):
    rp = z*m/2; ra = rp + m; rf = rp - 1.25*m; rb = rp*math.cos(math.radians(pa))
    def inv(a): return math.tan(a) - a
    a_p = math.acos(rb/rp)
    half_tooth_ang = math.pi/(2*z) + inv(a_p)
    pts = []
    for k in range(z):
        c = 2*math.pi*k/z
        flank = []
        for i in range(steps+1):
            r = rb + (ra - rb)*i/steps
            r = max(r, rb)
            a = math.acos(min(1, rb/r))
            th = half_tooth_ang - inv(a)
            flank.append((r, th))
        left = [(r*math.cos(c-th), r*math.sin(c-th)) for r, th in flank]
        right = [(r*math.cos(c+th), r*math.sin(c+th)) for r, th in reversed(flank)]
        rr = max(rf, 0.1)
        a0 = c - half_tooth_ang - 0.02
        pts.append((rr*math.cos(a0), rr*math.sin(a0)))
        pts += left + right
        a1 = c + half_tooth_ang + 0.02
        pts.append((rr*math.cos(a1), rr*math.sin(a1)))
    return Polygon(pts).buffer(0).buffer(-0.1)   #0.1mm off every flank = about 0.2mm backlash for printed teeth

def rack_profile(m=1.0, length=72.0, back=3.5, pa=20.0):
    """teeth face +Y, pitch line at y=0, x from 0 to length"""
    p = math.pi*m; t = math.tan(math.radians(pa))
    hw_p = p/4 - 0.1                                  #0.1 backlash per flank
    pts = [(0, -1.25*m - back)]
    n = int(length // p)
    x = 0.0
    pts.append((0, -1.25*m))
    for k in range(n):
        c = (k + 0.5)*p
        pts += [(c - hw_p - 1.25*m*t, -1.25*m), (c - hw_p + m*t, m), (c + hw_p - m*t, m), (c + hw_p + 1.25*m*t, -1.25*m)]
    pts += [(length, -1.25*m), (length, -1.25*m - back)]
    return Polygon(pts).buffer(0)

def claw_profile(mirror=False):
    """jaw A in its gear frame: arm along +X, closes toward +Y. serrated inner edge, tapered outer edge."""
    pts = [(-2, -7.5), (14, -5.0), (40, -2.0), (63, 3.0), (66, 6.0), (64, 8.5)]
    #serrations on the inner edge from x=62 back to x=16
    x = 62.0; up = True
    teeth = []
    while x > 16:
        teeth.append((x, 8.5 if up else 6.5)); x -= 2.0; up = not up
    pts += teeth + [(14, 8.0), (6, 8.0), (-2, 7.5)]
    poly = Polygon(pts).buffer(0)
    if mirror: poly = affinity.scale(poly, 1, -1, origin=(0, 0))
    return poly

def gripper_parts():
    G = GRIP2; m = G['m']
    gear = involute_gear(G['zg'], m)
    out = {}
    for name in ('jaw_gear_A', 'jaw_gear_B'):
        mir = name.endswith('B')
        gg = affinity.rotate(gear, 180.0/G['zg'], origin=(0, 0)) if mir else gear   #half pitch so A and B mesh
        claw = claw_profile(mir)
        tall = claw.intersection(rect(23, 80, -20, 20))
        #claw layer on the bed (0..5.5, 0.5 under the rack) w/ a hub disc, gear on top (6..12, level w/ rack and pinion), taller grip face outside the housing (0..14)
        s = fuse(prism_xy(claw.union(circ(0, 0, 8.0)), 0, 5.5) + prism_xy(circ(0, 0, 7.6), 5.4, 6.1) + prism_xy(gg, 6, 12) + prism_xy(tall, 0, 14))
        out[name] = cut(s, [cyl_z(0, 0, -1, 15, 3.5)])
    pin = involute_gear(G['zp'], m)
    p = fuse(prism_xy(pin, 0, 6) + prism_xy(circ(0, 0, 4.2), 0, 6))
    out['servo_pinion_10T'] = cut(p, [cyl_z(0, 0, -1, 7, 4.7), cyl_z(0, 0, 4.5, 7, 4.6)])   #spline press fit + M2 screw head
    out['rack'] = fuse(prism_xy(rack_profile(m, G['rack_len']), 0, 6))
    return out

#V1 gripper kept for the version comparison renders
def gripper_parts_v1():
    gear = involute_gear()
    arm = rect(-6, 70, -4, 4)
    out = {}
    for name in ('gear_finger_A', 'gear_finger_B'):
        gg = gear if name == 'gear_finger_A' else affinity.rotate(gear, 9.0, origin=(0, 0))
        s = fuse(prism_xy(gg, 0, 6) + prism_xy(arm, 0, 10))
        out[name] = s
    return out

#=====================================================================
# BASE SKIRT (V2): printed ring glued on the top plate, hides the swivel plate and the wires under the turntable
#=====================================================================
def base_skirt():
    pt = P['plate_top']
    ring = circ(0, 0, 73.0).difference(circ(0, 0, 71.0))
    foot = circ(0, 0, 76.0).difference(circ(0, 0, 70.6))
    return fuse(prism_xy(foot, pt, pt+1.5) + prism_xy(ring, pt, pt+9.0))

#=====================================================================
# BASE SERVO MOUNT (drops into top-plate hole, flange clamped under swivel ring)
#=====================================================================
def base_mount():
    pt = P['plate_top']
    sx0 = -P['sv_shaft']; sx1 = sx0 + P['sv_L']; sxc = (sx0+sx1)/2
    fl = P['sv_flange_len']/2
    spline_top = P['tt_bot'] - P['horn_gap']   #horn disc top touches turntable underside
    bot = spline_top - P['sv_Htot']
    fl_z = bot + P['sv_flange_z']
    flange = rect(-38, 44, -38, 38)
    opening = rect(sxc-fl-0.5, sxc+fl+0.5, -10.3, 10.3)
    body_out = rect(-20, 40.3, -13, 13)
    body_in_top = opening
    body_in_low = rect(sx0-0.4, sx1+0.4, -10.3, 10.3)
    s = []
    s += prism_xy(flange.difference(opening), pt, pt+P['mount_flange'])
    s += prism_xy(body_out.difference(body_in_top), fl_z, pt)
    s += prism_xy(body_out.difference(body_in_low), fl_z-12, fl_z)
    m = fuse(s)
    cs = []
    for x in (-29, 29):
        for y in (-29, 29):
            cs.append(cyl_z(x, y, pt-1, pt+5, 4.5))
    for x in (sxc-P['sv_hole_dx']/2, sxc+P['sv_hole_dx']/2):
        for y in (-5, 5):
            cs.append(cyl_z(x, y, fl_z-20, fl_z+1, 3.4))
    #wire windows in the long walls
    cs.append(cbox(-2, 22, -20, 20, fl_z-12-1, fl_z-3))
    m = cut(m, cs)
    return m, dict(spline_top=spline_top, servo_bot=bot, flange_z=fl_z)

#=====================================================================
# ELECTRONICS TRAY + LID + corner blocks
#=====================================================================
TRAY = dict(x0=-168.0, x1=-88.0, y0=-80.0, y1=80.0, z0=15.0)
def tray_parts():
    pt = P['plate_top']
    x0, x1, y0, y1, z0 = TRAY['x0'], TRAY['x1'], TRAY['y0'], TRAY['y1'], TRAY['z0']
    w = 2.0
    outer = rect(x0, x1, y0, y1); inner = rect(x0+w, x1-w, y0+w, y1-w)
    s = []
    s += prism_xy(outer, z0, z0+2)                              #floor
    s += prism_xy(outer.difference(inner), z0+2, pt-5)          #walls
    #45 deg flare: 5 slices of 1mm, each 1mm wider
    #45 deg flare as a true loft (offset 0 at pt-5 -> offset 5 at pt)
    def rw(o, z):
        return cq.Wire.makePolygon([cq.Vector(x0-o, y0-o, z), cq.Vector(x1+o, y0-o, z), cq.Vector(x1+o, y1+o, z), cq.Vector(x0-o, y1+o, z)], close=True)
    flare = cq.Solid.makeLoft([rw(0, pt-5), rw(5, pt)], True)
    flare = flare.cut(cbox(x0+w, x1-w, y0+w, y1-w, pt-6, pt+1))
    s.append(flare)
    s += prism_xy(rect(x0-8, x1+8, y0-8, y1+8).difference(inner), pt, pt+3)   #flange
    #two rails that lift the ESP32 8mm (stick it on with foam tape) so the micro USB plug lines up with the back wall slot
    for yr in ((57, 59), (63, 65)):
        s += prism_xy(rect(-164, -112, yr[0], yr[1]), z0+2, z0+22)   #20mm: room for Dupont housings on the downward pins
    t = fuse(s)
    cs = []
    #floor grid holes 10mm pitch
    for gx in range(int(x0)+8, int(x1)-4, 10):
        for gy in range(int(y0)+8, int(y1)-4, 10):
            cs.append(cyl_z(gx, gy, z0-1, z0+3, 3.2))
    #notches open from the top
    cs.append(cbox(x0-10, x0+3, 54, 68, z0+4, pt+5))          #USB plug (back)
    cs.append(cbox(-160, -148, y0-10, y0+3, 45, pt+5))        #DC leads (-Y side)
    cs.append(cbox(x1-3, x1+10, -22, 22, 45, pt+5))           #arm + e-stop cables (+X side)
    t = cut(t, cs)
    #lid (built in assembly position)
    lo = rect(x0-8, x1+8, y0-8, y1+8)
    rim_o = rect(x0+w+0.3, x1-w-0.3, y0+w+0.3, y1-w-0.3); rim_i = rim_o.buffer(-1.6, join_style=2)
    l = fuse(prism_xy(lo, pt+3, pt+6) + prism_xy(rim_o.difference(rim_i), pt-1, pt+3))
    vents = [cbox(-160+i*9, -156+i*9, -72, 20, pt+2, pt+7) for i in range(8)]
    vents.append(cbox(-160, -150, 55, 70, pt+2, pt+7))        #finger pull / cable relief
    l = cut(l, vents)
    return t, l

CORNERS = [(-167, -112), (-167, 112), (107, -112), (107, 112)]
def corner_blocks():
    out = {}
    pz = P['plate_top'] - P['plate']
    for i, (x, y) in enumerate(CORNERS):
        b = fuse(prism_xy(rect(x-9, x+9, y-9, y+9), pz-20, pz))
        out[f'corner_block_{i+1}'] = cut(b, [cyl_z(x, y, pz-16, pz+1, 2.8)])
    return out

#=====================================================================
# simple stand-ins for bought parts (assembly/render only)
#=====================================================================
def servo_dummy(shaft_xyz, shaft_dir, length_dir, D=None, horn=True):
    """box servo + spline cylinder. shaft_dir/length_dir unit vectors (axis tuples)."""
    import numpy as np
    D = D or P
    sd = np.array(shaft_dir, float); ld = np.array(length_dir, float); wd = np.cross(sd, ld)
    S = np.array(shaft_xyz, float)
    bot_c = S - sd*D['sv_Htot'] + ld*(D['sv_L']/2 - D['sv_shaft'])
    #body box via makeBox in local then transform: build from 8 corners as hull is overkill; use loft of rect
    hL, hW = D['sv_L']/2, D['sv_W']/2
    def pt(a, b, c): return cq.Vector(*(bot_c + ld*a + wd*b + sd*c))
    base = cq.Wire.makePolygon([pt(-hL,-hW,0), pt(hL,-hW,0), pt(hL,hW,0), pt(-hL,hW,0)], close=True)
    body = cq.Solid.extrudeLinear(cq.Face.makeFromWires(base), cq.Vector(*(sd*D['sv_Hb'])))
    fl0 = bot_c + sd*D['sv_flange_z']
    hf = D['sv_flange_len']/2
    def pf(a, b, c): return cq.Vector(*(fl0 + ld*a + wd*b + sd*c))
    fb = cq.Wire.makePolygon([pf(-hf,-hW,0), pf(hf,-hW,0), pf(hf,hW,0), pf(-hf,hW,0)], close=True)
    flange = cq.Solid.extrudeLinear(cq.Face.makeFromWires(fb), cq.Vector(*(sd*D['sv_flange_t'])))
    spl = cq.Solid.makeCylinder(6.5 if D is P else 2.4, D['sv_Htot']-D['sv_Hb'], cq.Vector(*(S - sd*(D['sv_Htot']-D['sv_Hb']))), cq.Vector(*sd))
    hdisc = cq.Solid.makeCylinder(12.5, 3.0, cq.Vector(*(S + sd*(D['horn_gap']-3.0))), cq.Vector(*sd))
    return body.fuse(flange, spl, hdisc).clean() if horn else body.fuse(flange, spl).clean()

#=====================================================================
# HORN SPACERS (shoulder): fill the gap if the DS3235 flange top to horn face is shorter than the MG996R's 17.1mm
#=====================================================================
def horn_spacers():
    ring = circ(0, 0, 14).difference(horn_pattern(0, 0))
    return {f'horn_spacer_{t}mm': fuse(prism_xy(ring, 0, t)) for t in (1, 2, 3, 4, 5)}
