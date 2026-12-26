import os, sys, json, math, time
import cadquery as cq
import numpy as np
from model import *
import mdf

OUT = 'out'
for d in ['stl_print', 'stl_assembly', 'step']: os.makedirs(f'{OUT}/{d}', exist_ok=True)
t0 = time.time()
parts = {}
parts.update(tower_parts())
parts.update(upper_parts())
fa, finfo = forearm_parts(); parts.update(fa)
parts.update(gripper_parts())
parts['base_skirt'] = base_skirt()
mount, minfo = base_mount(); parts['base_servo_mount'] = mount
tray, lid = tray_parts(); parts['electronics_tray'] = tray; parts['electronics_lid'] = lid
parts.update(corner_blocks())
parts.update(horn_spacers())
print('built', len(parts), 'parts in', round(time.time()-t0), 's')

#---------- print orientation ----------
O = cq.Vector(0, 0, 0)
def to_bed(s):
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-(bb.xmin+bb.xmax)/2, -(bb.ymin+bb.ymax)/2, -bb.zmin))
def print_orient(name, s):
    if name.endswith('_L'): s = s.rotate(O, cq.Vector(1, 0, 0), 90)     #-Y face down
    elif name.endswith('_R'): s = s.rotate(O, cq.Vector(1, 0, 0), -90)  #+Y face down
    elif name in ('electronics_lid', 'base_servo_mount'): s = s.rotate(O, cq.Vector(1, 0, 0), 180)
    return to_bed(s)
QTY = {}
printed = {}
for n, s in parts.items():
    p = print_orient(n, s); printed[n] = p
    cq.exporters.export(cq.Workplane().add(p), f'{OUT}/stl_print/{n}.stl', tolerance=0.03, angularTolerance=0.15)
    cq.exporters.export(cq.Workplane().add(p), f'{OUT}/step/{n}.step')

#---------- assembly ----------
def rotY(s, ang, cx, cz):
    return s.rotate(cq.Vector(cx, 0, cz), cq.Vector(cx, 1, cz), ang)
def rotZ(s, ang):
    return s.rotate(O, cq.Vector(0, 0, 1), ang)

def mdf_solid(name, poly):
    T = mdf.T
    if name in ('top_plate', 'bottom_plate'):
        z0 = 0 if name == 'bottom_plate' else mdf.Z0 + mdf.H
        return fuse(prism_xy(poly, z0, z0+T))
    if name in ('disc_bottom', 'disc_top'):
        z0 = P['tt_bot'] if name == 'disc_bottom' else P['tt_bot']+T
        return fuse(prism_xy(poly, z0, z0+T))
    #walls: local (u,v)
    if name in ('wall_back', 'wall_front'):
        x0 = mdf.BX0 if name == 'wall_back' else mdf.BX1-T
        s = fuse(prism_xz(poly, 0, T))   #profile in (x=u, z=v), y 0..T  -> need u along Y
        s = s.rotate(O, cq.Vector(0, 0, 1), 90)       #(u,0..T,v) -> (-(0..T), u, v)
        return s.translate(cq.Vector(x0+T, 0, 0))
    y0 = mdf.BY-T if name == 'wall_side_pos' else -mdf.BY
    return fuse(prism_xz(poly, y0, y0+T))

def hardware():
    H = {}
    #base servo (MG996R), shaft up at origin
    H['servo_base'] = servo_dummy((0, 0, minfo['spline_top']), (0, 0, 1), (1, 0, 0))
    #swivel plate stand-in
    sq = rect(-38, 38, -38, 38).difference(circ(0, 0, 18))
    H['swivel_plate'] = fuse(prism_xy(sq, P['swivel_bot'], P['swivel_bot']+0.8) + prism_xy(sq, P['tt_bot']-0.8, P['tt_bot'])
                             + prism_xy(circ(0, 0, 32).difference(circ(0, 0, 26)), P['swivel_bot'], P['tt_bot']))
    #boards in tray (ESP32, PCA9685, buck)
    z = TRAY['z0'] + 2 + 20 + 1   #rails + foam tape
    H['esp32'] = cbox(-165, -110, 47, 75, z, z+1.6).fuse(cbox(-166.5, -161, 57, 65, z+1.6, z+4.6))
    H['pca9685'] = cbox(-160, -98, 10, 35, z, z+1.6).fuse(cbox(-135, -105, 12, 33, z+1.6, z+10))
    H['buck_12a'] = cbox(-160, -100, -75, -25, z, z+28)
    return H

def arm_pose(a0=0, a1=0, a2=0, grip=25):
    """V2"""
    """a0 base yaw, a1 shoulder (+ = lean forward), a2 elbow relative, grip finger half-angle"""
    Zs, Ze = P['Zs'], P['Ze']
    A = {}
    A['tower_L'] = parts['tower_L']; A['tower_R'] = parts['tower_R']
    A['servo_shoulder_DS3235'] = servo_dummy((0, Y['spline'], Zs), (0, -1, 0), (0, 0, -1))
    up = {'upperarm_L': parts['upperarm_L'], 'upperarm_R': parts['upperarm_R']}
    for z in (Zs, Ze):
        up[f'bearing_626_{int(z)}'] = cyl_y(0, z, Y['boss_face'], Y['pocket_end'], 19).cut(cyl_y(0, z, 0, 40, 6))
        up[f'axle_6mm_{int(z)}'] = cyl_y(0, z, Y['in_hi'], Y['pocket_end']+0.5, 6)
    G = GRIP2
    fo = {'forearm_L': parts['forearm_L'], 'forearm_R': parts['forearm_R'],
          'servo_elbow_MG996R': servo_dummy((0, Y['spline'], Ze), (0, -1, 0), (1, 0, 0)),
          'servo_gripper_MG90S': servo_dummy((G['xs'], G['ys'], finfo['spline_top']), (0, 0, 1), (-1, 0, 0), D=M9, horn=False)}
    #grip = jaw opening angle in degrees (0 = parallel / closed). rack moves back 9mm per radian of jaw, pinion turns 9/5 of that
    gr = math.radians(grip)
    shift = -G['zg']/2*G['m']*gr
    zl = finfo['zg0']
    fo['jaw_gear_A'] = rotZ(parts['jaw_gear_A'], -grip).translate(cq.Vector(G['xA'], G['yA'], zl))
    fo['jaw_gear_B'] = rotZ(parts['jaw_gear_B'], grip).translate(cq.Vector(G['xA'], G['yB'], zl))
    fo['rack'] = parts['rack'].translate(cq.Vector(G['rack_x0'] + shift, G['yA'] - G['zg']/2*G['m'], zl + 6))
    fo['servo_pinion_10T'] = rotZ(parts['servo_pinion_10T'], G['pinion_phase'] + math.degrees(shift/(G['zp']/2*G['m']))).translate(cq.Vector(G['xs'], G['ys'], zl + 6))
    #elbow rotation (forearm about elbow axle), then shoulder rotation on upper arm + forearm
    fo = {k: rotY(v, a2, 0, Ze) for k, v in fo.items()}
    moving = {**up, **fo}
    moving = {k: rotY(v, a1, 0, Zs) for k, v in moving.items()}
    A.update(moving)
    #turntable discs
    pn = mdf.panels()
    A['disc_bottom'] = mdf_solid('disc_bottom', pn['disc_bottom'])
    A['disc_top'] = mdf_solid('disc_top', pn['disc_top'])
    return {k: rotZ(v, a0) for k, v in A.items()}

def base_static():
    B = {}
    pn = mdf.panels()
    for n in ('bottom_plate', 'top_plate', 'wall_back', 'wall_front', 'wall_side_pos', 'wall_side_neg'):
        B[n] = mdf_solid(n, pn[n])
    B['base_servo_mount'] = parts['base_servo_mount']
    B['electronics_tray'] = parts['electronics_tray']; B['electronics_lid'] = parts['electronics_lid']
    B['base_skirt'] = parts['base_skirt']
    for i in range(4): B[f'corner_block_{i+1}'] = parts[f'corner_block_{i+1}']
    B.update(hardware())
    return B

if __name__ == '__main__':
    base = base_static()
    arm = arm_pose()
    asm = {**base, **arm}
    for n, s in asm.items():
        cq.exporters.export(cq.Workplane().add(s), f'{OUT}/stl_assembly/{n}.stl', tolerance=0.05, angularTolerance=0.2)
    #one STEP with everything
    a = cq.Assembly(name='robotic_arm_no_wrist')
    for n, s in asm.items(): a.add(s, name=n)
    a.save(f'{OUT}/step/assembly_home_pose.step')
    json.dump({'finfo': finfo, 'minfo': minfo, 'Y': Y, 'P': P}, open(f'{OUT}/params.json', 'w'), indent=1, default=float)
    print('done', round(time.time()-t0), 's')
