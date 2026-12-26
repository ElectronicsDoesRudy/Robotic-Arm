import os, math, numpy as np, pyvista as pv, cadquery as cq
from render import render, load
import build
from model import P, Y, GRIP2 as G
OUT = 'out/renders'; os.makedirs(OUT, exist_ok=True)
Zs, Ze = P['Zs'], P['Ze']
TMP = 'out/tmp_pose'; os.makedirs(TMP, exist_ok=True)
R, Gr, Pu, Or, Bl = '#d62828', '#2b9348', '#7b2cbf', '#f77f00', '#1d70b8'
def pose_meshes(a0, a1, a2, grip, tag):
    d = f'{TMP}/{tag}'; os.makedirs(d, exist_ok=True)
    arm = build.arm_pose(a0, a1, a2, grip)
    for n, s in arm.items():
        cq.exporters.export(cq.Workplane().add(s), f'{d}/{n}.stl', tolerance=0.08, angularTolerance=0.3)
    M = load('out/stl_assembly', skip=list(arm.keys())); M.update(load(d)); return M
def wire():
    pts = np.array([(-13.4, 2, 150), (-13.4, 2, 100), (-13.4, 2, 88), (-16, 2, 85.2), (-35, 2, 85.2), (-50, 2, 84.5),
                    (-60, 2, 78), (-64, 2, 70), (-66, 2, 62), (-75, 2, 54), (-90, 2, 52)])
    return pv.Spline(pts, 200).tube(radius=1.8)
ISO = ((1, -1.3, 0.8), (0, 0, 1))
HOME = load('out/stl_assembly')
render(HOME, f'{OUT}/v2_01_full_home.png', view=ISO, edges=True, zoom=1.25, notes=[
    ((G['xA']+45, 4, 236), 'serrated claw', Or), ((70, -22, 245), 'straight slim forearm', Bl),
    ((0, 0, 108), 'chamfered foot', Gr), ((60, -55, 76), 'skirt hides wires', Pu), ((46, -17, 93), '4 corner bolts', R)])
R1 = pose_meshes(35, 45, -35, 40, 'reach')
render(R1, f'{OUT}/v2_02_reach_pose.png', view=((1.2, -1.0, 0.6), (0, 0, 1)), edges=True, zoom=1.25)
#exploded arm
keys = ['tower', 'upperarm', 'forearm', 'servo_shoulder', 'servo_elbow', 'servo_gripper', 'jaw', 'rack', 'servo_pinion', 'bearing', 'axle', 'disc']
A = {n: HOME[n] for n in HOME if any(n.startswith(k) for k in keys)}
ex = {}
for n in A:
    dy = -55 if n.endswith('_L') else (55 if n.endswith('_R') else 0)
    if n.startswith('upperarm'): dy *= 1.6
    if n.startswith(('servo_shoulder', 'servo_elbow')): dy = -20
    if n.startswith(('bearing', 'axle')): dy = 75
    if n.startswith('jaw'): ex[n] = (25, 0, 45); continue
    if n in ('rack', 'servo_pinion_10T'): ex[n] = (0, 0, 32); continue
    if n.startswith('servo_gripper'): ex[n] = (0, -10, 0); continue
    if n == 'disc_top': ex[n] = (0, 0, -25); continue
    if n == 'disc_bottom': ex[n] = (0, 0, -45); continue
    ex[n] = (0, dy, 0)
render(A, f'{OUT}/v2_03_exploded_arm.png', view=((1, -0.9, 0.35), (0, 0, 1)), explode=ex, edges=True, zoom=1.1, notes=[
    ((-30, -77, 110), 'tower L', Bl), ((0, -122, 190), 'upper arm L', Bl), ((90, -77, 225), 'forearm L', Bl),
    ((140, 4, 280), 'jaw gears 18T + claws', Or), ((85, -16, 271), 'rack', Or), ((62, -9, 271), 'pinion 10T', Or),
    ((56, -19, 222), 'MG90S', R), ((0, 80, 140), '626 bearing + 6mm axle', Gr), ((0, 0, 50), 'turntable discs', Pu)])
#forearm inside (L half hidden)
F = {n: HOME[n] for n in HOME if any(n.startswith(k) for k in ['forearm_R', 'servo_elbow', 'servo_gripper', 'jaw', 'rack', 'servo_pinion'])}
render(F, f'{OUT}/v2_05_forearm_inside.png', view=((0.1, -1, 0.45), (0, 0, 1)), edges=True, zoom=1.45, focus=(75, 0, 231), notes=[
    ((15, -22, 231), 'elbow MG996R (stays)', Bl), ((50, -15, 220), 'MG90S, flange on ledges', R), ((62, -12, 242), 'pinion 10T on spline', Or),
    ((88, -14, 242), 'rack slides on the rib', Or), ((112, -5, 242), 'jaw gear A', Gr), ((112, 13, 244), 'gear B (pin = M3x40)', Gr),
    ((100, 0, 215), 'solid chin, 2 bolts', Pu), ((9, 0, 209), 'wire slot to upper arm', R)])
#gripper closed / open (top view)
for g, tag in ((0, 'closed'), (50, 'open')):
    M = pose_meshes(0, 0, 0, g, f'grip{g}')
    Gm = {n: M[n] for n in M if any(n.startswith(k) for k in ['forearm_R', 'jaw', 'rack', 'servo_pinion', 'servo_gripper'])}
    nt = [((G['xA']+40, 4, 245), f'jaws {tag} ({g} deg)', Or), ((G['rack_x0']+20, -16, 245), 'rack', R), ((G['xs'], G['ys'], 245), 'pinion', Pu)] if True else None
    render(Gm, f'{OUT}/v2_09_gripper_{tag}.png', view=((0, 0, 1), (1, 0, 0)), edges=True, zoom=2.0, focus=(115, 4, 240), notes=nt)
#tower inside
Tw = {n: HOME[n] for n in HOME if any(n.startswith(k) for k in ['tower_R', 'servo_shoulder', 'disc_top', 'disc_bottom'])}
render(Tw, f'{OUT}/v2_06_tower_inside.png', view=((0.15, -1, 0.3), (0, 0, 1)), edges=True, zoom=1.6, focus=(0, 0, 118), notes=[
    ((0, -20, 125), 'DS3235 (flange clamped)', Bl), ((-13.4, 0, 120), 'wire channel inside', R), ((-17, 0, 140), 'wire window', R),
    ((28, 0, 100), 'chamfer (flare)', Gr), ((46, 17, 93), 'corner bolt M3x16', Pu), ((-13.4, 0, 90), 'exit slot in foot', R)])
#turntable wire path section
S = {n: HOME[n] for n in HOME if any(n.startswith(k) for k in ['top_plate', 'base_servo_mount', 'servo_base', 'swivel', 'disc', 'tower', 'base_skirt', 'electronics_tray', 'servo_shoulder'])}
S['wire_path'] = wire()
render(S, f'{OUT}/v2_08_section_turntable_wires.png', view=((0, -1, 0), (0, 0, 1)), clip=((0, 1, 0), (0, 0, 0)), edges=True, zoom=1.6, focus=(-30, 0, 85), notes=[
    ((-13.4, 2, 115), 'down the tower channel', R), ((-35, 2, 85), 'hidden between the discs', R), ((-64, 2, 70), 'through the arc slot', R),
    ((-72, 0, 76), 'skirt', Gr), ((30, 0, 77), 'swivel plate', Bl), ((15, 0, 50), 'base MG996R', Pu), ((-90, 2, 52), 'into the tray', Or)])
#base skirt + turntable outside view
B = {n: HOME[n] for n in HOME if not any(n.startswith(k) for k in ['upperarm', 'forearm', 'jaw', 'rack', 'servo_pinion', 'servo_elbow', 'servo_gripper', 'axle_6mm_231', 'bearing_626_231'])}
render(B, f'{OUT}/v2_07_base_turntable.png', view=((1, -0.8, 0.55), (0, 0, 1)), edges=True, zoom=2.0, focus=(0, 0, 90), notes=[
    ((70, -30, 79), 'skirt: swivel + wires hidden', Gr), ((40, 0, 100), 'flared foot', Bl), ((46, -17, 93), 'corner bolts', R)])
#print orientation
Pm = load('out/stl_print'); names = sorted(Pm); cols = 6; place = {}; x = y = 0; rowh = 0; lab = []
for i, n in enumerate(names):
    m = Pm[n]; w, d = m.bounds[1]-m.bounds[0], m.bounds[3]-m.bounds[2]
    if i and i % cols == 0: x = 0; y += rowh + 40; rowh = 0
    place[n] = (x + w/2, y + d/2, 0); lab.append(((x + w/2, y + d + 8, 0), n)); x += max(w, 60) + 40; rowh = max(rowh, d)
render(Pm, f'{OUT}/v2_10_print_orientation.png', view=((0.35, -0.6, 1), (0, 1, 0)), explode=place, labels=lab, edges=True, zoom=1.5, size=(1900, 1300))
print('renders done')
