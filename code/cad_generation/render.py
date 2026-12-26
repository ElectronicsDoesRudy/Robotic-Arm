import glob, os, numpy as np
import pyvista as pv
pv.OFF_SCREEN = True

COL = {
 'wall':'#c8a27a','plate':'#d2ae86','disc':'#b88a5e','tower':'#2f6fb0','upperarm':'#4a9be0','forearm':'#2f6fb0',
 'gear':'#e08a2c','servo':'#2b2b2b','bearing':'#b0b5ba','axle':'#d0d4d8','swivel':'#9aa0a6','base_servo_mount':'#5aa469',
 'electronics_tray':'#5aa469','electronics_lid':'#7fcf8e','corner':'#5aa469','esp32':'#1d3557','pca':'#2a9d8f','buck':'#264653',
 'spacer':'#e08a2c','tpu':'#d62828','jaw':'#e08a2c','rack':'#f4a261','pinion':'#f4a261','skirt':'#5aa469'}
def colour(n):
    for k in sorted(COL, key=len, reverse=True):
        if k in n: return COL[k]
    return '#888888'

def load(dirn, skip=(), only=None):
    ms = {}
    for f in sorted(glob.glob(f'{dirn}/*.stl')):
        n = os.path.basename(f)[:-4]
        if any(s in n for s in skip): continue
        if only and not any(o in n for o in only): continue
        ms[n] = pv.read(f)
    return ms

def render(meshes, path, view='iso', title=None, size=(1400, 1050), opacity=None, clip=None, labels=None,
           zoom=1.0, focus=None, cam=None, explode=None, edges=False, bg='white', notes=None):
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background(bg)
    for n, m in meshes.items():
        if explode and n in explode: m = m.translate(explode[n], inplace=False)
        if clip is not None:
            m = m.clip(normal=clip[0], origin=clip[1], invert=False)
            if m.n_points == 0: continue
        op = opacity.get(n, 1.0) if opacity else 1.0
        p.add_mesh(m, color=colour(n), opacity=op, smooth_shading=False, specular=0.2,
                   show_edges=False, feature_angle=30)
        if edges:
            fe = m.extract_feature_edges(feature_angle=35, boundary_edges=False, non_manifold_edges=False, manifold_edges=False)
            if fe.n_points: p.add_mesh(fe, color='#202020', line_width=1)
    if labels:
        pts = np.array([l[0] for l in labels]); txt = [l[1] for l in labels]
        p.add_point_labels(pts, txt, font_size=20, point_size=10, point_color='#d62828', text_color='black',
                           shape_color='white', shape_opacity=0.85, always_visible=True)
    if cam is not None:
        p.camera_position = cam
    else:
        {'iso': p.view_isometric, 'xz': p.view_xz, 'yz': p.view_yz, 'xy': p.view_xy}[view]() if isinstance(view, str) else None
        if not isinstance(view, str):
            p.view_vector(view[0], viewup=view[1])
    if focus is not None: p.set_focus(focus)
    p.camera.zoom(zoom)
    if title: p.add_text(title, font_size=14, color='black', position='upper_left')
    disp = []
    if notes:
        import vtk
        p.render()
        for xyz, txt, col in notes:
            c = vtk.vtkCoordinate(); c.SetCoordinateSystemToWorld(); c.SetValue(*xyz)
            dx, dy = c.GetComputedDisplayValue(p.renderer)
            disp.append((dx, size[1]-dy, txt, col))
    p.screenshot(path)
    p.close()
    if notes: annotate(path, disp)

HAND = ['#d62828', '#2b9348', '#7b2cbf', '#f77f00', '#1d70b8']
def annotate(path, disp):
    """labels in the style of the hand sketches: coloured text, a line/arrow to the point"""
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(path).convert('RGB'); dr = ImageDraw.Draw(im); W, H = im.size
    try: f = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Oblique.ttf', 26)
    except Exception: f = ImageFont.load_default()
    cx, cy = W/2, H/2; used = []
    for (x, y, txt, col) in disp:
        col = col or HAND[len(used) % len(HAND)]
        vx, vy = x - cx, y - cy; n = max((vx*vx+vy*vy)**0.5, 1)
        tx, ty = x + vx/n*150, y + vy/n*110
        tw, th = dr.textbbox((0, 0), txt, font=f)[2:]
        bx = min(max(tx - (tw if vx < 0 else 0), 8), W - tw - 8); by = min(max(ty - th/2, 8), H - th - 8)
        for (ux, uy, uw, uh) in used:
            if abs(by - uy) < th + 4 and bx < ux + uw and ux < bx + tw: by = uy + th + 6
        used.append((bx, by, tw, th))
        ax, ay = (bx + tw if vx < 0 else bx), by + th/2
        dr.line([(ax, ay), (x, y)], fill=col, width=3)
        import math
        a = math.atan2(y - ay, x - ax)
        for d in (2.6, -2.6):
            dr.line([(x, y), (x - 16*math.cos(a + d/6), y - 16*math.sin(a + d/6))], fill=col, width=3)
        dr.text((bx, by), txt, fill=col, font=f)
    im.save(path)

if __name__ == '__main__':
    os.makedirs('out/renders', exist_ok=True)
    M = load('out/stl_assembly')
    render(M, 'out/renders/check_full.png', view=((1, -1.3, 0.8), (0, 0, 1)), title='full assembly, home pose', edges=True)
