"""Small z-buffer renderer (orthographic, flat shading) for the chassis previews. numpy + PIL only."""
import numpy as np
from PIL import Image, ImageDraw

COLORS = {
    "fin": (0.20, 0.38, 0.72), "base": (0.20, 0.55, 0.85), "middle": (0.25, 0.70, 0.45), "top": (0.95, 0.60, 0.20),
    "pl": (0.78, 0.78, 0.80), "ph": (0.78, 0.78, 0.80), "bottom": (0.88, 0.30, 0.30),
    "wheel": (0.22, 0.22, 0.24), "motor": (0.95, 0.80, 0.15), "perfboard": (0.10, 0.50, 0.25),
    "esp32": (0.12, 0.12, 0.14), "battery": (0.40, 0.40, 0.70),
}


def _color(name):
    for k, c in COLORS.items():
        if name.startswith(k):
            return np.array(c)
    return np.array((0.7, 0.7, 0.7))


def _mesh(m):
    mesh = m.to_mesh()
    return np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts)


def _basis(az, el):
    az, el = np.radians(az), np.radians(el)
    d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])  # towards camera
    r = np.cross([0, 0, 1.0], d)
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    return r, u, d


def render(items, az, el, path, title, width=1300, height=1000, pad=40):
    r, u, d = _basis(az, el)
    light = np.array([0.35, -0.45, 0.85])
    light /= np.linalg.norm(light)
    tris, cols = [], []
    for name, m in items:
        v, f = _mesh(m)
        t = v[f]
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        ln = np.linalg.norm(n, axis=1)
        ln[ln == 0] = 1
        n = n / ln[:, None]
        shade = 0.30 + 0.70 * np.clip(np.abs(n @ light) * 0.6 + np.abs(n @ d) * 0.4, 0, 1)
        base = _color(name)
        tris.append(t)
        cols.append(np.clip(base[None, :] * shade[:, None], 0, 1))
    tris = np.concatenate(tris)
    cols = np.concatenate(cols)
    sx = tris @ r
    sy = tris @ u
    sz = tris @ d
    scale = min((width - 2 * pad) / (sx.max() - sx.min()), (height - 2 * pad - 30) / (sy.max() - sy.min()))
    px = (sx - sx.min()) * scale + (width - (sx.max() - sx.min()) * scale) / 2
    py = (sy.max() - sy) * scale + pad + 30
    img = np.full((height, width, 3), 255, np.uint8)
    zb = np.full((height, width), -1e18)
    for i in range(len(tris)):
        x = px[i]
        y = py[i]
        z = sz[i]
        x0, x1 = int(np.floor(x.min())), int(np.ceil(x.max()))
        y0, y1 = int(np.floor(y.min())), int(np.ceil(y.max()))
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, width - 1), min(y1, height - 1)
        if x1 < x0 or y1 < y0:
            continue
        den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
        if abs(den) < 1e-9:
            continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        a = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / den
        b = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / den
        c = 1 - a - b
        inside = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6)
        if not inside.any():
            continue
        depth = a * z[0] + b * z[1] + c * z[2]
        sub = zb[y0:y1 + 1, x0:x1 + 1]
        upd = inside & (depth > sub)
        sub[upd] = depth[upd]
        img[y0:y1 + 1, x0:x1 + 1][upd] = (cols[i] * 255).astype(np.uint8)
    im = Image.fromarray(img)
    ImageDraw.Draw(im).text((pad, 12), title, fill=(30, 30, 30))
    im.save(path)


def make_views(parts, dummies, prefix):
    printed = list(parts.items())
    comps = list(dummies.items())
    render(printed + comps, 35, 28, prefix + "_assembly_iso.png",
           "Chassis: printed parts + dummy wheels, motors, perfboard, ESP32, battery holder")
    render(printed, 35, 28, prefix + "_printed_only_iso.png", "Chassis: printed parts only")
    render(printed + comps, 90, 0.01, prefix + "_side.png", "Side view (front of robot = left of image)", height=700)
    render(printed + comps, 0, 89.9, prefix + "_top.png", "Top view (front of robot = bottom of image)", height=1000)
    render(printed + comps, 0, 0.01, prefix + "_front.png", "Front view", width=1000, height=800)
    low = [(k, m) for k, m in parts.items() if k in ("finR", "finL", "bottom")] + \
          [(k, m) for k, m in dummies.items() if k.startswith(("motor", "wheel"))]
    render(low, 35, 25, prefix + "_fins_motors.png", "Fins, motors, wheels, bottom plate (board and top plate removed)")
