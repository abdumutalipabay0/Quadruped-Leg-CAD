"""Small software renderer (z-buffer + outlines) so images build on any machine."""
import math
import numpy as np
from PIL import Image

def mesh(shape, tol=0.08):
    vs, ts = shape.tessellate(tol, 0.25)
    return np.array([[v.x, v.y, v.z] for v in vs], float), np.array(ts, int)

def _basis(az, el):
    a, e = math.radians(az), math.radians(el)
    fwd = -np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.cross(fwd, [0, 0, 1.0])
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0, 0])
    right /= np.linalg.norm(right)
    return right, np.cross(right, fwd), fwd

def render(items, az=-55, el=28, size=(900, 700), bounds=None, ss=2):
    """items: list of (vertices, triangles, rgb)."""
    R, U, F = _basis(az, el)
    M = np.stack([R, U, F])
    proj = [(v @ M.T, t, c) for v, t, c in items]
    if bounds is None:
        allp = np.concatenate([p for p, _, _ in proj])
        bounds = allp.min(0), allp.max(0)
    lo, hi = bounds
    W, H = size[0] * ss, size[1] * ss
    sc = 0.9 * min(W / max(hi[0] - lo[0], 1e-6), H / max(hi[1] - lo[1], 1e-6))
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    z = np.full((H, W), np.inf)
    img = np.full((H, W, 3), 255.0)
    ids = np.zeros((H, W), int)
    nrm = np.zeros((H, W, 3))
    light = np.array([-0.35, 0.55, -0.75]); light /= np.linalg.norm(light)
    for k, (p, tris, col) in enumerate(proj, 1):
        x = (p[:, 0] - cx) * sc + W / 2
        y = H / 2 - (p[:, 1] - cy) * sc
        for t in tris:
            a, b, c = p[t]
            n = np.cross(b - a, c - a); ln = np.linalg.norm(n)
            if ln < 1e-12:
                continue
            n /= ln
            if n[2] > 0:
                n = -n
            xs, ys, zs = x[t], y[t], p[t, 2]
            x0, x1 = max(int(xs.min()), 0), min(int(xs.max()) + 2, W)
            y0, y1 = max(int(ys.min()), 0), min(int(ys.max()) + 2, H)
            if x0 >= x1 or y0 >= y1:
                continue
            den = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(den) < 1e-9:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
            w0 = ((ys[1] - ys[2]) * (gx - xs[2]) + (xs[2] - xs[1]) * (gy - ys[2])) / den
            w1 = ((ys[2] - ys[0]) * (gx - xs[2]) + (xs[0] - xs[2]) * (gy - ys[2])) / den
            w2 = 1 - w0 - w1
            zz = w0 * zs[0] + w1 * zs[1] + w2 * zs[2]
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6) & (zz < z[y0:y1, x0:x1])
            if not m.any():
                continue
            shade = 0.45 + 0.55 * max(0.0, float(n @ light))
            z[y0:y1, x0:x1][m] = zz[m]
            img[y0:y1, x0:x1][m] = np.array(col) * shade + 14
            ids[y0:y1, x0:x1][m] = k
            nrm[y0:y1, x0:x1][m] = n
    edge = np.zeros((H, W), bool)
    zf = np.where(np.isfinite(z), z, 1e9)
    for ax in (0, 1):
        di = np.diff(ids, axis=ax) != 0
        dn = np.linalg.norm(np.diff(nrm, axis=ax), axis=2) > 0.45
        dz = np.abs(np.diff(zf, n=2, axis=ax)) > 6 / sc + 0.8
        e = di | dn
        if ax == 0:
            edge[:-1] |= e; edge[1:-1] |= dz
        else:
            edge[:, :-1] |= e; edge[:, 1:-1] |= dz
    img[edge] = (38, 42, 50)
    return Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).resize(size, Image.LANCZOS)

def projected_bounds(items, az, el):
    R, U, F = _basis(az, el)
    M = np.stack([R, U, F])
    p = np.concatenate([v @ M.T for v, _, _ in items])
    return p.min(0), p.max(0)
