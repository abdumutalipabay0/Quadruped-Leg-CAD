"""Shared CadQuery helpers. All dimensions are millimetres."""
import math
from dataclasses import dataclass
import cadquery as cq

V = cq.Vector
PALETTE = {"a": (76, 130, 191), "b": (230, 138, 60), "c": (92, 164, 110), "d": (193, 85, 92),
           "e": (139, 112, 176), "f": (214, 188, 80), "hw": (150, 153, 158), "motor": (70, 74, 82),
           "g": (90, 170, 180)}

@dataclass
class Part:
    name: str
    shape: cq.Shape            # positioned in assembly coordinates
    color: str = "a"
    printed: bool = True
    print_rot: tuple = (0, 0, 0)   # degrees about X, Y, Z to reach print orientation

def S(wp):
    """Workplane -> single Shape."""
    vals = wp.vals() if isinstance(wp, cq.Workplane) else [wp]
    return vals[0] if len(vals) == 1 else cq.Compound.makeCompound(vals)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(p, r, h, axis=(0, 0, 1)):
    return cq.Workplane().add(cq.Solid.makeCylinder(r, h, V(*p), V(*axis)))

def prism(pts, z0, h):
    return cq.Workplane(origin=(0, 0, z0)).polyline([tuple(p) for p in pts]).close().extrude(h)

def rotz(wp, deg, c=(0, 0)):
    return wp.rotate((c[0], c[1], 0), (c[0], c[1], 1), deg)

def roty(wp, deg, c=(0, 0, 0)):
    return wp.rotate(c, (c[0], c[1] + 1, c[2]), deg)

def rotx(wp, deg, c=(0, 0, 0)):
    return wp.rotate(c, (c[0] + 1, c[1], c[2]), deg)

def pol(r, deg):
    return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))

def add(p, q):
    return (p[0] + q[0], p[1] + q[1])

def circle_x(p0, r0, p1, r1, side=1):
    """Intersection of two circles; side=+1 is left of p0->p1."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    d = math.hypot(dx, dy)
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h2 = r0 * r0 - a * a
    if h2 < -1e-6:
        raise ValueError("linkage cannot close")
    h = math.sqrt(max(h2, 0))
    mx, my = p0[0] + a * dx / d, p0[1] + a * dy / d
    return (mx - side * h * dy / d, my + side * h * dx / d)

def bar(p0, p1, z0, h, w=8, hole=3.4):
    """Flat link with rounded ends and a pivot hole at each end."""
    d = math.dist(p0, p1)
    ang = math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    body = box(0, d, -w / 2, w / 2, z0, z0 + h).union(cyl((0, 0, z0), w / 2, h)).union(cyl((d, 0, z0), w / 2, h))
    if hole:
        body = body.cut(cyl((0, 0, z0), hole / 2, h)).cut(cyl((d, 0, z0), hole / 2, h))
    return body.rotate((0, 0, 0), (0, 0, 1), ang).translate((p0[0], p0[1], 0))

def pin(p, z0, z1, d=3.0, head=5.5, head_h=1.6, name="pin"):
    """Off-the-shelf pivot (M3 screw / dowel) with a head at each end."""
    body = cyl((p[0], p[1], z0 - head_h), d / 2, z1 - z0 + 2 * head_h)
    body = body.union(cyl((p[0], p[1], z0 - head_h), head / 2, head_h - 0.05))
    body = body.union(cyl((p[0], p[1], z1 + 0.05), head / 2, head_h - 0.05))
    return Part(name, S(body), "hw", printed=False)

def involute_gear(m, z, pa=20.0, backlash=0.15, n=4):
    """Outline of an external spur gear, one tooth centred on +X."""
    rp = m * z / 2
    rb = rp * math.cos(math.radians(pa))
    ra, rf = rp + m, rp - 1.2 * m
    inv = lambda a: math.tan(a) - a
    half = (math.pi * m / 2 - backlash) / (2 * rp) + inv(math.radians(pa))
    r0 = max(rb, rf)
    flank = []
    for i in range(n + 1):
        r = r0 + (ra - r0) * i / n
        flank.append((r, half - inv(math.acos(min(1, rb / r)))))
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        side = [(rf, -flank[0][1])] + [(r, -t) for r, t in flank]
        side += [(r, t) for r, t in reversed(flank)] + [(rf, flank[0][1])]
        for r, t in side:
            pts.append((r * math.cos(c + t), r * math.sin(c + t)))
        for j in (1, 2):   # root arc to the next tooth
            a = c + flank[0][1] + (2 * math.pi / z - 2 * flank[0][1]) * j / 3
            pts.append((rf * math.cos(a), rf * math.sin(a)))
    return pts

# ---------------------------------------------------------------- servos
SERVOS = {
    # L, W, H body; flange length/thickness/height; shaft offset from body end; boss above body
    "SG90":   dict(L=22.8, W=12.2, H=22.7, FL=32.4, FT=2.5, FZ=15.9, off=6.0, boss=4.0, br=5.9, sh=3.0, sr=2.4),
    "MG996R": dict(L=40.6, W=19.8, H=38.0, FL=54.5, FT=2.8, FZ=27.0, off=10.0, boss=1.8, br=7.0, sh=4.0, sr=3.0),
}

def servo(kind):
    """Reference servo. Shaft axis = +Z through the origin, body top at z=0, body extends to -X."""
    s = SERVOS[kind]
    x0, x1 = -(s["L"] - s["off"]), s["off"]
    body = box(x0, x1, -s["W"] / 2, s["W"] / 2, -s["H"], 0)
    ext = (s["FL"] - s["L"]) / 2
    fz = -s["H"] + s["FZ"]
    body = body.union(box(x0 - ext, x1 + ext, -s["W"] / 2, s["W"] / 2, fz, fz + s["FT"]))
    br = min(s["br"], s["W"] / 2 - 0.1)
    body = body.union(cyl((0, 0, 0), br, s["boss"])).union(cyl((0, 0, s["boss"]), s["sr"], s["sh"]))
    return body
