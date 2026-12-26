"""Double-supported servo joint.

Canonical frame: joint axis = +Y through the origin, servo body long axis towards -Z.
holder() is fixed to the servo case, driven() is fixed to the spline and extends towards +Z.
"""
from common.lib import *

def dims(kind):
    s = SERVOS[kind]
    L, W, H, off = s["L"], s["W"], s["H"], s["off"]
    ext = (s["FL"] - L) / 2
    y_f = -H + s["FZ"] + s["FT"]                          # front face of the servo flange
    hx = W / 2 + 4
    top = off + (7.0 if W > 15 else 5.0)                  # top of the front plate
    d = dict(s, hx=hx, y_f=y_f, top=top, y_pl=(y_f, y_f + 3),
             y_back=(-H - 3.3, -H - 0.3), y_drive=(s["boss"] + 0.3, s["boss"] + 3.5),
             y_pivot=(-H - 7.6, -H - 4.0),
             z_bridge=-(L - off) - ext - 1.0,               # top of the holder bridge
             rb=round(math.hypot(top, hx) + 2, 1),         # radius of the driven bridge
             hole_dz=L / 2 + (4.4 if W > 15 else 2.4))     # flange screw spacing / 2
    d["reach"] = -d["z_bridge"] + 5                         # holder extends this far below the axis
    return d

def orient(w):
    return rotz(roty(w, -90), -90)

def servo_at_joint(kind):
    return orient(servo(kind))

def holder(kind):
    """Front half of the fixed side. The servo goes in from behind, then rear_cap() closes it."""
    d = dims(kind)
    hx, zb = d["hx"], d["z_bridge"]
    front = box(-hx, hx, d["y_pl"][0], d["y_pl"][1], zb - 5, d["top"])
    front = front.cut(box(-d["W"] / 2 - 0.25, d["W"] / 2 + 0.25, d["y_f"] - 8, d["y_pl"][1] + 1,
                          -(d["L"] - d["off"]) - 0.2, d["off"] + 0.2))
    zc = -(d["L"] / 2 - d["off"])
    for dz in (-d["hole_dz"], d["hole_dz"]):
        for x in ((0,) if d["W"] < 15 else (-5, 5)):
            front = front.cut(cyl((x, d["y_pl"][0] - 0.1, zc + dz), 1.0 if d["W"] < 15 else 1.8, 4, (0, 1, 0)))
    bridge = box(-hx + 3, hx - 3, d["y_back"][1], d["y_pl"][1], zb - 5, zb)
    out = front.union(bridge)
    for x in (-4, 4):
        out = out.cut(cyl((x, d["y_back"][1], zb - 2.5), 0.85, 9, (0, 1, 0)))
    return out

def rear_cap(kind):
    """Screw-on rear plate that carries the M3 pivot screw opposite the spline."""
    d = dims(kind)
    hx, zb = d["hx"], d["z_bridge"]
    cap = box(-hx + 3, hx - 3, d["y_back"][0], d["y_back"][1], zb - 4.4, d["off"])
    cap = cap.cut(cyl((0, d["y_back"][0] - 1, 0), 1.3, 6, (0, 1, 0)))
    for x in (-4, 4):
        cap = cap.cut(cyl((x, d["y_back"][0] - 1, zb - 2.5), 1.1, 6, (0, 1, 0)))
    return cap

def driven(kind):
    d = dims(kind)
    w = d["W"] / 2 + 1
    rb = d["rb"]
    a = box(-w, w, d["y_drive"][0], d["y_drive"][1], -w, rb + 3)
    a = a.cut(cyl((0, d["y_drive"][0] - 1, 0), d["sr"] + 0.05, d["boss"] + d["sh"] - d["y_drive"][0] + 1.2, (0, 1, 0)))
    a = a.cut(cyl((0, d["y_drive"][0] - 1, 0), 1.15, 12, (0, 1, 0)))
    b = box(-w, w, d["y_pivot"][0], d["y_pivot"][1], -w, rb + 3)
    b = b.cut(cyl((0, d["y_pivot"][0] - 1, 0), 1.6, 8, (0, 1, 0)))
    bridge = box(-w, w, d["y_pivot"][0], d["y_drive"][1], rb, rb + 3)
    return a.union(b).union(bridge)

def column(k0, k1, D, wall=3.0):
    """Connector from the driven bridge of joint k0 to the holder bridge of joint k1, D above it."""
    a, b = dims(k0), dims(k1)
    z0, z1 = a["rb"] + 2.5, D + b["z_bridge"] - 4.5
    hx = min(a["W"] / 2 + 1, b["hx"] - 3)
    y0 = max(a["y_pivot"][0], b["y_back"][0])
    y1 = min(a["y_drive"][1], b["y_pl"][1])
    c = box(-hx, hx, y0, y1, z0, z1)
    if z1 - z0 > 4 * wall and y1 - y0 > 3 * wall:
        c = c.cut(box(-hx - 1, hx + 1, y0 + wall, y1 - wall, z0 + wall, z1 - wall))
    return c


def dy(kind):
    """Shift along the joint axis that centres the servo on the robot's spine."""
    return SERVOS[kind]["H"] / 2

def loc(t=(0, 0, 0), axis=(0, 0, 1), ang=0):
    return cq.Location(V(*t), V(*axis), ang)

def module(k0, k1, D, twist=0):
    """One rigid link: driven bracket of joint k0 + column + holder of joint k1 (D above, turned by twist)."""
    a, b = dims(k0), dims(k1)
    drv = driven(k0).translate((0, dy(k0), 0))
    hold = rotz(holder(k1).translate((0, dy(k1), 0)), twist).translate((0, 0, D))
    hx = min(a["W"] / 2 + 1, b["hx"] - 3)
    hy = min(hx, abs(b["y_pl"][1] + dy(k1))) if twist else min(hx, a["y_drive"][1] + dy(k0), b["y_pl"][1] + dy(k1))
    z0, z1 = a["rb"] + 2.5, D + b["z_bridge"] - 4.5
    c = box(-hx, hx, -hy, hy, z0, z1)
    if z1 - z0 > 14 and hy > 6:
        c = c.cut(box(-hx - 1, hx + 1, -hy + 3, hy - 3, z0 + 3, z1 - 3))
    return drv.union(c).union(hold)

def servo_part(kind):
    return servo_at_joint(kind).translate((0, dy(kind), 0))

def kinematic_chain(joints, angles):
    """joints: [(D to next joint, twist to next joint)], angles in degrees.
    Returns (holder frames, driven frames) as cq.Locations."""
    J, holders, drivens = loc(), [], []
    for (D, twist), th in zip(joints, angles):
        holders.append(J)
        R = J * loc(axis=(0, 1, 0), ang=th)
        drivens.append(R)
        J = R * loc((0, 0, D)) * loc(ang=twist)
    return holders, drivens

def place(wp, location):
    return S(wp).moved(location)

def cap_part(kind):
    return rear_cap(kind).translate((0, dy(kind), 0))
