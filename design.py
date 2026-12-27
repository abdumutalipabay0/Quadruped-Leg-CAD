import math
from common.lib import *
from common.joint import *

K = "MG996R"
D1, D2, D3 = 74.0, 105.0, 110.0      # abduction->hip pitch, hip->knee, knee->foot
META = dict(slug="quadruped-leg", title="3-DOF Quadruped Leg Module", poses=8, show=0.15, view=(-55, 14), frames=16,
    summary="One leg of a robot dog: hip abduction, hip pitch and knee pitch, each a double-supported MG996R joint. Mirror it for the other side and fit four to a body.",
    how="The abduction axis runs fore-and-aft and the two pitch axes run side to side, the same arrangement as most research quadrupeds. `ik.py` gives the three joint angles for any foot position, which is all you need to write gaits.",
    hardware=["3 x MG996R servos (12 for a full robot)", "12 x M4 screws", "3 x M3 x 10 pivot screws", "6 x M2 x 10 self-tapping screws (rear caps)", "Rubber foot pad or a printed TPU boot", "6 V supply rated 5 A or more per two legs"],
    printing="0.2 mm layers, 5 walls, 40 % infill, PETG recommended. Print links on their side. Supports needed for brackets.",
    assembly=["Centre all servos before assembly.", "Screw the abduction servo into its mount and bolt the mount to your chassis.", "For each joint: screw the servo to its bracket from behind, push the next link onto the spline, slide in the rear cap, screw it down, then fit the M3 pivot screw. Order: hip link, thigh, shin.", "Move each joint by hand through its range and check cables do not snag."],
    skills="Legged-robot joint layout, 3D inverse kinematics, structural design under load",
    extra="## Torque note\n\nWith the MG996R the robot may weigh about 1.2 kg at the 240 mm height of `ik.py`, 1.5 kg at 260 mm and 1.7 kg at 270 mm. Then the knee, the hardest working joint, stays at half of its strength in a trot. `load.py` prints the table.\n\nCount with 1.4 to 1.5 kg: twelve MG996R weigh 660 g, four printed legs 216 g, screws about 60 g, and body, battery, converter and boards 450 to 550 g. So walk at 260 mm or higher. For dynamic gaits use higher-torque serial-bus servos.\n")

FLIP = loc(axis=(1, 0, 0), ang=180)
ABD = loc(ang=90)          # first joint axis turned to point fore-aft

def mount():
    d = dims(K)
    w = holder(K).translate((0, dy(K), 0))
    zb = d["z_bridge"]
    plate = box(-24, 24, -24, 24, zb - 9, zb - 4.5)
    for x in (-18, 18):
        for y in (-18, 18):
            plate = plate.cut(cyl((x, y, zb - 10), 2.2, 7))
    return w.union(plate)

def shin():
    d = dims(K)
    w = d["W"] / 2 + 1
    s = driven(K).translate((0, dy(K), 0))
    s = s.union(box(-w, w, -8, 8, d["rb"] + 2.5, D3 - 30))
    taper = cq.Workplane("XZ", origin=(0, 8, 0)).polyline([(-w, D3 - 31), (w, D3 - 31), (6, D3 - 6), (-6, D3 - 6)]).close().extrude(16)
    return s.union(taper).union(cyl((0, -8, D3 - 8), 8, 16, (0, 1, 0)))

def angles(t):
    s = math.sin(2 * math.pi * t); c = math.cos(2 * math.pi * t)
    return (15 * s, 28 + 20 * c, -62 - 22 * s)

def design(t):
    q = angles(t)
    H, D = kinematic_chain([(D1, -90), (D2, 0), (0, 0)], q)
    F = FLIP * ABD
    parts = [Part("abduction_mount", place(mount(), F * H[0]), "a"),
             Part("hip_link", place(module(K, K, D1, -90), F * D[0]), "c"),
             Part("thigh", place(module(K, K, D2), F * D[1]), "b"),
             Part("shin", place(shin(), F * D[2]), "f")]
    for n, h in zip(("abduction_rear_cap", "hip_rear_cap", "knee_rear_cap"), H):
        parts.append(Part(n, place(cap_part(K), F * h), "e", print_rot=(90, 0, 0)))
    for n, h in zip(("abduction_servo", "hip_servo", "knee_servo"), H):
        parts.append(Part(n, place(servo_part(K), F * h), "motor", False))
    return parts
