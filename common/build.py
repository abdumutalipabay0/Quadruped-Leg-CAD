"""Export STEP / STL / drawings / renders and check a design for overlapping parts."""
import itertools, json, math, os, shutil
import cadquery as cq
import numpy as np
import trimesh
from common.lib import PALETTE, Part
from common.render import mesh, render, projected_bounds

DENSITY, FILL = 1.24, 0.45   # PLA g/cm3 and a rough solid fraction for walls + infill

def overlaps(parts, limit=0.5):
    bad = []
    boxes = [p.shape.BoundingBox() for p in parts]
    for (i, a), (j, b) in itertools.combinations(enumerate(parts), 2):
        if not (a.printed or b.printed):
            continue
        A, B = boxes[i], boxes[j]
        if A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin:
            continue
        v = sum(s.Volume() for s in a.shape.intersect(b.shape).Solids())
        if v > limit:
            bad.append((a.name, b.name, round(v, 1)))
    return bad

def print_pose(p):
    s = p.shape
    for ang, ax in zip(p.print_rot, ((1, 0, 0), (0, 1, 0), (0, 0, 1))):
        if ang:
            s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(*ax), ang)
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))

def items_of(parts, offset=None):
    out = []
    for i, p in enumerate(parts):
        s = p.shape if offset is None else p.shape.translate(offset[i])
        v, t = mesh(s)
        out.append((v, t, PALETTE[p.color]))
    return out

def explode_offsets(parts, k=0.7):
    bbs = [p.shape.BoundingBox() for p in parts]
    c = np.mean([[b.center.x, b.center.y, b.center.z] for b in bbs], axis=0)
    zr = max(b.zmax for b in bbs) - min(b.zmin for b in bbs)
    order = np.argsort([b.center.z for b in bbs])
    rank = {int(i): r for r, i in enumerate(order)}
    step = max(zr, 30) * k / max(len(parts) - 1, 1) * 1.6
    out = []
    for i, b in enumerate(bbs):
        d = np.array([b.center.x, b.center.y, 0]) - [c[0], c[1], 0]
        out.append(cq.Vector(float(d[0] * 0.35), float(d[1] * 0.35), float(rank[i] * step)))
    return out

def drawing(parts, path, title):
    """Third-angle style sheet: front, top, right and isometric hidden-line views."""
    asm = cq.Compound.makeCompound([p.shape for p in parts])
    bb = asm.BoundingBox()
    views = [("Front", (0, -1, 0), 0, 0), ("Right", (1, 0, 0), 1, 0), ("Top", (0, 0, 1), 0, 1), ("Isometric", (1, -1, 0.8), 1, 1)]
    cw, ch = 520, 400
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{cw*2}" height="{ch*2+50}" viewBox="0 0 {cw*2} {ch*2+50}">',
           f'<rect width="100%" height="100%" fill="white"/>']
    for name, d, col, row in views:
        svg = cq.exporters.getSVG(asm, {"width": cw - 20, "height": ch - 40, "projectionDir": d, "showAxes": False,
                                        "showHidden": False, "marginLeft": 20, "marginTop": 20, "strokeWidth": -1.0})
        svg = svg[svg.index("<svg"):]
        out.append(f'<g transform="translate({col*cw+10},{row*ch+10})">{svg}<text x="10" y="{ch-20}" font-family="sans-serif" font-size="15">{name}</text></g>')
    out.append(f'<text x="20" y="{ch*2+32}" font-family="sans-serif" font-size="17">{title} | overall X {bb.xlen:.1f} x Y {bb.ylen:.1f} x Z {bb.zlen:.1f} mm</text></svg>')
    open(path, "w").write("\n".join(out))

def build(meta, fn, folder):
    """meta: dict from the design module; fn(t) -> list[Part] with t in [0, 1)."""
    for d in ("step", "stl", "images", "drawings"):
        shutil.rmtree(os.path.join(folder, d), ignore_errors=True)
        os.makedirs(os.path.join(folder, d))
    t0 = meta.get("show", 0.0)
    parts = fn(t0)
    report = {"parts": [], "problems": [], "poses_checked": 0}
    seen = {}
    for p in parts:
        nsol = len(p.shape.Solids())
        if p.printed and (nsol != 1 or not p.shape.isValid()):
            report["problems"].append(f"{p.name}: solids={nsol} valid={p.shape.isValid()}")
        if not p.printed:
            continue
        key = (round(p.shape.Volume()), len(p.shape.Faces()))
        if key in seen:
            seen[key]["qty"] += 1
            continue
        s = print_pose(p)
        stl = os.path.join(folder, "stl", p.name + ".stl")
        cq.exporters.export(s, stl, tolerance=0.03, angularTolerance=0.15)
        cq.exporters.export(s, os.path.join(folder, "step", p.name + ".step"))
        m = trimesh.load(stl)
        if not m.is_watertight:
            report["problems"].append(f"{p.name}: STL not watertight")
        bb = s.BoundingBox()
        seen[key] = dict(name=p.name, qty=1, size=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                         grams=round(s.Volume() / 1000 * DENSITY * FILL, 1))
    report["parts"] = list(seen.values())
    assy = cq.Assembly(name=meta["slug"])
    for p in parts:
        r, g, b = PALETTE[p.color]
        assy.add(cq.Workplane().add(p.shape), name=p.name, color=cq.Color(r / 255, g / 255, b / 255))
    assy.export(os.path.join(folder, "step", "assembly.step"))

    poses = [i / meta.get("poses", 1) for i in range(meta.get("poses", 1))]
    for t in sorted(set(poses + [t0])):
        for a, b, v in overlaps(fn(t)):
            report["problems"].append(f"t={t:.3f}: {a} overlaps {b} by {v} mm3")
        report["poses_checked"] += 1

    az, el = meta.get("view", (-55, 28))
    render(items_of(parts), az, el).save(os.path.join(folder, "images", "assembly.png"))
    if len(parts) > 1:
        render(items_of(parts, explode_offsets(parts)), az, el, size=(900, 900)).save(os.path.join(folder, "images", "exploded.png"))
    if meta.get("poses", 1) > 1:
        nf = meta.get("frames", 16)
        frames = [items_of(fn(i / nf)) for i in range(nf)]
        bs = [projected_bounds(f, az, el) for f in frames]
        bounds = (np.min([b[0] for b in bs], axis=0), np.max([b[1] for b in bs], axis=0))
        ims = [render(f, az, el, size=(600, 460), bounds=bounds).convert("P", palette=1, colors=64) for f in frames]
        ims[0].save(os.path.join(folder, "images", "motion.gif"), save_all=True, append_images=ims[1:], duration=90, loop=0)
    drawing(parts, os.path.join(folder, "drawings", "views.svg"), meta["title"])
    json.dump(report, open(os.path.join(folder, "report.json"), "w"), indent=1)
    return report
