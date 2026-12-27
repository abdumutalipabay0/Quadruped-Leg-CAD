# 3-DOF Quadruped Leg Module

**Level:** Mid-complex

One leg of a robot dog: hip abduction, hip pitch and knee pitch, each a double-supported MG996R joint. Mirror it for the other side and fit four to a body.

![Assembly](images/assembly.png)

## Motion

![Motion](images/motion.gif)

## How it works

The abduction axis runs fore-and-aft and the two pitch axes run side to side, the same arrangement as most research quadrupeds. `ik.py` gives the three joint angles for any foot position, which is all you need to write gaits.

## Exploded view

![Exploded](images/exploded.png)

## Printed parts

| Part | Qty | Print size X x Y x Z (mm) | Approx. PLA (g, each) |
|---|---|---|---|
| [abduction_mount](stl/abduction_mount.stl) | 1 | 48.0 x 48.0 x 64.6 | 8.6 |
| [hip_link](stl/hip_link.stl) | 1 | 50.9 x 45.6 x 99.6 | 8.8 |
| [thigh](stl/thigh.stl) | 1 | 104.1 x 64.3 x 118.2 | 11.3 |
| [shin](stl/shin.stl) | 1 | 89.0 x 58.8 x 106.0 | 19.3 |
| [abduction_rear_cap](stl/abduction_rear_cap.stl) | 3 | 3.0 x 53.0 x 21.8 | 1.9 |

Estimated total: about 54 g. Weights assume roughly 45 % solid; your slicer's figure is the accurate one.

## Other hardware

- 3 x MG996R servos (12 for a full robot)
- 12 x M4 screws
- 3 x M3 x 10 pivot screws
- 6 x M2 x 10 self-tapping screws (rear caps)
- Rubber foot pad or a printed TPU boot
- 6 V supply rated 5 A or more per two legs

## Print settings

0.2 mm layers, 5 walls, 40 % infill, PETG recommended. Print links on their side. Supports needed for brackets.

## Assembly

1. Centre all servos before assembly.
2. Screw the abduction servo into its mount and bolt the mount to your chassis.
3. For each joint: screw the servo to its bracket from behind, push the next link onto the spline, slide in the rear cap, screw it down, then fit the M3 pivot screw. Order: hip link, thigh, shin.
4. Move each joint by hand through its range and check cables do not snag.

## Torque note

With the MG996R the robot may weigh about 1.2 kg at the 240 mm height of `ik.py`, 1.5 kg at 260 mm and 1.7 kg at 270 mm. Then the knee, the hardest working joint, stays at half of its strength in a trot. `load.py` prints the table.

Count with 1.4 to 1.5 kg: twelve MG996R weigh 660 g, four printed legs 216 g, screws about 60 g, and body, battery, converter and boards 450 to 550 g. So walk at 260 mm or higher. For dynamic gaits use higher-torque serial-bus servos.

## Skills shown

Legged-robot joint layout, 3D inverse kinematics, structural design under load

## Files

| Path | Contents |
|---|---|
| `design.py` | Parametric source for all geometry |
| `build.py`, `common/` | Export script and shared helpers |
| `fusion/` | Fusion 360 import script |
| `ik.py` | Inverse kinematics |
| `load.py` | Servo loads over one step, and how heavy the robot may be |
| `step/` | `assembly.step` plus one STEP per unique printed part |
| `stl/` | Print-oriented meshes |
| `drawings/views.svg` | Front, right, top and isometric views with overall size |
| `images/` | Renders |
| `report.json` | Geometry check results |

![Drawing views](drawings/views.svg)

## Rebuild from source

```bash
pip install -r requirements.txt
python build.py
```

This regenerates `step/`, `stl/`, `images/`, `drawings/` and `report.json`. Gear designs can take several minutes.

## Fusion 360

Open `step/assembly.step` with **File > Open > Open from my computer**, then export a `.f3d` if you want a native copy.
Alternatively, add the `fusion/import_to_fusion` folder under **Utilities > Scripts and Add-Ins** and run it; it saves the `.f3d` for you, but the script has not been run yet.
STEP import keeps solids, names and colours, but no timeline, sketches or joints. Native `.f3d` files are not included.

## Status

CAD design only: **not yet printed or physically tested**. In software, each printed part is a single solid with a watertight mesh, and no printed part overlaps another modelled part in the 9 position(s) checked. Fit, strength, friction and wiring still need a real prototype; expect to tune clearances for your printer.
