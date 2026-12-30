"""SO-101 forearm with an added roll joint (parametric mockup, build123d, mm).

Works in the coordinate frame of STEP/SO101/Under_arm_SO101.step:
  +X towards the elbow, Z parallel to the elbow and wrist-flex axes, +Y down (arm level).
The elbow fork and the wrist-servo tongue are cut from the stock part, so both
interfaces (and the elbow-to-wrist vector) are unchanged by construction.

    uv run --with build123d --with trimesh python forearm_roll.py
"""
from math import cos, radians, sin
from pathlib import Path

import trimesh
from build123d import *

HERE = Path(__file__).resolve().parent
STEP = HERE.parents[1] / "STEP"

# --- fixed by the stock arm -------------------------------------------------
ELBOW = (64.85, -32.0)       # X, Y of elbow axis
WRIST = (-70.05, -37.2)      # X, Y of wrist-flex axis
AY, AZ = -37.2, 0.1          # roll axis: passes through the wrist centre, parallel to X
SLEEVE_END = -25.85          # the stock wrist motor holder ends here

# --- STS3215 in its own STEP frame (output axis at x=12.5, y=0) ---------------
HORN_F, HORN_R = 18.7, -17.7   # horn / idler outer faces
CASE = 15.9                    # case half height
CASE_LONG, CASE_SHORT, CASE_W = 35.2, 10.2, 12.4   # case extents from the output axis
SCREW_XY = 4.95                # horn screw pattern (+-, +-)

# --- design parameters --------------------------------------------------------
X_HORN = -23.5                 # horn face; sets the position of the servo on the forearm
BR_IN, BR_OUT = 17.3, 22.6     # bridge inner / outer radius (case corner sits at 16.1)
BR_HALF = 35.0                 # bridge half angle, deg
REAR_T = 6.0                   # idler plate thickness
SEAT_T = 3.5                   # material under horn screw heads (same as stock)
WALL = 3.5                     # cradle side wall
CLR = 0.15                     # servo pocket clearance per side
U_WALL = 13.0                  # cradle side walls start this far off the axis -> joint range
U_LIP = 23.4                   # end walls start here, just outside the bridge sweep
WEB_X = 20.2                   # elbow-side web starts here

X_IDLER = X_HORN + (HORN_F - HORN_R)
X_CASE_F = X_HORN + (HORN_F - CASE)
X_CASE_R = X_HORN + (HORN_F + CASE)
X_REAR = X_IDLER + REAR_T
SERVO_X = X_HORN + HORN_F


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cylx(x0, x1, r, dy=0.0, dz=0.0):
    """Cylinder parallel to the roll axis; dy, dz are offsets from it."""
    return Pos((x0 + x1) / 2, AY + dy, AZ + dz) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def prism_x(pts, x0, x1):
    """Extrude a (dy, dz) polygon, relative to the roll axis, from x0 to x1."""
    face = make_face(Polyline(*[(x0, AY + a, AZ + b) for a, b in pts], close=True))
    return extrude(face, amount=x1 - x0, dir=(1, 0, 0))


def wedge(half, x0, x1, r=60):
    n = 8
    a = [radians(-half + 2 * half * i / n) for i in range(n + 1)]
    return prism_x([(0, 0)] + [(r * sin(t), r * cos(t)) for t in a], x0, x1)


def prism_y(pts, y0, y1):
    face = make_face(Polyline(*[(x, y0, z) for x, z in pts], close=True))
    return extrude(face, amount=y1 - y0, dir=(0, 1, 0))


def prism_z(pts, z0, z1):
    face = make_face(Polyline(*[(x, y, z0) for x, y in pts], close=True))
    return extrude(face, amount=z1 - z0, dir=(0, 0, 1))


def soften(part, edges, *radii):
    """Fillet with the first radius the kernel accepts."""
    for r in radii:
        try:
            out = fillet(edges, r)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass
    print("  note: fillet skipped", radii)
    return part


def write_stl(part, path):
    """Export, then merge the stock cable clip's sliver edges so the mesh is watertight."""
    export_stl(part, str(path), tolerance=0.02, angular_tolerance=0.15)
    m = trimesh.load(path)
    m.merge_vertices(digits_vertex=3)
    m.update_faces(m.nondegenerate_faces() & m.unique_faces())
    m.remove_unreferenced_vertices()
    assert m.is_watertight and abs(m.volume / part.volume - 1) < 0.01, path
    m.export(path)


stock = import_step(STEP / "SO101/Under_arm_SO101.step").solids()[0]
holder = import_step(STEP / "SO101/Motor_holder_SO101_Wrist.step").solids()[0]
servo0 = import_step(STEP / "SO100/STS3215_03a.step").solids()[0]

# output (servo z) points at the wrist, long side of the case hangs towards -Z
roll_servo = Plane(origin=(SERVO_X, AY, AZ - 12.5), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)).location * servo0
wrist_servo = Pos(-57.55, AY, -0.5) * Rot(0, 0, 180) * servo0


def wrist_side():
    """Rotating part: stock wrist tongue + horn plate + bridge + idler plate."""
    tongue = stock & box(-60, SLEEVE_END, -60, 0, -40, 40)
    # fill between the tongue's two rails, inside the stock sleeve
    plate = cylx(-30, X_HORN, 12.2) + box(-30, SLEEVE_END, -43.9, -20.1, -12, 12)
    flange = cylx(SLEEVE_END, X_HORN, BR_OUT - 0.4)
    # upper half thickened up to the servo case, leaving a pocket round the horn
    thick_f = (cylx(X_HORN, X_CASE_F - 0.6, BR_OUT - 0.4) & wedge(BR_HALF + 15, X_HORN - 1, 0)) - cylx(X_HORN, 0, 10.4)
    bridge = (cylx(SLEEVE_END, X_REAR, BR_OUT) - cylx(-40, 40, BR_IN)) & wedge(BR_HALF, -40, 40)
    fan = cylx(X_IDLER, X_REAR, BR_OUT) & wedge(BR_HALF, -40, 40)
    # tangential webs from the idler disc out to the bridge
    w = BR_OUT * sin(radians(BR_HALF)) * 0.98
    fan += prism_x([(-10.2, 0), (10.2, 0), (w, BR_IN), (-w, BR_IN)], X_IDLER, X_REAR)
    rear = cylx(X_IDLER, X_REAR, 10.4) + fan
    thick_r = (cylx(X_IDLER - 1.3, X_IDLER, BR_OUT) & wedge(BR_HALF, -40, 40)) - cylx(-40, 40, 10.4)
    p = tongue + plate + flange + thick_f + bridge + rear + thick_r

    for a in (-1, 1):
        for b in (-1, 1):
            dy, dz = a * SCREW_XY, b * SCREW_XY
            p -= cylx(-50, 40, 1.6, dy, dz)
            p -= cylx(-38, X_HORN - SEAT_T, 2.8, dy, dz)
            p -= cylx(X_IDLER + SEAT_T, 40, 2.8, dy, dz)
    # driver holes for the two centre screws, and slots so their heads can slide in
    p -= cylx(-50, 40, 1.6)
    p -= cylx(X_HORN - 1.8, X_HORN + 1, 3.4) + box(X_HORN - 1.8, X_HORN + 1, AY - 3.4, AY + 3.4, -60, AZ)
    p -= cylx(X_IDLER - 1, X_IDLER + 0.9, 3.4) + box(X_IDLER - 1, X_IDLER + 0.9, AY - 3.4, AY + 3.4, -60, AZ)
    return p.solids().sort_by(Solid.volume)[-1]


def elbow_side():
    """Fixed part: stock elbow fork + web + off-centre servo cradle."""
    half = CASE_W + CLR
    out_y0, out_y1 = AY - half - WALL, AY + half + WALL
    z_out = AZ - (CASE_LONG + CLR) - 3.0
    x_front = X_CASE_F - CLR - 3.2

    fork = stock & box(30, 90, -60, 0, -40, 40)
    side = prism_y([(x_front, z_out), (17, z_out), (31, -29.8), (36.5, -29.8), (36.5, 29.8), (27, 29.8),
                    (WEB_X, 23), (WEB_X, AZ - U_WALL), (x_front, AZ - U_WALL)], out_y0, -20.4)
    plan = prism_z([(x_front - 1, out_y0), (WEB_X, out_y0), (34, -43.6), (37, -43.6), (37, -20.4), (30, -20.4),
                    (WEB_X, out_y1), (x_front - 1, out_y1)], -60, 60)
    body = side & plan
    # above the cradle the web narrows to the stock fork width
    body -= extrude(make_face(Polyline(*[(WEB_X - 1, y, z) for y, z in
            [(-70, -12), (-53.5, -12), (-43.6, -2), (-43.6, 60), (-70, 60)]], close=True)), amount=30, dir=(1, 0, 0))
    body = soften(body, body.edges().filter_by(Axis.X).group_by(Axis.Z)[0], 4, 3, 2)
    body = soften(body, body.edges().filter_by(Axis.X).group_by(Axis.Z)[-1], 5, 4, 3)

    throat = prism_y([(29.5, -9), (36.5, -14.7), (70, -14.7), (70, 14.7), (36.5, 14.7), (29.5, 9)], -70, 0)
    throat = soften(throat, throat.edges().filter_by(Axis.Y).group_by(Axis.X)[0], 7, 5, 3)
    p = body - throat
    p += fork

    # servo pocket, loaded along Z from the open side
    p -= box(X_CASE_F - CLR, X_CASE_R + CLR, AY - half, AY + half, AZ - CASE_LONG - CLR, 60)
    # relief for the raised covers on both ends of the case
    p -= box(X_CASE_F - 1.4, X_CASE_F + 1, AY - 7.4, AY + 7.4, AZ - CASE_LONG - CLR, 60)
    p -= box(X_CASE_R - 1, X_CASE_R + 2.1, AY - 9.6, AY + 9.6, AZ - CASE_LONG - CLR, 60)
    # end walls only outside the swept radius of the rotating part
    p -= box(-60, X_CASE_F, -80, 20, AZ - U_LIP, 60)
    # room for the bus connectors behind the servo, with a cable exit on top (-Y)
    p -= box(X_CASE_R - 1, WEB_X, AY - half, AY + half, AZ - U_LIP, 60)
    p -= box(X_CASE_R + 0.4, WEB_X - 0.7, out_y0 - 5, AY, AZ - U_LIP + 1, 60)

    for dy in (-10.25, 10.25):
        zf, zr = -16.5 - 12.5, -20.3 - 12.5
        p -= cylx(x_front - 5, X_CASE_F, 1.0, dy, zf) + cylx(x_front - 5, X_CASE_F - 2.35, 2.1, dy, zf)
        p -= cylx(X_CASE_R - 1, 60, 1.0, dy, zr) + cylx(X_CASE_R + 2.35, 80, 2.1, dy, zr)
    return p.solids().sort_by(Solid.volume)[-1]


if __name__ == "__main__":
    parts = {"Forearm_Elbow_Side_SO101": elbow_side(), "Forearm_Wrist_Side_SO101": wrist_side()}
    for name, p in parts.items():
        print(f"{name}: valid={p.is_valid} volume={p.volume/1000:.1f} cm3 bbox={p.bounding_box().size}")
        export_step(p, str(HERE / "step" / f"{name}.step"))
        write_stl(p, HERE / "stl" / f"{name}.stl")

    e, w = parts.values()
    print("interference at roll 0 (mm3):")
    pairs = {"elbow/roll servo": (e, roll_servo), "wrist/roll servo": (w, roll_servo), "elbow/wrist": (e, w),
             "wrist/wrist servo": (w, wrist_servo), "wrist/holder": (w, holder), "elbow/holder": (e, holder),
             "stock/wrist servo": (stock, wrist_servo), "stock/holder": (stock, holder)}
    for k, (a, b) in pairs.items():
        c = a & b
        print(f"  {k}: {0 if c is None else sum(s.volume for s in c.solids()):.2f}")

    for s, l, c in ((e, "elbow_side", "orange"), (w, "wrist_side", "steelblue"), (holder, "wrist_motor_holder", "gold"),
                    (roll_servo, "roll_servo", "gray"), (wrist_servo, "wrist_flex_servo", "gray")):
        s.label, s.color = l, Color(c)
    export_step(Compound(label="forearm_roll_assembly", children=[e, w, holder, roll_servo, wrist_servo]),
                str(HERE / "step" / "Forearm_Roll_Assembly.step"))
