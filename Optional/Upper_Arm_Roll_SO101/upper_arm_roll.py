"""SO-101 upper arm with an added roll joint (parametric mockup, build123d, mm).

Works in the coordinate frame of STEP/SO101/Upper_arm_SO101.step:
  +X towards the shoulder, Z parallel to the shoulder-lift and elbow axes, Y=0 is the print face.

Same construction as Optional/Forearm_Roll_SO101: the shoulder fork and the elbow-servo tray are
cut from the stock part, everything between them is one rounded profile in the stock style.

    uv run --with build123d==0.15.0 --with trimesh python upper_arm_roll.py
"""
from math import hypot, pi, sqrt, tan
from pathlib import Path

import trimesh
from build123d import *
from nanocct.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from nanocct.Geom import Geom_BSplineSurface
from nanocct.gp import gp_Pnt
from nanocct.NCollection import NCollection_Array1, NCollection_Array2

HERE = Path(__file__).resolve().parent
STEP = HERE.parents[1] / "STEP"

# --- fixed by the stock arm -------------------------------------------------
Y_BED, Y_TOP = 0.0, 24.0       # stock arm thickness
ARM_IN, ARM_OUT = 16.7, 31.7   # stock shoulder fork arms, |Z|
FORK_X = 42.5                  # join to the stock fork (constant section there)
TRAY_X = -29.4                 # join to the stock elbow-servo tray (behind its last corner blend)
X_BACK = -32.5                 # elbow face of the hub, fills the opening in the stock end wall
TRAY_H, TRAY_TOP = 25.0, 24.5  # stock tray half width and height
R_EDGE = 5.0                   # stock edge rounding

# --- STS3215 in its own STEP frame (output axis at x=12.5, y=0) ---------------
HORN_F, HORN_R = 18.7, -17.7   # horn / idler outer faces
CASE = 15.9                    # case half height
CASE_LONG, CASE_W = 35.2, 12.4 # case extents from the output axis
SCREW_XY = 4.95                # horn screw pattern (+-, +-)

# --- design parameters --------------------------------------------------------
AY, AZ = 16.0, 0.0             # roll axis, parallel to X; 4 mm from the shoulder-lift axis
X_HORN = -25.5                 # horn face
X_WALL = -27.8                 # end wall outside the swept circle; the cradle nose runs past it
HUB_R = 11.6                   # yoke radius around the horn and idler
BR_IN, BR_OUT = 15.4, 25.0     # yoke bridge, inner / outer distance from the roll axis
FLARE = 3.2                    # 45 degree flanks under the bridge: inner distance = |dy| + FLARE
PLATE_R = 6.0                  # idler plate thickness
SEAT = 3.5                     # material under horn screw heads (same as stock)
CLR = 0.15                     # servo pocket clearance per side
U_WALL = 13.5                  # cradle rim distance from the roll axis -> roll range
SWEEP_R = 25.6                 # radius kept free for the rotating part
WALL_TOP = 3.2                 # cradle wall towards the folding forearm
WEB_X, WEB_T = 26.0, 10.6      # web between cradle and fork (thick enough for two edge roundings)
R_ROOT = 5.5                   # root radius, cradle rim into web
R_YOKE, R_NECK, R_RIM, R_END, R_LIP = 5.0, 6.0, 0.6, 2.5, 0.7
BAY_W = 9.7                    # connector bay, half width
X_SKIN = 37.0                  # top skin is level with the stock arm from here on

X_IDLER = X_HORN + (HORN_F - HORN_R)
X_CASE_F = X_HORN + (HORN_F - CASE)
X_CASE_R = X_HORN + (HORN_F + CASE)
X_REAR = X_IDLER + PLATE_R
SERVO_X = X_HORN + HORN_F
X_LIP = X_WALL + 0.8           # cradle nose; the gap is too narrow for a servo wire (1.3 mm)
Z_LIP = AZ - SWEEP_R - 0.1
Z_OUT = AZ - CASE_LONG - CLR - 3.2
Y_CRADLE = AY + CASE_W + CLR + WALL_TOP


# --- helpers --------------------------------------------------------------------
def rounded(pts, to3d):
    """Closed face from (a, b, corner radius) points; to3d maps (a, b) into space."""
    n, segs, ends = len(pts), [], []
    for i in range(n):
        (ax, ay, _), (bx, by, r), (cx, cy, _) = pts[i - 1], pts[i], pts[(i + 1) % n]
        u, v = Vector(ax - bx, ay - by).normalized(), Vector(cx - bx, cy - by).normalized()
        ang = u.get_angle(v) * pi / 180
        if r == 0:
            ends.append((Vector(bx, by), None, Vector(bx, by)))
            continue
        t = r / tan(ang / 2)
        assert t <= hypot(ax - bx, ay - by) + 1e-6 and t <= hypot(cx - bx, cy - by) + 1e-6, pts[i]
        b = Vector(bx, by)
        half = (u + v).normalized()
        d = hypot(t, r)
        ends.append((b + u * t, b + half * (d - r), b + v * t))
    f = lambda p: to3d(p.X, p.Y)
    for i, (p, m, q) in enumerate(ends):
        if m is not None:
            segs.append(ThreePointArc(f(p), f(m), f(q)))
        nxt = ends[(i + 1) % n][0]
        if (nxt - q).length > 1e-6:
            segs.append(Line(f(q), f(nxt)))
    return make_face([e for s in segs for e in s.edges()])


def side(pts, y0, y1):
    """Side profile in (X, Z), extruded across the arm."""
    return extrude(rounded(pts, lambda a, b: (a, y0, b)), amount=y1 - y0, dir=(0, 1, 0))


def cross(pts, x0, x1):
    """Cross-section in (distance towards the bed, dz) around the roll axis, extruded along the arm."""
    return extrude(rounded(pts, lambda a, b: (x0, AY - a, AZ + b)), amount=x1 - x0, dir=(1, 0, 0))


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cylx(x0, x1, r, dy=0.0, dz=0.0):
    return Pos((x0 + x1) / 2, AY + dy, AZ + dz) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def blend(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def above_top_skin():
    """Everything above the arm's top skin: level with the stock arm over the fork and web,
    swelling smoothly to clear the servo over the cradle (one cubic B-spline)."""
    xs = [-60 + 5 * i for i in range(27)]
    zs = [-60 + 5 * i for i in range(25)]
    poles = NCollection_Array2[gp_Pnt](1, len(xs), 1, len(zs))
    for i, x in enumerate(xs):
        for j, z in enumerate(zs):
            k = blend((X_SKIN - x) / 17) * blend((8 - z) / 20)
            poles.SetValue(i + 1, j + 1, gp_Pnt(x, Y_TOP + (Y_CRADLE - Y_TOP) * k, z))

    def knots(n):
        m = n - 2
        k, mu = NCollection_Array1[float](1, m), NCollection_Array1[int](1, m)
        for i in range(1, m + 1):
            k.SetValue(i, float(i - 1))
            mu.SetValue(i, 4 if i in (1, m) else 1)
        return k, mu

    (ku, mu), (kv, mv) = knots(len(xs)), knots(len(zs))
    surf = Geom_BSplineSurface(poles, ku, kv, mu, mv, 3, 3)
    return extrude(Face(BRepBuilderAPI_MakeFace(surf, 1e-6).Face()), amount=60, dir=(0, 1, 0))


def one(shape):
    s = shape.solids()
    assert len(s) == 1, f"{len(s)} solids"
    return s[0]


def write_stl(part, name):
    """Write assets/ (arm coordinates, for the simulation) and stl/ (ready to print, Y=0 on the bed)."""
    path = HERE / "assets" / f"{name}.stl"
    export_stl(part, str(path), tolerance=0.01, angular_tolerance=0.1)
    m = trimesh.load(path)
    m.merge_vertices(digits_vertex=3)
    m.update_faces(m.nondegenerate_faces() & m.unique_faces())
    m.remove_unreferenced_vertices()
    assert m.is_watertight and abs(m.volume / part.volume - 1) < 0.01, path
    m.export(path)
    m.apply_transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
    lo, hi = m.bounds
    m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    m.export(HERE / "stl" / f"{name}.stl")


stock = import_step(STEP / "SO101/Upper_arm_SO101.step").solids()[0]
servo0 = import_step(STEP / "SO100/STS3215_03a.step").solids()[0]

# output (servo z) points at the elbow, long side of the case hangs towards -Z like the forearm roll
roll_servo = Plane(origin=(SERVO_X, AY, AZ - 12.5), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)).location * servo0
elbow_servo = Plane(origin=(-47.49, 27.5, -0.5), x_dir=(0, 1, 0), z_dir=(0, 0, 1)).location * servo0


def bore(x0, x1, r, dy=0.0, dz=0.0):
    """Hole along the arm with the stock teardrop roof, for printing on the Y=0 face."""
    k = r * sqrt(0.5)
    f = lambda a, b: (x0, AY + dy - a, AZ + dz + b)
    drop = make_face([ThreePointArc(f(-k, -k), f(r, 0), f(-k, k)), Line(f(-k, k), f(-2 * k, 0)), Line(f(-2 * k, 0), f(-k, -k))])
    return extrude(drop, amount=x1 - x0, dir=(1, 0, 0))


Z_COVER = 0.35     # the raised cover on the horn side starts this far above the case bottom
GROOVE = 1.5       # depth of the cable groove around the cradle nose
CLIP_Y = 3.6      # clips sit this much higher than on the stock arm: in line with the roll axis, clear of the case screws


def clip(x, z):
    """Copy of the stock cable clip, starting at x on a wall whose outer face is at z."""
    c = stock & box(38.0, 49.8, 3.0, 19.0, -36.5, -31.7)
    c = Pos(x - 38.6, CLIP_Y, z + 31.7) * c
    foot = [box(b.min.X + .2, b.max.X - .2, b.min.Y + .2, b.max.Y - .2, z - 0.4, z + 1.2) for b in (s.bounding_box() for s in c.solids())]
    for f in foot:
        c += f
    return c


def elbow_side():
    """Rotating part: stock elbow-servo tray, solid end wall, and a yoke over the roll servo."""
    tray = stock & box(-80, TRAY_X, -10, 40, -40, 40)
    # outlines (towards bed, dz). The stock section runs straight on to the horn plate, with one
    # smooth swell for the hub; only the last 2 mm step in, to pass the cradle nose.
    bed, top, h = AY - Y_BED, AY - Y_TOP, TRAY_H
    n, f = HUB_R, FLARE
    upper = [(bed, BR_OUT, 4.5), (top, BR_OUT, 5)]
    swell = [(-n, 4.8, 4), (-n, -4.8, 4), (top, -9.2, 3)]
    wall = cross([(bed, h, 5), (top, h, 5), (top, 9.2, 3)] + swell + [(top, -h, 5), (bed, -h, 5)], TRAY_X, X_WALL)
    hub = cross([(bed - 1, 13, 0), (top, 13, 0), (top, 9.2, 3)] + swell + [(top, -13, 0), (bed - 1, -13, 0)], X_BACK, X_WALL)
    front = upper + [(top, 9.2, 3)] + swell + [(top, -23, 6), (bed, -23, 8)]
    # idler side: flat bed side, 45 degree flanks from the wide bridge to the hub
    arch = upper + [(top, 9.2, 3), (-n, 4.8, 4), (-n, 0, 0), (n, 0, 0), (n, n + f, R_NECK), (bed, bed + f, 0.8)]

    yoke = one(cross(arch, X_WALL, X_REAR) + cylx(X_WALL, X_REAR, n))
    yoke = one(yoke.fillet(R_END, yoke.faces().sort_by(Axis.X)[-1].edges()))
    z = BR_IN + AZ
    yoke = one(yoke - side([(X_HORN, -40, 0), (X_IDLER, -40, 0), (X_IDLER, z, R_YOKE), (X_HORN, z, R_YOKE)], -80, 80))
    spans = [(e, e.bounding_box()) for e in yoke.edges()]
    rim = [e for e, b in spans if X_HORN - 0.01 < b.min.X and b.max.X < X_IDLER + 0.01 and e.center().Z < z + 0.1]
    plain, yoke = yoke, one(yoke.fillet(R_RIM, rim))
    assert yoke.is_valid and 0 < plain.volume - yoke.volume < 80
    plate = one(cross(front, X_WALL - 0.5, X_HORN))
    plate = one(plate.fillet(R_RIM, plate.faces().sort_by(Axis.X)[-1].edges()))
    yoke = one(yoke + plate)

    p = one(tray + wall + yoke + hub)
    assert p.volume > tray.volume + yoke.volume - 200, "a boolean dropped a piece"
    p = one(p + clip(-53.0, -TRAY_H))
    for a in (-1, 1):
        for b in (-1, 1):
            dy, dz = a * SCREW_XY, b * SCREW_XY
            p -= bore(-40, 40, 1.5, dy, dz) + bore(-40, X_HORN - SEAT, 2.8, dy, dz) + bore(X_IDLER + SEAT, 40, 2.8, dy, dz)
    p -= bore(-40, 40, 1.6)
    # stock-style recesses that let the two centre-screw heads slide in
    for x0, x1 in ((X_HORN - 1.8, X_HORN + 1), (X_IDLER - 1, X_IDLER + 0.9)):
        p -= cylx(x0, x1, 3.0) + box(x0, x1, AY - 3.0, AY + 3.0, -60, AZ)
    return one(p)


def shoulder_side():
    """Fixed part: stock shoulder fork running into an off-centre servo cradle."""
    half = CASE_W + CLR
    rim, throat = AZ - U_WALL, WEB_X + WEB_T
    body = side([
        (FORK_X, -ARM_OUT, 0), (FORK_X, -ARM_IN, 0),
        (throat, -ARM_IN, 5.5), (throat, ARM_IN, 5.5),           # throat behind the shoulder servo
        (FORK_X, ARM_IN, 0), (FORK_X, ARM_OUT, 0),
        (WEB_X, ARM_OUT, 10), (WEB_X, rim, R_ROOT),              # web, large root radius
        (-7, rim, 12), (-18, Z_LIP, 6),                          # rim sweeps down to the low lip
        (X_LIP, Z_LIP, 5.2), (X_LIP, Z_OUT, R_EDGE),                # nose
        (15, Z_OUT, 14), (27, -ARM_OUT, 14),                     # underside sweeps into the fork
    ], Y_BED, 60)
    body = one(body - above_top_skin())
    outline = [e for e in body.edges() if abs(e.tangent_at(0.5).Y) < 0.9 and abs(e.center().X - FORK_X) > 0.01]
    body = fillet(outline, R_EDGE)
    fork = stock & box(FORK_X, 90, -10, 60, -40, 40)
    fork -= box(FORK_X - 1, 50, -10, 60, -40, -ARM_OUT)          # the stock clip is put back slightly higher
    p = one(body + fork)

    # servo pocket, loaded along Z; corners follow the case corners
    zb = AZ - CASE_LONG - CLR
    pocket = box(X_CASE_F - CLR, X_CASE_R + CLR, AY - half, AY + half, zb, 0)
    pocket = fillet(pocket.edges().filter_by(Axis.X).group_by(Axis.Z)[0], 1.6)
    # relief for the raised covers on both ends of the case
    pocket += box(X_CASE_F - 1.3, X_CASE_F + 1, AY - 7.4, AY + 7.4, zb + Z_COVER, 0)
    pocket += box(X_CASE_R - 1, X_CASE_R + 2.1, AY - 9.6, AY + 9.6, zb, 0)
    p -= pocket
    # connector bay behind the servo, narrower than the servo so the walls get thicker towards the web
    x_bay = WEB_X - R_ROOT - 0.1
    xr = X_CASE_R + 1.8
    out = [(-60, AY + half, 0), (-60, AY - half, 0), (xr, AY - half, 1.6), (xr, AY - BAY_W, 1.2), (x_bay, AY - BAY_W, 4),
           (x_bay, AY + BAY_W, 4), (xr, AY + BAY_W, 1.2), (xr, AY + half, 1.6)]
    opening = extrude(rounded(out, lambda a, b: (a, b, Z_LIP)), amount=-Z_LIP, dir=(0, 0, 1))
    low = opening.faces().sort_by(Axis.Z)[0].edges()
    opening = fillet([e for e in low if e.center().X > xr + 1], 1.2)
    p = one(p - opening)
    edge = [e for e in p.edges() if -19 < e.center().X < x_bay + 0.1 and abs(e.center().Y - AY) < half + 0.1
            and e.center().Z > Z_LIP + 0.5 and abs(e.tangent_at(0.5).Z) < 0.85]
    p = one(p.fillet(R_LIP, edge))
    # both cables leave through the thick block below; room for one 5264 plug at a time
    duct = box(12.6, 20.4, AY - 6, AY + 6, -60, AZ - 21)
    duct = fillet(duct.edges().filter_by(Axis.Z), 3.0)
    p = one(p - duct)
    mouth = [e for e in p.edges() if 12.3 < e.center().X < 20.7 and abs(e.center().Y - AY) < 6.1 and e.center().Z < -32]
    p = one(p.fillet(1.5, mouth))
    # sunk cable path from the clip around the nose: the folding forearm lands on the nose, never on the cable
    g = GROOVE
    groove = side([(-10, Z_OUT - 9, 0), (-10, Z_OUT, 0), (-15, Z_OUT + g, 6), (X_LIP + g, Z_OUT + g, R_EDGE - g),
                   (X_LIP + g, -30.5, 3), (X_LIP, -28, 0), (X_LIP - 9, -28, 0), (X_LIP - 9, Z_OUT - 9, 0)],
                  AY - 3.5, AY + 3.5)
    p = one(p - groove)
    c = Vector(X_LIP + R_EDGE, 0, Z_OUT + R_EDGE)
    lips = [e for e in p.edges() if abs(abs(e.center().Y - AY) - 3.5) < 0.02 and e.center().X < -10 and e.center().Z < -28
            and (abs(e.center().X - X_LIP) < 0.02 or abs(e.center().Z - Z_OUT) < 0.02
                 or abs(hypot((e @ 0.5).X - c.X, (e @ 0.5).Z - c.Z) - R_EDGE) < 0.02)]
    assert len(lips) == 6
    p = one(p.fillet(0.7, lips))
    for q in (clip(38.6, -ARM_OUT), clip(-9.0, Z_OUT)):
        p = one(p + q)

    for dy in (-10.25, 10.25):
        zf, zr = -16.5 - 12.5, -20.3 - 12.5
        p -= cylx(X_LIP - 5, X_CASE_F, 1.0, dy, zf) + cylx(X_LIP - 5, X_CASE_F - 2.0, 2.1, dy, zf)
        p -= cylx(X_CASE_R - 1, 60, 1.0, dy, zr) + cylx(X_CASE_R + 2.35, 60, 2.1, dy, zr)
    return one(p)


if __name__ == "__main__":
    parts = {"Upper_Arm_Shoulder_Side_SO101": shoulder_side(), "Upper_Arm_Elbow_Side_SO101": elbow_side()}
    for name, p in parts.items():
        print(f"{name}: valid={p.is_valid} volume={p.volume/1000:.1f} cm3 bbox={p.bounding_box().size}")
        export_step(p, str(HERE / "step" / f"{name}.step"))
        write_stl(p, name)

    s, e = parts.values()
    print("interference at roll 0 (mm3):")
    pairs = {"shoulder side/roll servo": (s, roll_servo), "elbow side/roll servo": (e, roll_servo), "shoulder/elbow side": (s, e),
             "elbow side/elbow servo": (e, elbow_servo), "shoulder side/elbow servo": (s, elbow_servo),
             "stock tray/elbow servo (reference)": (stock, elbow_servo)}
    for k, (a, b) in pairs.items():
        c = a & b
        print(f"  {k}: {0 if c is None else sum(q.volume for q in c.solids()):.2f}")

    for q, l, c in ((s, "shoulder_side", "orange"), (e, "elbow_side", "steelblue"), (roll_servo, "roll_servo", "gray"),
                    (elbow_servo, "elbow_servo", "gray")):
        q.label, q.color = l, Color(c)
    export_step(Compound(label="upper_arm_roll_assembly", children=[s, e, roll_servo, elbow_servo]),
                str(HERE / "step" / "Upper_Arm_Roll_Assembly.step"))
