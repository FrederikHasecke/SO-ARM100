"""SO-101 forearm with an added roll joint (parametric mockup, build123d, mm).

Works in the coordinate frame of STEP/SO101/Under_arm_SO101.step:
  +X towards the elbow, Z parallel to the elbow and wrist-flex axes, +Y down (arm level).

Both parts follow the way the stock arm is drawn: one rounded side profile, extruded,
with 5 mm rounding along its edges. Only the functional ends (elbow fork, wrist-servo tray)
come from the stock part, joined where its cross-section is constant, so there is no step.

    uv run --with build123d==0.15.0 --with trimesh --with fast-simplification python forearm_roll.py
"""
from math import atan2, hypot, pi, tan, sqrt
from pathlib import Path

import trimesh
from build123d import *
from nanocct.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from nanocct.BRepMesh import BRepMesh_IncrementalMesh
from nanocct.Geom import Geom_BSplineSurface
from nanocct.gp import gp_Pnt
from nanocct.NCollection import NCollection_Array1, NCollection_Array2
from nanocct.StlAPI import StlAPI_Writer

HERE = Path(__file__).resolve().parent
STEP = HERE.parents[1] / "STEP"

# --- fixed by the stock arm -------------------------------------------------
ELBOW = (64.85, -32.0)       # X, Y of elbow axis
WRIST = (-70.05, -37.2)      # X, Y of wrist-flex axis
AY, AZ = -37.2, 0.1          # roll axis: passes through the wrist centre, parallel to X
Y_TOP, Y_BOT = -44.0, -20.0  # stock arm thickness
ARM_IN, ARM_OUT = 16.7, 30.2 # stock elbow fork arms, |Z|
FORK_X = 42.5                # join to the stock fork (constant section there)
TRAY_X = -34.85              # join to the stock wrist tray (end of the wrist servo)
SLEEVE_X = -25.85            # the stock wrist motor holder ends here
R_EDGE = 5.0                 # stock edge rounding

# --- STS3215 in its own STEP frame (output axis at x=12.5, y=0) ---------------
HORN_F, HORN_R = 18.7, -17.7   # horn / idler outer faces
CASE = 15.9                    # case half height
CASE_LONG, CASE_W = 35.2, 12.4 # case extents from the output axis
SCREW_XY = 4.95                # horn screw pattern (+-, +-)

# --- design parameters --------------------------------------------------------
X_HORN = -23.5                 # horn face; sets the position of the servo on the forearm
HUB_R = 11.6                   # yoke radius around the horn and idler
BR_IN, BR_OUT = 15.4, 26.1     # yoke bridge, inner / outer distance from the roll axis
FLARE = 3.2                    # 45 degree flanks under the bridge: inner distance = |dy| + FLARE
BR_SIDE = 15.3                 # half width of the bridge on the -Y side; +Y goes to the print bed
PLATE_R = 6.0                  # idler plate thickness
SEAT = 3.5                     # material under horn screw heads (same as stock)
CLR = 0.15                     # servo pocket clearance per side
U_WALL = 13.5                  # cradle rim distance from the roll axis -> roll range
SWEEP_R = 25.6                 # radius kept free for the rotating yoke
Y_CRADLE = -53.5               # top of the cradle (stock arm top is -44)
WEB_X = 24.0                   # web between cradle and fork starts here
WEB_T = 10.6                   # web thickness (needs room for two edge roundings)
R_ROOT = 5.5                   # root radius, cradle rim into web; ends just clear of the yoke
R_YOKE = 5.0                   # inside corners of the yoke
R_NECK = 6.0                   # yoke plates into the wide bridge
R_RIM = 0.6                    # edges inside the yoke

X_IDLER = X_HORN + (HORN_F - HORN_R)
X_CASE_F = X_HORN + (HORN_F - CASE)
X_CASE_R = X_HORN + (HORN_F + CASE)
X_REAR = X_IDLER + PLATE_R
SERVO_X = X_HORN + HORN_F
X_SKIN = 35.0                  # top skin is level with the stock arm from here on
BAY_W = 9.7                    # connector bay, half width
X_LIP = -24.9                  # cradle nose, just clear of the wrist motor holder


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
    """Cross-section in (dy, dz) around the roll axis, extruded along the arm."""
    return extrude(rounded(pts, lambda a, b: (x0, AY + a, AZ + b)), amount=x1 - x0, dir=(1, 0, 0))


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cylx(x0, x1, r, dy=0.0, dz=0.0):
    return Pos((x0 + x1) / 2, AY + dy, AZ + dz) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def blend(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def above_top_skin():
    """Everything above the arm's top skin.

    The skin is one cubic B-spline: level with the stock arm over the fork and web, swelling
    smoothly to clear the servo over the cradle. Equal control points keep the flats exact.
    """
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
    return extrude(Face(BRepBuilderAPI_MakeFace(surf, 1e-6).Face()), amount=60, dir=(0, -1, 0))


def one(shape):
    s = shape.solids()
    assert len(s) == 1, f"{len(s)} solids"
    return s[0]


def write_stl(part, name):
    """Write assets/ (arm coordinates, for the simulation) and stl/ (ready to print, +Y side on the bed).

    Merges the stock cable clip's sliver edges so the mesh is watertight.
    """
    path = HERE / "assets" / f"{name}.stl"
    path.parent.mkdir(exist_ok=True)
    # Fine mesh with an absolute tolerance, then thinned: export_stl() scales its tolerance with the
    # edge length, which leaves visible facets on the roundings along the curved top.
    BRepMesh_IncrementalMesh(part.wrapped, 0.001, False, 0.1, True).Perform()
    writer = StlAPI_Writer()
    writer.SetASCIIMode(False)
    assert writer.Write(part.wrapped, str(path))
    m = trimesh.load(path)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces() & m.unique_faces())
    m.remove_unreferenced_vertices()
    m = m.simplify_quadric_decimation(face_count=max(len(m.faces) // 5, 80_000), aggression=3)
    assert m.is_watertight and abs(m.volume / part.volume - 1) < 0.001, path
    m.export(path)
    m.apply_transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
    lo, hi = m.bounds
    m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    m.export(HERE / "stl" / f"{name}.stl")


stock = import_step(STEP / "SO101/Under_arm_SO101.step").solids()[0]
holder = import_step(STEP / "SO101/Motor_holder_SO101_Wrist.step").solids()[0]
servo0 = import_step(STEP / "SO100/STS3215_03a.step").solids()[0]

# output (servo z) points at the wrist, long side of the case hangs towards -Z
roll_servo = Plane(origin=(SERVO_X, AY, AZ - 12.5), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)).location * servo0
wrist_servo = Pos(-57.55, AY, -0.5) * Rot(0, 0, 180) * servo0


def bore(x0, x1, r, dy=0.0, dz=0.0):
    """Hole along the arm with the stock teardrop roof, for printing on the +Y side."""
    k = r * sqrt(0.5)
    f = lambda a, b: (x0, AY + dy + a, AZ + dz + b)
    drop = make_face([ThreePointArc(f(-k, -k), f(r, 0), f(-k, k)), Line(f(-k, k), f(-2 * k, 0)), Line(f(-2 * k, 0), f(-k, -k))])
    return extrude(drop, amount=x1 - x0, dir=(1, 0, 0))


def horn_holes(p):
    for a in (-1, 1):
        for b in (-1, 1):
            dy, dz = a * SCREW_XY, b * SCREW_XY
            p -= bore(-50, 40, 1.5, dy, dz)
            p -= bore(-40, X_HORN - SEAT, 2.8, dy, dz)
            p -= bore(X_IDLER + SEAT, 40, 2.8, dy, dz)
    return p - bore(-50, 40, 1.6)


def wrist_side():
    """Rotating part: stock wrist tray, solid end wall, and a yoke over the roll servo.

    Prints lying on its +Y face like the stock forearm: tray floor, end wall and bridge share
    that plane, so the layers run along the C-shape of the yoke.
    """
    tray = stock & box(-60, TRAY_X, -60, 0, -40, 40)
    # close the row of lattice holes that the wall would cut in half
    tray += box(-38, TRAY_X, -24.8, Y_BOT, -15.4, 14.4)
    # end wall with the stock tray's own outline
    bed, top, h = Y_BOT - AY, Y_TOP - AY, 23.0
    wall = cross([(top, -h - AZ, 5), (bed, -h - AZ, 5), (bed, h - AZ, 5), (top, h - AZ, 5)], TRAY_X, SLEEVE_X)
    # the stock rails and floor carry on up to the end wall
    for y, z in ((-24.8, 15.4), (-30.2, 16.6)):
        room = box(-60, -30.5, -80, y, -16.4, z)
        wall -= fillet([e for e in room.faces().sort_by(Axis.X)[-1].edges() if e.center().Y > -79], 3)

    # outlines in (dy, dz): flat bed side, 45 degree flanks from the wide bridge to the hub
    s, n, f = BR_SIDE, HUB_R, FLARE
    upper = [(bed, BR_OUT, 3), (-s, BR_OUT, 5), (-s, s + f, 3), (-n, n + f, R_NECK)]
    arch = upper + [(-n, 0, 0), (n, 0, 0), (n, n + f, R_NECK), (bed, bed + f, 3)]
    # the end wall carries on as the front plate, so there is no step between them
    foot = [(-n, -7.5, 4), (top, -13, 4)]
    front = upper + foot + [(top, -h - AZ, 5), (bed, -h - AZ, 8)]
    hub = cross([(0, 14, 0), (-n, 14, 2)] + foot + [(0, -13, 0)], -30.5, SLEEVE_X)

    # yoke: one block, hollowed by one side profile with large corner radii
    yoke = one(cross(arch, SLEEVE_X, X_REAR) + cylx(SLEEVE_X, X_REAR, n))
    yoke = fillet(yoke.faces().sort_by(Axis.X)[-1].edges(), 2.5)
    yoke = one(yoke + cross(front, SLEEVE_X, X_HORN))
    z = BR_IN + AZ
    yoke = one(yoke - side([(X_HORN, -40, 0), (X_IDLER, -40, 0), (X_IDLER, z, R_YOKE), (X_HORN, z, R_YOKE)], -80, 20))
    spans = [(e, e.bounding_box()) for e in yoke.edges()]
    rim = [e for e, b in spans if X_HORN - 0.01 < b.min.X and X_HORN + 0.01 < b.max.X < X_IDLER + 0.01
           and e.center().Z < z + 0.1]
    plain, yoke = yoke, yoke.fillet(R_RIM, rim)
    assert yoke.is_valid and 0 < plain.volume - yoke.volume < 60

    p = one(tray + wall + hub + yoke)
    assert abs(p.volume - tray.volume - wall.volume - yoke.volume) < 1500, "a boolean dropped a piece"
    p = horn_holes(p)
    # stock-style recesses that let the two centre-screw heads slide in
    for x0, x1 in ((X_HORN - 1.8, X_HORN + 1), (X_IDLER - 1, X_IDLER + 0.9)):
        p -= cylx(x0, x1, 3.0) + box(x0, x1, AY - 3.0, AY + 3.0, -60, AZ)
    return one(p)


def elbow_side():
    """Fixed part: stock elbow fork running into an off-centre servo cradle."""
    half = CASE_W + CLR
    z_out = AZ - CASE_LONG - CLR - 3.2
    rim, lip, throat = AZ - U_WALL, AZ - SWEEP_R - 0.1, WEB_X + WEB_T
    body = side([
        (FORK_X, -ARM_OUT, 0), (FORK_X, -ARM_IN, 0),
        (throat, -ARM_IN, 7.5), (throat, ARM_IN, 7.5),           # throat behind the elbow servo
        (FORK_X, ARM_IN, 0), (FORK_X, ARM_OUT, 0),
        (WEB_X, ARM_OUT, 10), (WEB_X, rim, R_ROOT),              # web, large root radius
        (-5, rim, 12), (-16, lip, 6),                            # rim sweeps down to the low lip
        (X_LIP, lip, 5.2), (X_LIP, z_out, 7),                    # nose
        (13, z_out, 14), (25, -ARM_OUT, 14),                     # underside sweeps into the fork
    ], -70, Y_BOT)
    body = one(body - above_top_skin())
    # stock-style rounding along the whole outline, except at the fork joint
    outline = [e for e in body.edges() if abs(e.tangent_at(0.5).Y) < 0.9 and abs(e.center().X - FORK_X) > 0.01]
    body = fillet(outline, R_EDGE)
    p = body + (stock & box(FORK_X, 90, -60, 0, -40, 40))

    # servo pocket, loaded along Z; corners follow the case corners
    zb = AZ - CASE_LONG - CLR
    pocket = box(X_CASE_F - CLR, X_CASE_R + CLR, AY - half, AY + half, zb, 0)
    pocket = fillet(pocket.edges().filter_by(Axis.X).group_by(Axis.Z)[0], 1.6)
    # relief for the raised covers on both ends of the case
    pocket += box(X_CASE_F - 1.3, X_CASE_F + 1, AY - 7.4, AY + 7.4, zb, 0)
    pocket += box(X_CASE_R - 1, X_CASE_R + 2.1, AY - 9.6, AY + 9.6, zb, 0)
    p -= pocket
    # connector bay behind the servo; narrower than the servo so the walls get thicker
    # towards the web, and it stops where the root radius begins
    x_bay = WEB_X - R_ROOT - 0.1
    xr = X_CASE_R + 1.8       # clear of the case, so this corner can have a radius too
    out = [(-60, AY + half, 0), (-60, AY - half, 0), (xr, AY - half, 1.6), (xr, AY - BAY_W, 1.2), (x_bay, AY - BAY_W, 4),
           (x_bay, AY + BAY_W, 4), (xr, AY + BAY_W, 1.2), (xr, AY + half, 1.6)]
    opening = extrude(rounded(out, lambda a, b: (a, b, lip)), amount=-lip, dir=(0, 0, 1))
    low = opening.faces().sort_by(Axis.Z)[0].edges()
    opening = fillet([e for e in low if e.center().X > xr + 1], 1.2)
    p = one(p - opening)
    # soften the edge all along the rim
    edge = [e for e in p.edges() if -17 < e.center().X < x_bay + 0.1 and abs(e.center().Y - AY) < half + 0.1
            and e.center().Z > lip + 0.5 and abs(e.tangent_at(0.5).Z) < 0.85]
    p = fillet(edge, 0.8)
    # cables leave through the thick block below, in line with the stock cable clip;
    # both cradle walls stay whole because they carry the load
    duct = box(14.4, 20.9, AY - 5, AY + 5, -60, AZ - 21)
    duct = fillet(duct.edges().filter_by(Axis.Z), 3.0)
    p = one(p - duct)
    mouth = [e for e in p.edges() if 14 < e.center().X < 21.2 and abs(e.center().Y - AY) < 5.1 and e.center().Z < -32]
    p = fillet(mouth, 1.2)

    for dy in (-10.25, 10.25):
        zf, zr = -16.5 - 12.5, -20.3 - 12.5
        p -= cylx(X_LIP - 5, X_CASE_F, 1.0, dy, zf) + cylx(X_LIP - 5, X_CASE_F - 2.0, 2.1, dy, zf)
        p -= cylx(X_CASE_R - 1, 40, 1.0, dy, zr) + cylx(X_CASE_R + 2.35, 40, 2.1, dy, zr)
    return one(p)


if __name__ == "__main__":
    parts = {"Forearm_Elbow_Side_SO101": elbow_side(), "Forearm_Wrist_Side_SO101": wrist_side()}
    for name, p in parts.items():
        print(f"{name}: valid={p.is_valid} volume={p.volume/1000:.1f} cm3 bbox={p.bounding_box().size}")
        export_step(p, str(HERE / "step" / f"{name}.step"))
        write_stl(p, name)

    e, w = parts.values()
    print("interference at roll 0 (mm3):")
    pairs = {"elbow/roll servo": (e, roll_servo), "wrist/roll servo": (w, roll_servo), "elbow/wrist": (e, w),
             "wrist/wrist servo": (w, wrist_servo), "wrist/holder": (w, holder), "elbow/holder": (e, holder)}
    for k, (a, b) in pairs.items():
        c = a & b
        print(f"  {k}: {0 if c is None else sum(s.volume for s in c.solids()):.2f}")

    for s, l, c in ((e, "elbow_side", "orange"), (w, "wrist_side", "steelblue"), (holder, "wrist_motor_holder", "gold"),
                    (roll_servo, "roll_servo", "gray"), (wrist_servo, "wrist_flex_servo", "gray")):
        s.label, s.color = l, Color(c)
    export_step(Compound(label="forearm_roll_assembly", children=[e, w, holder, roll_servo, wrist_servo]),
                str(HERE / "step" / "Forearm_Roll_Assembly.step"))
