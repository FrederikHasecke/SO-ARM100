"""Write so101_forearm_roll.xml: the stock SO-101 MJCF with the forearm split by a roll joint.

    uv run --with trimesh --with numpy python build_mjcf.py   (after forearm_roll.py)
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
SIM = HERE.parents[1] / "Simulation/SO101"
ROLL_RANGE = 1.5708
SERVO_KG = 0.055
RHO = 460.0            # effective printed density, from the stock lower_arm mass and volume
# Under_arm part frame (m) -> lower_arm link frame, from the stock geom pose
R, T = np.diag([1.0, -1.0, -1.0]), np.array([-0.06485, -0.032, 0.0182])
ORIGIN = R @ np.array([-0.0048, -0.0372, 0.0001]) + T   # on the roll axis, mid servo


def mesh(name, folder=SIM / "assets", scale=1.0):
    m = trimesh.load(folder / name)
    m.apply_scale(scale)
    assert m.is_watertight, f"{name} is not watertight"
    return m


def inertial(items):
    """items: (mesh in link frame, mass) -> MJCF inertial attributes."""
    mass = sum(k for _, k in items)
    com = sum(m.center_mass * k for m, k in items) / mass
    I = np.zeros((3, 3))
    for m, k in items:
        d = m.center_mass - com
        I += m.moment_inertia * (k / m.volume) + k * (d @ d * np.eye(3) - np.outer(d, d))
    f = lambda v: " ".join(f"{x:.6g}" for x in v)
    return dict(pos=f(com), mass=f"{mass:.4f}", fullinertia=f([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]))


def placed(m, pos, rot):
    m = m.copy()
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rot, pos
    m.apply_transform(M)
    return m


def main():
    tree = ET.parse(SIM / "so101_new_calib.xml")
    root = tree.getroot()
    root.set("model", "so101_forearm_roll")
    root.find("compiler").set("meshdir", "../../Simulation/SO101/assets")
    lower = root.find(".//body[@name='lower_arm']")
    wrist = lower.find("body[@name='wrist']")
    lower.remove(wrist)
    geoms = {g.get("mesh"): [] for g in lower.findall("geom")}
    for g in lower.findall("geom"):
        geoms[g.get("mesh")].append(g)
        lower.remove(g)
    lower.remove(lower.find("inertial"))
    s = lambda v: " ".join(f"{x:.6g}" for x in v)

    def add(body, name, pos, quat, material):
        for c in ("visual", "collision"):
            ET.SubElement(body, "geom", type="mesh", pos=s(pos), quat=quat, mesh=name, material=material,
                          **{"class": c})

    fore = ET.SubElement(lower, "body", name="forearm", pos=s(ORIGIN))
    ET.SubElement(fore, "joint", axis="-1 0 0", name="forearm_roll", type="hinge",
                  range=f"-{ROLL_RANGE} {ROLL_RANGE}", **{"class": "sts3215"})
    printed, black = "under_arm_so101_v1_material", "sts3215_03a_v1_material"
    flip = "0 1 0 0"
    add(lower, "forearm_elbow_side", T, flip, printed)
    # servo: x -> part +Z, z -> part -X
    Rs = R @ np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float)
    q = trimesh.transformations.quaternion_from_matrix(np.block([[Rs, np.zeros((3, 1))], [np.zeros((1, 3)), 1]]))
    ps = R @ np.array([-0.0048, -0.0372, 0.0001 - 0.0125]) + T
    add(lower, "sts3215_03a_v1", ps, s(q), black)
    add(fore, "forearm_wrist_side", T - ORIGIN, flip, "forearm_wrist_side_material")
    for name in ("motor_holder_so101_wrist_v1", "sts3215_03a_v1"):
        for g in geoms[name]:
            g.set("pos", s(np.array(g.get("pos").split(), float) - ORIGIN))
            fore.append(g)
    wrist.set("pos", s(np.array(wrist.get("pos").split(), float) - ORIGIN))
    fore.append(wrist)

    servo = mesh("sts3215_03a_v1.stl")
    e = placed(mesh("Forearm_Elbow_Side_SO101.stl", HERE / "assets", 1e-3), T, R)
    w = placed(mesh("Forearm_Wrist_Side_SO101.stl", HERE / "assets", 1e-3), T - ORIGIN, R)
    h = placed(mesh("motor_holder_so101_wrist_v1.stl"), np.array([-0.06485, -0.032, 0.018]) - ORIGIN, R)
    lower.insert(1, ET.Element("inertial", inertial([(e, e.volume * RHO), (placed(servo, ps, Rs), SERVO_KG)])))
    fore.insert(1, ET.Element("inertial", inertial([(w, w.volume * RHO), (h, h.volume * RHO), (placed(
        servo, np.array([-0.1224, 0.0052, 0.0187]) - ORIGIN, np.diag([-1.0, 1, -1])), SERVO_KG)])))

    asset = root.find("asset")
    for m in list(asset):
        if m.tag == "mesh" and m.get("file") == "under_arm_so101_v1.stl":
            asset.remove(m)
    for n, f in (("forearm_elbow_side", "Forearm_Elbow_Side_SO101"), ("forearm_wrist_side", "Forearm_Wrist_Side_SO101")):
        ET.SubElement(asset, "mesh", name=n, file=f"../../../Optional/{HERE.name}/assets/{f}.stl", scale="0.001 0.001 0.001")
    ET.SubElement(asset, "material", name="forearm_wrist_side_material", rgba="0.25 0.5 0.75 1")
    act = root.find("actuator")
    i = [a.get("name") for a in act].index("wrist_flex")
    act.insert(i, ET.Element("position", {"class": "sts3215", "name": "forearm_roll", "joint": "forearm_roll",
                                          "forcerange": "-3.35 3.35", "ctrlrange": f"-{ROLL_RANGE} {ROLL_RANGE}"}))
    ET.indent(tree)
    tree.write(HERE / "so101_forearm_roll.xml", encoding="unicode", xml_declaration=True)


if __name__ == "__main__":
    main()
