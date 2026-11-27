"""Confere o URDF: parse, árvore e cinemática direta contra os referenciais do CAD."""
import math, random, numpy as np
from urdf_parser_py.urdf import URDF
import arm_b as A
from arm import Rx, Ry, Rz, T, M

robot = URDF.from_xml_file("../ros2_ws/src/braco_description/urdf/braco.urdf")
print("links:", len(robot.links), "juntas:", len(robot.joints), "raiz:", robot.get_root())

def rpy_mat(r, p, y):
    return M(Rz(math.degrees(y)), Ry(math.degrees(p)), Rx(math.degrees(r)))

def fk(q):
    """q: dict nome->valor (rad/m) para juntas ativas; aplica mimic."""
    vals = dict(q)
    for j in robot.joints:
        if j.mimic is not None:
            vals[j.name] = vals[j.mimic.joint] * j.mimic.multiplier + (j.mimic.offset or 0)
    F = {robot.get_root(): np.eye(4)}
    pending = list(robot.joints)
    while pending:
        for j in list(pending):
            if j.parent in F:
                o = j.origin
                Tj = M(T(*[1000 * v for v in o.xyz]), rpy_mat(*o.rpy))
                v = vals.get(j.name, 0.0); ax = np.array(j.axis)
                if j.type == "prismatic":
                    Tq = T(*(1000 * v * ax))
                else:
                    assert abs(abs(ax).sum() - 1) < 1e-9
                    Tq = Rx(math.degrees(v)) if ax[0] else Ry(math.degrees(v)) if ax[1] else Rz(math.degrees(v))
                    if ax.sum() < 0: Tq = np.linalg.inv(Tq)
                F[j.child] = M(F[j.parent], Tj, Tq)
                pending.remove(j)
    return F

MAP = {"T1": "turntable_link", "L2": "upper_arm_link", "L3": "forearm_link", "L4": "wrist_link",
       "G": "gripper_link", "jA": "finger_a_link", "jB": "finger_b_link", "pin": "pinion_link"}
worst = 0
random.seed(1)
for _ in range(200):
    qd = [random.uniform(-90, 90), random.uniform(-50, 50), random.uniform(-90, 90),
          random.uniform(-90, 90), random.uniform(-90, 90), random.uniform(0, 15)]
    F_cad = A.frames(qd)
    q = {"base_joint": math.radians(qd[0]), "shoulder_joint": math.radians(qd[1]), "elbow_joint": math.radians(qd[2]),
         "wrist_pitch_joint": math.radians(qd[3]), "wrist_roll_joint": math.radians(qd[4]), "gripper_joint": qd[5] / 1000}
    F_u = fk(q)
    for k, link in MAP.items():
        worst = max(worst, np.abs(F_cad[k] - F_u[link]).max())
print(f"maior diferença CAD x URDF em 200 poses: {worst:.2e} (mm / adimensional)")
assert worst < 1e-3   # arredondamento do URDF (5 casas)
mass = sum(l.inertial.mass for l in robot.links if l.inertial)
print(f"massa total no URDF: {mass*1000:.0f} g")
for l in robot.links:
    I = l.inertial.inertia
    ev = np.linalg.eigvalsh(np.array([[I.ixx, I.ixy, I.ixz], [I.ixy, I.iyy, I.iyz], [I.ixz, I.iyz, I.izz]]))
    assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * 0.999, l.name
print("inércias positivas e fisicamente válidas: OK")
