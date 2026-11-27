"""
Gera o pacote braco_description (URDF + malhas STL) a partir do CAD.

Os referenciais das juntas são os mesmos de arm_b.frames(), então o RViz
mostra exatamente o que o CAD e o visualizador 3D mostram.

    python3 gen_urdf.py            # escreve em ../ros2_ws/src/braco_description
"""
import math
import os
import numpy as np
import cadquery as cq
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

import arm_b as A
from arm import apply
from params import L2, L3, SHOULDER_X

ROOT = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(ROOT, "..", "ros2_ws", "src", "braco_description")
MESH_DIR = os.path.join(PKG, "meshes")
URDF_DIR = os.path.join(PKG, "urdf")

# frame do CAD -> link do URDF
LINKS = {
    "base": "base_link", "T1": "turntable_link", "L2": "upper_arm_link", "L3": "forearm_link",
    "L4": "wrist_link", "G": "gripper_link", "jA": "finger_a_link", "jB": "finger_b_link", "pin": "pinion_link",
}
COLORS = {
    "orange": (0.95, 0.55, 0.0, 1), "graphite": (0.2, 0.21, 0.23, 1), "steel": (0.64, 0.65, 0.67, 1),
    "servo": (0.18, 0.36, 0.85, 1), "horn": (0.95, 0.95, 0.95, 1),
    "pcb_dark": (0.1, 0.1, 0.12, 1), "pcb_blue": (0.12, 0.34, 0.79, 1),
}
MASS_FIXED = {"sg90": 0.009, "esp32": 0.0096, "pca9685": 0.009, "xl4015": 0.016, "painel": 0.012, "horn": 0.001}
DEG = math.pi / 180

# (nome, pai, filho, tipo, origem xyz [m], rpy, eixo, limites (inf, sup), velocidade, mimic)
JOINTS = [
    ("base_joint", "base_link", "turntable_link", "revolute", (0, 0, 0), (0, 0, 0), (0, 0, 1), (-90 * DEG, 90 * DEG), 1.57, None),
    ("shoulder_joint", "turntable_link", "upper_arm_link", "revolute", (SHOULDER_X / 1000, 0, A.Z_J2 / 1000),
     (0, -math.pi / 2, 0), (0, 1, 0), (-50 * DEG, 50 * DEG), 1.05, None),
    ("elbow_joint", "upper_arm_link", "forearm_link", "revolute", (L2 / 1000, 0, 0), (0, 0, 0), (0, 1, 0),
     (-90 * DEG, 90 * DEG), 1.31, None),
    ("wrist_pitch_joint", "forearm_link", "wrist_link", "revolute", (L3 / 1000, 0, 0), (0, 0, 0), (0, 1, 0),
     (-90 * DEG, 90 * DEG), 1.57, None),
    ("wrist_roll_joint", "wrist_link", "gripper_link", "revolute", (0, 0, 0), (0, 0, 0), (1, 0, 0),
     (-90 * DEG, 90 * DEG), 2.09, None),
    ("gripper_joint", "gripper_link", "finger_a_link", "prismatic", (0, 0, 0), (0, 0, 0), (0, 1, 0),
     (0.0, (A.G_MAX - A.G0) / 1000), 0.02, None),
    ("gripper_mimic_joint", "gripper_link", "finger_b_link", "prismatic", (0, 0, 0), (0, 0, 0), (0, 1, 0),
     (-(A.G_MAX - A.G0) / 1000, 0.0), 0.02, ("gripper_joint", -1.0)),
    ("pinion_joint", "gripper_link", "pinion_link", "revolute", (A.P_X0 / 1000, 0, 0), (0, 0, 0), (1, 0, 0),
     (-math.pi, math.pi), 2.0, ("gripper_joint", -1000.0 / A.P_RP)),
]


def mass_props(shape, mass):
    """Massa, CoM [m] e tensor de inércia no CoM [kg·m²] (densidade uniforme)."""
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    vol = props.Mass()
    c = props.CentreOfMass()
    m = props.MatrixOfInertia()
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    rho = mass / vol
    return np.array([c.X(), c.Y(), c.Z()]) / 1000.0, I * rho * 1e-6


def slicer_mass(shape, t=1.2, inf=0.15, rho=1.24e-3):
    V = shape.Volume(); As = min(shape.Area() * t, V)
    return rho * (As + inf * (V - As)) / 1000.0        # kg


def main():
    os.makedirs(MESH_DIR, exist_ok=True); os.makedirs(URDF_DIR, exist_ok=True)
    P = A.parts()
    groups = {}
    for name, part, parent, mat, color in A.objects():
        groups.setdefault(parent, []).append((name, part, mat, color))

    x = ['<?xml version="1.0"?>',
         '<!-- Gerado por cad/gen_urdf.py a partir do CAD. Não edite à mão: rode o script de novo. -->',
         '<robot name="braco_industrial">']
    for k, (r, g, b, a) in COLORS.items():
        x.append(f'  <material name="{k}"><color rgba="{r} {g} {b} {a}"/></material>')

    for frame, link in LINKS.items():
        x.append(f'  <link name="{link}">')
        tot_m, com_acc, items = 0.0, np.zeros(3), []
        for name, part, mat, color in groups.get(frame, []):
            s = apply(P[part], mat)
            cq.exporters.export(s, os.path.join(MESH_DIR, f"{name}.stl"), tolerance=0.08, angularTolerance=0.3)
            x += [f'    <visual name="{name}">',
                  '      <origin xyz="0 0 0" rpy="0 0 0"/>',
                  f'      <geometry><mesh filename="package://braco_description/meshes/{name}.stl" scale="0.001 0.001 0.001"/></geometry>',
                  f'      <material name="{color}"/>',
                  '    </visual>']
            m = MASS_FIXED.get(part, None)
            m = m if m is not None else slicer_mass(s)
            c, I = mass_props(s, m)
            items.append((m, c, I)); tot_m += m; com_acc += m * c
        if tot_m > 0:
            com = com_acc / tot_m
            Itot = np.zeros((3, 3))
            for m, c, I in items:
                d = c - com
                Itot += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
            x += ['    <inertial>',
                  f'      <origin xyz="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" rpy="0 0 0"/>',
                  f'      <mass value="{tot_m:.5f}"/>',
                  f'      <inertia ixx="{Itot[0,0]:.3e}" ixy="{Itot[0,1]:.3e}" ixz="{Itot[0,2]:.3e}" '
                  f'iyy="{Itot[1,1]:.3e}" iyz="{Itot[1,2]:.3e}" izz="{Itot[2,2]:.3e}"/>',
                  '    </inertial>']
        x.append('  </link>')

    for name, par, ch, typ, xyz, rpy, axis, lim, vel, mimic in JOINTS:
        x += [f'  <joint name="{name}" type="{typ}">',
              f'    <parent link="{par}"/>', f'    <child link="{ch}"/>',
              f'    <origin xyz="{xyz[0]:.5f} {xyz[1]:.5f} {xyz[2]:.5f}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>',
              f'    <axis xyz="{axis[0]} {axis[1]} {axis[2]}"/>',
              f'    <limit lower="{lim[0]:.5f}" upper="{lim[1]:.5f}" effort="{0.18 if typ == "revolute" else 5.0}" velocity="{vel}"/>']
        if mimic:
            x.append(f'    <mimic joint="{mimic[0]}" multiplier="{mimic[1]}" offset="0"/>')
        x.append('  </joint>')
    x.append('</robot>')
    path = os.path.join(URDF_DIR, "braco.urdf")
    open(path, "w").write("\n".join(x) + "\n")
    print("URDF:", path, "| malhas:", len(os.listdir(MESH_DIR)))


if __name__ == "__main__":
    main()
