"""Definições compartilhadas: ordem das juntas e limites lidos do URDF."""
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

# Ordem do vetor braco/joint_command que o firmware espera
JOINTS = [
    "base_joint",
    "shoulder_joint",
    "elbow_joint",
    "wrist_pitch_joint",
    "wrist_roll_joint",
    "gripper_joint",
]
HOME = {"base_joint": 0.0, "shoulder_joint": 0.0, "elbow_joint": 0.0,
        "wrist_pitch_joint": 0.0, "wrist_roll_joint": 0.0, "gripper_joint": 0.005}


def load_limits():
    """{nome: (inferior, superior)} das juntas ativas, lido do URDF instalado."""
    path = os.path.join(get_package_share_directory("braco_description"), "urdf", "braco.urdf")
    root = ET.parse(path).getroot()
    lim = {}
    for j in root.findall("joint"):
        name = j.get("name")
        if name in JOINTS:
            l = j.find("limit")
            lim[name] = (float(l.get("lower")), float(l.get("upper")))
    missing = set(JOINTS) - set(lim)
    if missing:
        raise RuntimeError(f"juntas ausentes no URDF: {sorted(missing)}")
    return lim


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def deg(x):
    return math.radians(x)
