#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :inertia.py
@Description   :
@Date          :2025/04/14 14:32:19
@Autor         :Leo
@Version       :v1.0
'''


import xml.etree.ElementTree as ET
import numpy as np

def parallel_axis(I_local, mass, d):
    d = np.array(d)
    return I_local + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))

def build_inertia_matrix(inertia):
    return np.array([
        [inertia['ixx'], inertia['ixy'], inertia['ixz']],
        [inertia['ixy'], inertia['iyy'], inertia['iyz']],
        [inertia['ixz'], inertia['iyz'], inertia['izz']],
    ])

def compute_robot_inertia_from_urdf(urdf_path):
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    inertial_data = []
    for link in root.findall("link"):
        name = link.attrib["name"]
        inertial = link.find("inertial")
        if inertial is not None:
            origin_elem = inertial.find("origin")
            xyz = [0.0, 0.0, 0.0]
            if origin_elem is not None and "xyz" in origin_elem.attrib:
                xyz = list(map(float, origin_elem.attrib["xyz"].split()))

            mass_elem = inertial.find("mass")
            mass = float(mass_elem.attrib["value"]) if mass_elem is not None else 0.0

            inertia_elem = inertial.find("inertia")
            inertia = {
                'ixx': float(inertia_elem.attrib.get("ixx", 0)),
                'ixy': float(inertia_elem.attrib.get("ixy", 0)),
                'ixz': float(inertia_elem.attrib.get("ixz", 0)),
                'iyy': float(inertia_elem.attrib.get("iyy", 0)),
                'iyz': float(inertia_elem.attrib.get("iyz", 0)),
                'izz': float(inertia_elem.attrib.get("izz", 0)),
            }

            inertial_data.append({
                'name': name,
                'mass': mass,
                'xyz': xyz,
                'inertia': inertia,
            })

    total_mass = sum(link['mass'] for link in inertial_data)
    com_total = sum(np.array(link['xyz']) * link['mass'] for link in inertial_data)
    com = com_total / total_mass if total_mass > 0 else np.zeros(3)

    I_com_total = np.zeros((3, 3))
    for link in inertial_data:
        m = link['mass']
        p = np.array(link['xyz'])
        I = build_inertia_matrix(link['inertia'])
        d = p - com
        I_shifted = parallel_axis(I, m, d)
        I_com_total += I_shifted

    return total_mass, com, I_com_total

# ===== 使用方式 =====
if __name__ == "__main__":
    urdf_file = "../xacro/robot.urdf"  # 替换为你的 URDF 文件路径
    mass, com, inertia = compute_robot_inertia_from_urdf(urdf_file)

    print(f"🧱 总质量: {mass:.3f} kg")
    print(f"📍 质心坐标: {com}")
    print("📐 质心处转动惯量矩阵 I_B:")
    print(inertia)

