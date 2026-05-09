#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :mesh2cylinder.py
@Description   :mesh参数转cylinder
@Date          :2025/02/26 12:10:27
@Autor         :Leo
@Version       :v1.0
'''

# import numpy as np
# from stl import mesh

# # 加载 STL 文件
# your_mesh = mesh.Mesh.from_file("../meshes/Link_FL_Hip.STL")

# # 计算边界框尺寸
# min_corner = np.min(your_mesh.points.reshape(-1, 3), axis=0)
# max_corner = np.max(your_mesh.points.reshape(-1, 3), axis=0)
# size = max_corner - min_corner

# # 估算 cylinder 参数
# cylinder_length = size[2]  # Z 轴方向作为长度
# cylinder_radius = (size[0] + size[1]) / 4  # 取 X/Y 方向的一半作为半径

# print(" ")
# print(f"Cylinder: length={cylinder_length}, radius={cylinder_radius}")
# print(" ")

# # 转换为 box 参数
# box_width = 2 * cylinder_radius
# box_depth = 2 * cylinder_radius
# box_height = cylinder_length
# print(" ")
# print(f"Box: width={box_width}, depth={box_depth}, height={box_height}")
# print(" ")



import trimesh
import numpy as np

def compute_cylinder_params(mesh):
    """ 计算等效 cylinder（圆柱）的参数 """
    size = mesh.bounding_box.extents  # 获取边界框尺寸

    # 取 X/Y 方向上的平均值作为 cylinder 半径
    radius_cyl = (size[0] + size[1]) / 4  
    length_cyl = size[2]  # Z 轴方向作为 cylinder 长度

    return radius_cyl, length_cyl

def compute_box_params(mesh):
    """ 计算等效 box（长方体）的参数 """
    size = mesh.bounding_box.extents  # 获取边界框尺寸
    return size[0], size[1], size[2]  # X, Y, Z 作为 box 长宽高

def compute_sphere_params(radius_cyl, length_cyl):
    """ 计算等效 sphere（球体）的半径，使其体积接近原始 cylinder """
    radius_sphere = ((3 * (radius_cyl ** 2) * length_cyl) / 4) ** (1/3)
    return radius_sphere

def main():
    # 读取 STL 文件
    file_path = "../meshes/Laser.STL"  # 替换为你的 STL 文件路径
    mesh = trimesh.load_mesh(file_path)

    # 计算 cylinder 参数
    radius_cyl, length_cyl = compute_cylinder_params(mesh)
    print(f"\n🔹 Cylinder 参数（圆柱）:")
    print(f'<geometry>\n    <cylinder radius="{radius_cyl:.4f}" length="{length_cyl:.4f}"/>\n</geometry>')

    # 计算 box 参数
    width_box, depth_box, height_box = compute_box_params(mesh)
    print(f"\n🔹 Box 参数（长方体）:")
    print(f'<geometry>\n    <box size="{width_box:.4f} {depth_box:.4f} {height_box:.4f}"/>\n</geometry>')

    # 计算 sphere 参数
    radius_sphere = compute_sphere_params(radius_cyl, length_cyl)
    print(f"\n🔹 Sphere 参数（球体）:")
    print(f'<geometry>\n    <sphere radius="{radius_sphere:.4f}"/>\n</geometry>')

if __name__ == "__main__":
    main()
