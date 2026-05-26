import open3d as o3d
import numpy as np

# 1. 读取原始 PCD 点云
pcd = o3d.io.read_point_cloud("input.pcd")

# 2. 定义平移量 (Delta X, Delta Y, Delta Z)
# 例如：如果你想让所有点在 X 轴方向平移 2.5 米，Z 轴下移 1.0 米
dx = 14.0
dy = 7.5
dz = 0.0

# 3. 执行平移变换
# open3d 的 translate 默认是累加平移：new_pos = old_pos + translation
pcd.translate((dx, dy, dz), relative=True)

# 4. 保存为新的 PCD 文件
o3d.io.write_point_cloud("RM2026.pcd", pcd)
print("点云平移完成，新文件已保存为 output_translated.pcd")
