#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import os
import yaml
import tkinter as tk
from tkinter import ttk

# ROS 2 Imports
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from ament_index_python.packages import get_package_share_directory

# ==========================================
# ROS 2 节点类
# ==========================================
class TfPublisherNode(Node):
    def __init__(self):
        super().__init__('single_file_tf_tuner')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info("TF Tuner Node Started")

    def publish_transforms(self, config):
        """
        发布所有 TF 变换，包括 GUI 调整的和 URDF 固定的
        """
        now = self.get_clock().now().to_msg()
        
        # 1. 发布 GUI 动态调整的变换
        # (Key in Config, Parent Frame, Child Frame)
        links = [
            ('camera', 'gimbal_link', 'camera_link'),
            ('gun',    'gimbal_link', 'gun_link')
        ]

        for name, parent, child in links:
            if name not in config: continue
            vals = config[name]
            
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = parent
            t.child_frame_id = child
            
            t.transform.translation.x = float(vals['x'])
            t.transform.translation.y = float(vals['y'])
            t.transform.translation.z = float(vals['z'])
            
            q = self.euler_to_quaternion(vals['roll'], vals['pitch'], vals['yaw'])
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            
            self.tf_broadcaster.sendTransform(t)

        # 2. 发布 URDF 中固定的 Optical Frame 变换
        # URDF: <origin xyz="0 0 0" rpy="${-pi/2} 0 ${-pi/2}" />
        # Parent: camera_link -> Child: camera_optical_frame
        
        t_opt = TransformStamped()
        t_opt.header.stamp = now
        t_opt.header.frame_id = 'camera_link'
        t_opt.child_frame_id = 'camera_optical_frame'
        
        t_opt.transform.translation.x = 0.0
        t_opt.transform.translation.y = 0.0
        t_opt.transform.translation.z = 0.0
        
        # 固定角度: Roll = -90deg, Pitch = 0, Yaw = -90deg
        q_opt = self.euler_to_quaternion(-math.pi/2, 0.0, -math.pi/2)
        t_opt.transform.rotation.x, t_opt.transform.rotation.y, t_opt.transform.rotation.z, t_opt.transform.rotation.w = q_opt
        
        self.tf_broadcaster.sendTransform(t_opt)

    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return [qx, qy, qz, qw]

# ==========================================
# GUI 应用类
# ==========================================
class TunerApp:
    def __init__(self, root, ros_node):
        self.root = root
        self.node = ros_node
        self.root.title("ROS 2 TF Precision Tuner (With Optical Frame)")
        self.root.geometry("1100x900")
        
        # 数据初始化
        self.data = {
            'camera': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0},
            'gun':    {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        }
        
        # 默认步长
        self.step_size = tk.DoubleVar(value=0.001)
        
        # 尝试加载配置
        self.load_message = self.load_initial_config()
        
        # 滑动条范围
        self.ranges = {'pos': (-1.0, 1.0), 'rot': (-3.14159, 3.14159)}

        self.setup_ui()
        
        # 启动 ROS 循环
        self.root.after(33, self.loop_ros)

    def load_initial_config(self):
        try:
            pkg_name = 'aerial_locker'
            try:
                config_dir = get_package_share_directory(pkg_name)
            except Exception:
                return "Error: Package 'aerial_locker' not found."

            params_path = os.path.join(config_dir, 'config', 'robot_description_params.yaml')
            if not os.path.exists(params_path):
                return f"Error: File not found {params_path}"

            with open(params_path, 'r') as f:
                yaml_data = yaml.safe_load(f)
            
            # 解析 yaml
            for key, yaml_key in [('camera', 'gimbal2camera'), ('gun', 'gimbal2gun')]:
                if yaml_key in yaml_data:
                    xyz = self.parse_vec(yaml_data[yaml_key].get('xyz', "0 0 0"))
                    rpy = self.parse_vec(yaml_data[yaml_key].get('rpy', "0 0 0"))
                    self.data[key].update({
                        'x':xyz[0], 'y':xyz[1], 'z':xyz[2],
                        'roll':rpy[0], 'pitch':rpy[1], 'yaw':rpy[2]
                    })
            return f"Loaded: {params_path}"
        except Exception as e:
            return f"Load Failed: {e}"

    def parse_vec(self, val):
        """处理 yaml 中可能出现的 "\"0.0 0.0 0.0\"" 格式"""
        if isinstance(val, list): return [float(v) for v in val]
        if isinstance(val, str): 
            # 去除引号
            clean_str = val.replace('"', '').replace("'", "").strip()
            return [float(v) for v in clean_str.split()]
        return [0.0, 0.0, 0.0]

    def setup_ui(self):
        # 1. 顶部栏
        top_bar = ttk.Frame(self.root, padding="10")
        top_bar.pack(fill=tk.X)
        
        ttk.Label(top_bar, text="Step Size:", font=('Arial', 10, 'bold')).pack(side=tk.LEFT)
        step_entry = ttk.Entry(top_bar, textvariable=self.step_size, width=8)
        step_entry.pack(side=tk.LEFT, padx=5)
        
        status_lbl = ttk.Label(top_bar, text=self.load_message, foreground="gray")
        status_lbl.pack(side=tk.RIGHT)

        # 2. 主区域
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 左右两列: Camera 和 Gun
        for label, key in [(" Camera Link (gimbal->camera) ", 'camera'), (" Gun Link (gimbal->gun) ", 'gun')]:
            frame = ttk.LabelFrame(main_frame, text=label, padding="10")
            frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)
            
            # 平移控制
            ttk.Label(frame, text="Translation (XYZ) [meters]", foreground="#0055AA", font=('Arial', 9, 'bold')).pack(pady=(0,5))
            for axis in ['x', 'y', 'z']: 
                self.create_control_row(frame, key, axis, self.ranges['pos'])
            
            ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=15)
            
            # 旋转控制
            ttk.Label(frame, text="Rotation (RPY) [radians]", foreground="#AA5500", font=('Arial', 9, 'bold')).pack(pady=(0,5))
            for axis in ['roll', 'pitch', 'yaw']: 
                self.create_control_row(frame, key, axis, self.ranges['rot'])
            
            if key == 'camera':
                # 添加提示
                info_lbl = ttk.Label(frame, text="* camera_optical_frame will be\n  automatically published (-90, 0, -90)", 
                                     foreground="green", font=('Arial', 8))
                info_lbl.pack(pady=10)

        # 3. 底部输出区
        bottom_frame = ttk.LabelFrame(self.root, text="Generated YAML Config", padding="10")
        bottom_frame.pack(fill=tk.BOTH, padx=10, pady=10, expand=False)
        
        self.text_out = tk.Text(bottom_frame, height=8, font=('Courier New', 10), bg="#F5F5F5")
        self.text_out.pack(fill=tk.BOTH, expand=True)
        self.update_text_output() # 初始化显示

    def create_control_row(self, parent, group, axis, limits):
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, pady=2)
        
        # 标签
        ttk.Label(row, text=axis.upper(), width=4, anchor="center").pack(side=tk.LEFT)
        
        var = tk.DoubleVar(value=self.data[group][axis])
        
        def on_change(val_str):
            try:
                new_val = float(val_str)
                self.data[group][axis] = new_val
                var.set(new_val)
                self.update_text_output()
            except: pass

        def step_val(direction):
            curr = var.get()
            delta = self.step_size.get()
            new_val = curr + (delta * direction)
            # update slider and data
            scale.set(new_val) 
            on_change(new_val)

        # 减号
        ttk.Button(row, text="-", width=3, command=lambda: step_val(-1)).pack(side=tk.LEFT)
        
        # 滑动条
        scale = ttk.Scale(row, from_=limits[0], to=limits[1], variable=var, command=on_change)
        scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        
        # 加号
        ttk.Button(row, text="+", width=3, command=lambda: step_val(1)).pack(side=tk.LEFT)
        
        # 显示数值
        val_lbl = ttk.Label(row, textvariable=var, width=8, anchor="e")
        # 格式化
        var.trace_add("write", lambda *a: val_lbl.config(text=f"{var.get():.4f}"))
        val_lbl.pack(side=tk.LEFT, padx=5)

    def update_text_output(self):
        txt = ""
        for k, name in [('camera', 'gimbal2camera'), ('gun', 'gimbal2gun')]:
            d = self.data[k]
            txt += f"{name}:\n"
            txt += f"  xyz: \"\\\"{d['x']:.5f} {d['y']:.5f} {d['z']:.5f}\\\"\"\n"
            txt += f"  rpy: \"\\\"{d['roll']:.5f} {d['pitch']:.5f} {d['yaw']:.5f}\\\"\"\n"
        
        if hasattr(self, 'text_out'):
            self.text_out.delete('1.0', tk.END)
            self.text_out.insert('1.0', txt)

    def loop_ros(self):
        # 让 ROS 节点处理一次回调（发布 TF）
        try:
            self.node.publish_transforms(self.data)
            rclpy.spin_once(self.node, timeout_sec=0)
        except Exception: pass
        
        # 30Hz 循环
        self.root.after(33, self.loop_ros)

# ==========================================
# 主入口
# ==========================================
def main():
    rclpy.init()
    node = TfPublisherNode()
    
    try:
        root = tk.Tk()
        # 设置样式
        style = ttk.Style()
        style.theme_use('clam') 
        
        app = TunerApp(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()