#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import math
import numpy as np
import cv2

# ROS 2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException

# PyQt5
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QListWidget, 
                             QMessageBox, QSlider, QGroupBox, QCheckBox)
from PyQt5.QtCore import QThread, pyqtSignal, Qt
from PyQt5.QtGui import QImage, QPixmap, QColor

# ================= 用户配置区域 =================

# 1. 标定板参数
BOARD_ROWS = 8           # 内角点行数
BOARD_COLS = 11          # 内角点列数
SQUARE_SIZE = 0.019      # 每一格边长 (米)

# 2. ROS 话题
IMAGE_TOPIC = '/image_raw'
INFO_TOPIC = '/camera_info'

# 3. 坐标系定义
# 目标坐标系: 我们希望最后算出来的激光参数是在哪个坐标系下的？通常是云台末端。
# 源坐标系: 会从 image_raw 的 header 中自动读取，不需要填。
TARGET_FRAME = 'gimbal_link' 

# ===============================================

class GeometryUtils:
    @staticmethod
    def quat_to_mat(q):
        """四元数 (x, y, z, w) 转 3x3 旋转矩阵"""
        x, y, z, w = q
        return np.array([
            [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w,     2*x*z + 2*y*w],
            [2*x*y + 2*z*w,     1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w,     2*y*z + 2*x*w,     1 - 2*x*x - 2*y*y]
        ])

    @staticmethod
    def transform_point(point_cam, R, t):
        """将点从相机系转到目标系 P_target = R * P_cam + t"""
        return np.dot(R, point_cam) + t

    @staticmethod
    def ray_plane_intersection(ray_origin, ray_dir, plane_normal, plane_point):
        denom = np.dot(plane_normal, ray_dir)
        if abs(denom) < 1e-6: return None
        t_dist = np.dot(plane_normal, (plane_point - ray_origin)) / denom
        if t_dist < 0: return None
        return ray_origin + ray_dir * t_dist

    @staticmethod
    def fit_line_3d(points):
        pts = np.array(points)
        mean_pt = np.mean(pts, axis=0)
        centered = pts - mean_pt
        U, S, Vt = np.linalg.svd(centered)
        direction = Vt[0] # 第一主成分
        return mean_pt, direction

class RosWorker(QThread):
    image_signal = pyqtSignal(np.ndarray, str) # image, frame_id
    info_signal = pyqtSignal(np.ndarray, np.ndarray)
    tf_signal = pyqtSignal(bool, object, object) # is_ok, R, t

    def __init__(self):
        super().__init__()
        self.active = True

    def run(self):
        rclpy.init(args=None)
        node = Node('auto_laser_calib_node')
        
        bridge = CvBridge()
        tf_buffer = Buffer()
        tf_listener = TransformListener(tf_buffer, node)

        def img_cb(msg):
            try:
                cv_img = bridge.imgmsg_to_cv2(msg, "bgr8")
                # 触发 TF 查询: 从 Camera (msg frame) -> Target Frame (gimbal_link)
                self.query_tf(tf_buffer, msg.header.frame_id)
                self.image_signal.emit(cv_img, msg.header.frame_id)
            except Exception as e:
                pass

        def info_cb(msg):
            K = np.array(msg.k).reshape(3, 3)
            D = np.array(msg.d)
            self.info_signal.emit(K, D)

        node.create_subscription(Image, IMAGE_TOPIC, img_cb, 10)
        node.create_subscription(CameraInfo, INFO_TOPIC, info_cb, 10)

        while rclpy.ok() and self.active:
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.01)
        
        node.destroy_node()
        rclpy.shutdown()

    def query_tf(self, buffer, src_frame):
        try:
            # lookup_transform(target, source) -> 获取 source 在 target 下的位姿
            # 即 T_target_source
            t = buffer.lookup_transform(TARGET_FRAME, src_frame, rclpy.time.Time())
            
            trans = t.transform.translation
            rot = t.transform.rotation
            
            tr = np.array([trans.x, trans.y, trans.z])
            q = [rot.x, rot.y, rot.z, rot.w]
            R = GeometryUtils.quat_to_mat(q)
            
            self.tf_signal.emit(True, R, tr)
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.tf_signal.emit(False, None, None)

    def stop(self):
        self.active = False
        self.wait()

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"自动激光标定工具 (Target: {TARGET_FRAME})")
        self.resize(1200, 900)

        # 数据
        self.camera_matrix = None
        self.dist_coeffs = None
        self.current_frame = None
        self.tf_ok = False
        self.current_R = None # R_target_cam
        self.current_t = None # t_target_cam
        
        self.points_3d_target = [] # 最终采集的点 (在 Target 系下)
        
        # 标定板物体坐标
        self.objp = np.zeros((BOARD_ROWS * BOARD_COLS, 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2)
        self.objp *= SQUARE_SIZE

        # HSV 初始值 (红)
        self.h_min, self.h_max = 0, 180
        self.s_min, self.s_max = 80, 255
        self.v_min, self.v_max = 180, 255

        self.setup_ui()
        self.start_ros()

    def setup_ui(self):
        main = QWidget()
        self.setCentralWidget(main)
        layout = QHBoxLayout(main)

        # 左侧
        left = QVBoxLayout()
        self.lbl_img = QLabel("等待图像...")
        self.lbl_img.setAlignment(Qt.AlignCenter)
        self.lbl_img.setStyleSheet("background: #000; color: #fff;")
        self.lbl_img.setMinimumSize(640, 480)
        left.addWidget(self.lbl_img)
        
        self.chk_mask = QCheckBox("显示二值化掩膜 (调试激光)")
        self.lbl_tf = QLabel("TF状态: 等待中...")
        self.lbl_tf.setStyleSheet("color: orange; font-weight: bold; font-size: 14px;")
        
        left.addWidget(self.chk_mask)
        left.addWidget(self.lbl_tf)
        layout.addLayout(left, 2)

        # 右侧
        right = QVBoxLayout()
        
        # HSV Group
        grp_hsv = QGroupBox("激光 HSV 阈值")
        v_hsv = QVBoxLayout()
        self.sl_v_min = self.create_slider("V Min (亮度)", 0, 255, self.v_min, v_hsv)
        self.sl_s_min = self.create_slider("S Min (饱和度)", 0, 255, self.s_min, v_hsv)
        grp_hsv.setLayout(v_hsv)
        right.addWidget(grp_hsv)

        # List
        self.list_pts = QListWidget()
        right.addWidget(self.list_pts)

        # Buttons
        self.btn_cap = QPushButton("采集点 (Space)")
        self.btn_cap.clicked.connect(self.capture_point)
        self.btn_cap.setShortcut("Space")
        self.btn_cap.setStyleSheet("background: #4CAF50; color: white; padding: 10px;")
        
        self.btn_calc = QPushButton("计算拟合 (Enter)")
        self.btn_calc.clicked.connect(self.calculate_line)
        self.btn_calc.setShortcut("Return")
        self.btn_calc.setStyleSheet("background: #2196F3; color: white; padding: 10px;")

        self.btn_del = QPushButton("删除误差最大点 (Del)")
        self.btn_del.clicked.connect(self.delete_outlier)
        self.btn_del.setShortcut("Delete")

        right.addWidget(self.btn_cap)
        right.addWidget(self.btn_calc)
        right.addWidget(self.btn_del)
        layout.addLayout(right, 1)

    def create_slider(self, label, min_v, max_v, init_v, layout):
        l = QLabel(f"{label}: {init_v}")
        s = QSlider(Qt.Horizontal)
        s.setRange(min_v, max_v)
        s.setValue(init_v)
        s.valueChanged.connect(lambda v: self.update_slider(s, l, label, v))
        layout.addWidget(l)
        layout.addWidget(s)
        return s

    def update_slider(self, s, l, txt, v):
        l.setText(f"{txt}: {v}")
        if "V Min" in txt: self.v_min = v
        if "S Min" in txt: self.s_min = v

    def start_ros(self):
        self.worker = RosWorker()
        self.worker.image_signal.connect(self.update_image)
        self.worker.info_signal.connect(self.update_info)
        self.worker.tf_signal.connect(self.update_tf)
        self.worker.start()

    def update_info(self, K, D):
        if self.camera_matrix is None:
            self.camera_matrix = K
            self.dist_coeffs = D

    def update_tf(self, ok, R, t):
        self.tf_ok = ok
        if ok:
            self.current_R = R
            self.current_t = t
            self.lbl_tf.setText(f"TF状态: 正常 ({TARGET_FRAME} <-> Camera)")
            self.lbl_tf.setStyleSheet("color: #00FF00; font-weight: bold;")
        else:
            self.lbl_tf.setText(f"TF状态: 失败 (找不到变换)")
            self.lbl_tf.setStyleSheet("color: red; font-weight: bold;")

    def update_image(self, cv_img, frame_id):
        self.current_frame = cv_img.copy()
        vis_img = cv_img.copy()
        
        # 1. 激光提取
        hsv = cv2.cvtColor(cv_img, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, np.array([0, self.s_min, self.v_min]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([170, self.s_min, self.v_min]), np.array([180, 255, 255]))
        mask = mask1 + mask2
        
        laser_uv = None
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            M = cv2.moments(c)
            if M["m00"] > 0:
                cx, cy = int(M["m10"]/M["m00"]), int(M["m01"]/M["m00"])
                laser_uv = (cx, cy)
                cv2.circle(vis_img, (cx, cy), 8, (0, 0, 255), 2)

        # 2. 标定板与计算
        self.curr_pt_target = None
        if self.camera_matrix is not None and self.tf_ok and laser_uv:
            gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(gray, (BOARD_COLS, BOARD_ROWS), None)
            if ret:
                cv2.drawChessboardCorners(vis_img, (BOARD_COLS, BOARD_ROWS), corners, ret)
                success, rvec, tvec = cv2.solvePnP(self.objp, corners, self.camera_matrix, self.dist_coeffs)
                
                if success:
                    # 画轴
                    cv2.drawFrameAxes(vis_img, self.camera_matrix, self.dist_coeffs, rvec, tvec, SQUARE_SIZE*3, 3)
                    
                    # === 核心解算 ===
                    # A. 标定板在相机坐标系下的平面
                    # 标定板系Z轴是法向量。旋转矩阵R的第三列即Z轴方向。
                    R_board, _ = cv2.Rodrigues(rvec)
                    plane_n_cam = R_board[:, 2] # 法向量 (Camera Frame)
                    plane_p_cam = tvec.flatten() # 平面上一点 (Camera Frame)
                    
                    # B. 激光在相机坐标系下的射线
                    fx, fy = self.camera_matrix[0,0], self.camera_matrix[1,1]
                    cx, cy = self.camera_matrix[0,2], self.camera_matrix[1,2]
                    vec_x = (laser_uv[0] - cx) / fx
                    vec_y = (laser_uv[1] - cy) / fy
                    ray_dir_cam = np.array([vec_x, vec_y, 1.0])
                    ray_dir_cam /= np.linalg.norm(ray_dir_cam)
                    
                    # C. 求交点 (Camera Frame)
                    p_cam = GeometryUtils.ray_plane_intersection(np.zeros(3), ray_dir_cam, plane_n_cam, plane_p_cam)
                    
                    if p_cam is not None:
                        # D. 转换到 Target Frame (Gimbal Link)
                        # P_target = R_tf * P_cam + t_tf
                        p_target = GeometryUtils.transform_point(p_cam, self.current_R, self.current_t)
                        self.curr_pt_target = p_target
                        
                        msg = f"3D (Gimbal): {p_target.round(3)}"
                        cv2.putText(vis_img, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        # 显示
        if self.chk_mask.isChecked():
            vis_img = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            
        h, w, c = vis_img.shape
        q_img = QImage(vis_img.data, w, h, 3*w, QImage.Format_RGB888).rgbSwapped()
        self.lbl_img.setPixmap(QPixmap.fromImage(q_img).scaled(self.lbl_img.size(), Qt.KeepAspectRatio))

    def capture_point(self):
        if not self.tf_ok:
            QMessageBox.warning(self, "警告", "TF 数据无效，无法转换坐标系！")
            return
        if self.curr_pt_target is not None:
            self.points_3d_target.append(self.curr_pt_target)
            p = self.curr_pt_target
            self.list_pts.addItem(f"Pt: [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}]")
        else:
            QMessageBox.warning(self, "无效", "未检测到激光交点")

    def calculate_line(self):
        if len(self.points_3d_target) < 3:
            QMessageBox.warning(self, "提示", "点数不足 (至少3个)")
            return
        
        origin, direction = GeometryUtils.fit_line_3d(self.points_3d_target)
        
        # 算误差
        errors = []
        for p in self.points_3d_target:
            vec = p - origin
            dist = np.linalg.norm(np.cross(vec, direction))
            errors.append(dist)
        
        self.last_errors = errors
        max_err_mm = np.max(errors) * 1000
        mean_err_mm = np.mean(errors) * 1000
        
        res = (f"=== 标定结果 ({TARGET_FRAME}) ===\n\n"
               f"Origin:\n{origin}\n\n"
               f"Direction:\n{direction}\n\n"
               f"误差: Mean={mean_err_mm:.2f}mm, Max={max_err_mm:.2f}mm")
        
        QMessageBox.information(self, "结果", res)
        print(res) # 方便复制

    def delete_outlier(self):
        if self.points_3d_target and hasattr(self, 'last_errors'):
            idx = np.argmax(self.last_errors)
            self.points_3d_target.pop(idx)
            self.list_pts.takeItem(idx)
            if len(self.points_3d_target) >=3:
                self.calculate_line()

    def closeEvent(self, e):
        self.worker.stop()

if __name__ == '__main__':
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())