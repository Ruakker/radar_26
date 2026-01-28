#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import yaml
import time
import math
import numpy as np
import cv2

# ROS 2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory

# PyQt5
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QGroupBox, QMessageBox, QDialog)
from PyQt5.QtCore import QThread, pyqtSignal, Qt, QPoint
from PyQt5.QtGui import QImage, QPixmap, QPainter, QPen, QCursor

# ==========================================
# 放大镜窗口类 (保持不变)
# ==========================================
class ZoomWindow(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowFlags(Qt.ToolTip | Qt.FramelessWindowHint)
        self.resize(300, 300)
        self.img_label = QLabel(self)
        self.img_label.setGeometry(0, 0, 300, 300)
        self.img_label.setStyleSheet("border: 2px solid #00FFFF;") # 青色边框
        self.scaled_pixmap = None

    def update_zoom(self, full_pixmap, center_x, center_y, zoom_factor=4.0):
        if not full_pixmap: return
        crop_w = self.width() / zoom_factor
        crop_h = self.height() / zoom_factor
        
        x = center_x - crop_w / 2
        y = center_y - crop_h / 2
        
        cropped = full_pixmap.copy(int(x), int(y), int(crop_w), int(crop_h))
        self.scaled_pixmap = cropped.scaled(self.size(), Qt.KeepAspectRatio)
        self.img_label.setPixmap(self.scaled_pixmap)

    def paintEvent(self, event):
        if self.scaled_pixmap:
            super().paintEvent(event)
            painter = QPainter(self.img_label.pixmap())
            # 放大镜里也画个中心辅助线
            painter.setPen(QPen(Qt.green, 1))
            w, h = self.width(), self.height()
            painter.drawLine(w//2, 0, w//2, h)
            painter.drawLine(0, h//2, w, h//2)
            painter.end()

# ==========================================
# 可点击/放大的图像 Label
# ==========================================
class ClickableLabel(QLabel):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.zoom_win = ZoomWindow(self)
        self.curr_pixmap = None

    def setPixmap(self, pixmap):
        super().setPixmap(pixmap)
        self.curr_pixmap = pixmap
        if self.zoom_win.isVisible() and self.curr_pixmap:
            self.update_zoom_view(QCursor.pos())

    def update_zoom_view(self, global_pos):
        local_pos = self.mapFromGlobal(global_pos)
        if self.pixmap().width() > 0:
            scale_x = self.curr_pixmap.width() / self.width()
            scale_y = self.curr_pixmap.height() / self.height()
            real_x = local_pos.x() * scale_x
            real_y = local_pos.y() * scale_y
            self.zoom_win.update_zoom(self.curr_pixmap, real_x, real_y)

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton:
            self.zoom_win.show()
            self._move_zoom_win(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.RightButton:
            self.zoom_win.hide()
            
    def mouseMoveEvent(self, event):
        if self.zoom_win.isVisible() and self.curr_pixmap:
            self._move_zoom_win(event)
            self.update_zoom_view(event.globalPos())

    def _move_zoom_win(self, event):
        global_pos = self.mapToGlobal(event.pos())
        self.zoom_win.move(global_pos.x() + 20, global_pos.y() + 20)

# ==========================================
# 辅助函数
# ==========================================
def load_robot_params():
    try:
        config_dir = get_package_share_directory('aerial_locker')
        params_path = os.path.join(config_dir, 'config', 'robot_description_params.yaml')
        with open(params_path, 'r') as f:
            data = yaml.safe_load(f)
        def parse(s): return list(map(float, s.replace('"','').replace("'", "").split()))
        return parse(data['gimbal2camera']['xyz']), parse(data['gimbal2gun']['xyz'])
    except:
        return [0,0,0], [0,0,0]

def euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = math.atan2(t0, t1)
    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch_y = math.asin(t2)
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)
    return roll_x, pitch_y, yaw_z

# ==========================================
# ROS 线程
# ==========================================
class RosWorker(QThread):
    image_signal = pyqtSignal(np.ndarray)
    info_signal = pyqtSignal(float, float) # cx, cy
    tf_signal = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.active = True

    def run(self):
        rclpy.init(args=None)
        node = Node('auto_calib_tool_node')
        bridge = CvBridge()
        tf_buffer = Buffer()
        TransformListener(tf_buffer, node)

        # 图像订阅
        node.create_subscription(Image, '/image_raw', 
                                 lambda msg: self.img_cb(msg, bridge), 
                                 qos_profile_sensor_data)
        
        # 内参订阅
        node.create_subscription(CameraInfo, '/camera_info', 
                                 self.info_cb, 
                                 qos_profile_sensor_data)

        while rclpy.ok() and self.active:
            rclpy.spin_once(node, timeout_sec=0.01)
            try:
                t = tf_buffer.lookup_transform('odom', 'gimbal_link', rclpy.time.Time())
                q = t.transform.rotation
                r, p, y = euler_from_quaternion(q.x, q.y, q.z, q.w)
                self.tf_signal.emit(math.degrees(y), math.degrees(p))
            except: pass
            time.sleep(0.01)
        node.destroy_node()
        rclpy.shutdown()

    def img_cb(self, msg, bridge):
        try: 
            self.image_signal.emit(bridge.imgmsg_to_cv2(msg, "bgr8"))
        except: pass

    def info_cb(self, msg):
        # K = [fx, 0, cx, 0, fy, cy, ...]
        self.info_signal.emit(msg.k[2], msg.k[5])

    def stop(self):
        self.active = False
        self.wait()

# ==========================================
# 主窗口
# ==========================================
class MainWindow(QMainWindow):
    def __init__(self, cam_xyz, gun_xyz):
        super().__init__()
        self.setWindowTitle("云台标定 V3 (Yaw/Pitch 对准)")
        self.resize(900, 600)
        self.cam_xyz = cam_xyz
        self.gun_xyz = gun_xyz
        
        # 记录数据
        self.record_cam = None
        self.record_gun = None
        self.opt_cx = None
        self.opt_cy = None
        self.curr_y = 0
        self.curr_p = 0
        
        self.init_ui()
        self.start_ros()

    def init_ui(self):
        w = QWidget()
        self.setCentralWidget(w)
        layout = QHBoxLayout(w)

        # 左侧: 图像 (支持右键放大)
        self.lbl_video = ClickableLabel()
        self.lbl_video.setAlignment(Qt.AlignCenter)
        self.lbl_video.setStyleSheet("background: #000;")
        self.lbl_video.setMinimumSize(640, 480)
        self.lbl_video.setMouseTracking(True)
        layout.addWidget(self.lbl_video, 2)

        # 右侧: 控制
        right = QVBoxLayout()
        
        # 实时电机角度
        self.lbl_motor = QLabel("电机: --")
        self.lbl_motor.setStyleSheet("font-size: 18px; font-weight: bold; color: blue;")
        right.addWidget(self.lbl_motor)

        # 提示信息
        self.lbl_hint = QLabel(
            "【操作步骤】\n"
            "1. 对准画面中心的青色十字丝\n"
            "   (右键长按可放大)\n"
            "2. 记录相机角度\n"
            "3. 对准激光红点\n"
            "4. 记录激光角度\n"
            "5. 计算"
        )
        self.lbl_hint.setStyleSheet("color: gray; padding: 5px;")
        right.addWidget(self.lbl_hint)

        # 按钮
        btn1 = QPushButton("1. 相机光心对准")
        btn1.clicked.connect(lambda: self.record('cam'))
        btn1.setMinimumHeight(45)
        self.lbl_res1 = QLabel("未记录")
        self.lbl_res1.setStyleSheet("color: gray;")

        btn2 = QPushButton("2. 激光对准")
        btn2.clicked.connect(lambda: self.record('gun'))
        btn2.setMinimumHeight(45)
        self.lbl_res2 = QLabel("未记录")
        self.lbl_res2.setStyleSheet("color: gray;")

        btn_calc = QPushButton("计算补偿")
        btn_calc.clicked.connect(self.calculate)
        btn_calc.setStyleSheet("background: #4CAF50; color: white; font-weight: bold;")
        btn_calc.setMinimumHeight(60)

        right.addWidget(btn1)
        right.addWidget(self.lbl_res1)
        right.addSpacing(10)
        right.addWidget(btn2)
        right.addWidget(self.lbl_res2)
        right.addSpacing(20)
        right.addWidget(btn_calc)
        
        # 结果显示
        self.lbl_final = QLabel("等待计算...")
        self.lbl_final.setStyleSheet("font-size: 13px; background: #EEE; padding: 10px; border: 1px solid #CCC;")
        self.lbl_final.setTextInteractionFlags(Qt.TextSelectableByMouse)
        right.addWidget(self.lbl_final)
        
        right.addStretch()
        layout.addLayout(right, 1)

    def start_ros(self):
        self.worker = RosWorker()
        self.worker.image_signal.connect(self.update_img)
        self.worker.info_signal.connect(lambda x,y: setattr(self, 'opt_cx', int(x)) or setattr(self, 'opt_cy', int(y)))
        self.worker.tf_signal.connect(self.update_tf)
        self.worker.start()

    def update_tf(self, y, p):
        self.curr_y, self.curr_p = y, p
        self.lbl_motor.setText(f"Yaw: {y:.2f}°\nPitch: {p:.2f}°")

    def update_img(self, cv_img):
        # 绘制光心 (青色, 镂空十字)
        if self.opt_cx is not None:
            cx, cy = self.opt_cx, self.opt_cy
            color = (255, 255, 0) # 青色 (BGR)
            gap = 5
            length = 30
            
            # 画十字
            cv2.line(cv_img, (cx - length, cy), (cx - gap, cy), color, 2)
            cv2.line(cv_img, (cx + gap, cy), (cx + length, cy), color, 2)
            cv2.line(cv_img, (cx, cy - length), (cx, cy - gap), color, 2)
            cv2.line(cv_img, (cx, cy + gap), (cx, cy + length), color, 2)
        
        # 显示
        h, w, c = cv_img.shape
        bytes_per_line = 3 * w
        q_img = QImage(cv_img.data, w, h, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
        self.lbl_video.setPixmap(QPixmap.fromImage(q_img).scaled(self.lbl_video.size(), Qt.KeepAspectRatio))

    def record(self, target):
        val = (self.curr_y, self.curr_p)
        if target == 'cam':
            self.record_cam = val
            self.lbl_res1.setText(f"记录: {val[0]:.2f}, {val[1]:.2f}")
            self.lbl_res1.setStyleSheet("color: green; font-weight: bold;")
        else:
            self.record_gun = val
            self.lbl_res2.setText(f"记录: {val[0]:.2f}, {val[1]:.2f}")
            self.lbl_res2.setStyleSheet("color: green; font-weight: bold;")

    def calculate(self):
        if not self.record_cam or not self.record_gun: 
            QMessageBox.warning(self, "提示", "请先记录两个角度")
            return

        # 算法: 
        # dAngle = Angle_Gun - Angle_Cam
        # 如果 dYaw > 0，说明激光对准时的Yaw比相机大，说明激光偏左(正向)，需要补偿正向角度。
        
        dy_deg = self.record_gun[0] - self.record_cam[0]
        dp_deg = self.record_gun[1] - self.record_cam[1]
        
        dy_rad = math.radians(dy_deg)
        dp_rad = math.radians(dp_deg)

        res = (
            "gimbal2gun:\n"
            f"  xyz: \"{self.gun_xyz[0]} {self.gun_xyz[1]} {self.gun_xyz[2]}\"\n"
            f"  rpy: \"0.0  {dp_rad:.5f}  {dy_rad:.5f}\""
        )
        self.lbl_final.setText(res)
        print("\n" + res)

    def closeEvent(self, e):
        self.worker.stop()

if __name__ == '__main__':
    try:
        cam, gun = load_robot_params()
    except:
        cam, gun = [0,0,0], [0,0,0]
        print("警告: 配置文件读取失败，使用默认值")

    app = QApplication(sys.argv)
    win = MainWindow(cam, gun)
    win.show()
    sys.exit(app.exec_())