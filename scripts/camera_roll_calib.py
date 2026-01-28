#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import numpy as np
import cv2

# ROS 2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# PyQt5
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QMessageBox, QDialog)
from PyQt5.QtCore import QThread, pyqtSignal, Qt, QPoint
from PyQt5.QtGui import QImage, QPixmap, QPainter, QPen, QCursor, QColor

# ==========================================
# 放大镜悬浮窗 (复用之前的逻辑)
# ==========================================
class ZoomWindow(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowFlags(Qt.ToolTip | Qt.FramelessWindowHint)
        self.resize(300, 300)
        self.img_label = QLabel(self)
        self.img_label.setGeometry(0, 0, 300, 300)
        self.img_label.setStyleSheet("border: 2px solid #FF00FF;") # 洋红色边框区分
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
            # 画个十字准星方便对准
            painter.setPen(QPen(Qt.green, 1))
            w, h = self.width(), self.height()
            painter.drawLine(w//2, 0, w//2, h)
            painter.drawLine(0, h//2, w, h//2)
            painter.end()

# ==========================================
# 可交互的图像显示控件
# ==========================================
class InteractiveLabel(QLabel):
    # 信号：点击了坐标 (x, y)
    point_clicked = pyqtSignal(int, int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.zoom_win = ZoomWindow(self)
        self.curr_pixmap = None
        self.setMouseTracking(True)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("background: #000;")
        self.setMinimumSize(640, 480)

    def set_image(self, cv_img):
        h, w, c = cv_img.shape
        bytes_per_line = 3 * w
        q_img = QImage(cv_img.data, w, h, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
        self.curr_pixmap = QPixmap.fromImage(q_img)
        self.setPixmap(self.curr_pixmap.scaled(self.size(), Qt.KeepAspectRatio))

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton:
            self.zoom_win.show()
            self._update_zoom_pos(event)
        elif event.button() == Qt.LeftButton:
            # 左键点击选点
            if self.curr_pixmap:
                real_x, real_y = self._get_real_coords(event.pos())
                self.point_clicked.emit(int(real_x), int(real_y))

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.RightButton:
            self.zoom_win.hide()

    def mouseMoveEvent(self, event):
        if self.zoom_win.isVisible():
            self._update_zoom_pos(event)

    def _update_zoom_pos(self, event):
        global_pos = self.mapToGlobal(event.pos())
        self.zoom_win.move(global_pos.x() + 20, global_pos.y() + 20)
        if self.curr_pixmap:
            real_x, real_y = self._get_real_coords(event.pos())
            self.zoom_win.update_zoom(self.curr_pixmap, real_x, real_y)

    def _get_real_coords(self, local_pos):
        # 计算鼠标在控件上的相对位置，映射回原始图像坐标
        # 注意：这里假设保持比例缩放，需要计算 padding
        if not self.curr_pixmap: return 0, 0
        
        lbl_w, lbl_h = self.width(), self.height()
        pm_w, pm_h = self.curr_pixmap.width(), self.curr_pixmap.height()
        
        scaled_pm = self.curr_pixmap.scaled(self.size(), Qt.KeepAspectRatio)
        sc_w, sc_h = scaled_pm.width(), scaled_pm.height()
        
        # 计算黑边偏移
        off_x = (lbl_w - sc_w) / 2
        off_y = (lbl_h - sc_h) / 2
        
        # 鼠标相对于图片显示的坐标
        rel_x = local_pos.x() - off_x
        rel_y = local_pos.y() - off_y
        
        # 映射回原图
        real_x = rel_x * (pm_w / sc_w)
        real_y = rel_y * (pm_h / sc_h)
        
        return real_x, real_y

# ==========================================
# ROS 线程
# ==========================================
class RosWorker(QThread):
    image_signal = pyqtSignal(np.ndarray)

    def run(self):
        rclpy.init(args=None)
        node = Node('roll_calib_node')
        from cv_bridge import CvBridge
        bridge = CvBridge()

        # 使用 sensor_data QoS 以获得更低延迟
        node.create_subscription(Image, '/image_raw', 
                                 lambda msg: self.img_cb(msg, bridge), 
                                 qos_profile_sensor_data)
        
        node.create_subscription(Image, '/camera_info', lambda x: None, qos_profile_sensor_data) # 占位，防止未订阅警告

        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()

    def img_cb(self, msg, bridge):
        try:
            cv_img = bridge.imgmsg_to_cv2(msg, "bgr8")
            self.image_signal.emit(cv_img)
        except: pass

# ==========================================
# 主窗口
# ==========================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("相机 Roll 轴标定工具 (右键放大，左键标点)")
        self.resize(1000, 700)
        
        self.pt1 = None # (x, y) 左边点
        self.pt2 = None # (x, y) 右边点
        self.curr_img = None
        
        self.setup_ui()
        self.worker = RosWorker()
        self.worker.image_signal.connect(self.update_img)
        self.worker.start()

    def setup_ui(self):
        w = QWidget()
        self.setCentralWidget(w)
        layout = QHBoxLayout(w)

        # 左侧图像
        self.lbl_display = InteractiveLabel()
        self.lbl_display.point_clicked.connect(self.handle_click)
        layout.addWidget(self.lbl_display, 3)

        # 右侧控制
        right = QVBoxLayout()
        
        self.lbl_guide = QLabel(
            "【标定步骤】\n\n"
            "1. 在 20m 外找一个清晰特征点\n"
            "2. 只转动 Yaw 轴，将点移到画面最左侧\n"
            "3. 右键放大，左键点击该点 -> 标记点 A\n"
            "4. 只转动 Yaw 轴，将点移到画面最右侧\n"
            "5. 右键放大，左键点击该点 -> 标记点 B\n"
            "6. 点击计算"
        )
        self.lbl_guide.setWordWrap(True)
        self.lbl_guide.setStyleSheet("font-size: 14px; color: #333; padding: 10px; background: #EEE;")
        right.addWidget(self.lbl_guide)
        
        right.addSpacing(20)

        self.lbl_pt1 = QLabel("点 A (左): 未标记")
        self.lbl_pt2 = QLabel("点 B (右): 未标记")
        self.lbl_pt1.setStyleSheet("color: blue; font-weight: bold;")
        self.lbl_pt2.setStyleSheet("color: red; font-weight: bold;")
        right.addWidget(self.lbl_pt1)
        right.addWidget(self.lbl_pt2)

        right.addSpacing(20)

        btn_reset = QPushButton("重置所有点")
        btn_reset.clicked.connect(self.reset_points)
        right.addWidget(btn_reset)

        btn_calc = QPushButton("计算 Roll 补偿")
        btn_calc.clicked.connect(self.calculate)
        btn_calc.setStyleSheet("background: #4CAF50; color: white; font-weight: bold; font-size: 16px; padding: 15px;")
        right.addWidget(btn_calc)

        self.lbl_res = QLabel("等待计算...")
        self.lbl_res.setWordWrap(True)
        self.lbl_res.setStyleSheet("background: #FFF3E0; border: 1px solid orange; padding: 5px;")
        self.lbl_res.setTextInteractionFlags(Qt.TextSelectableByMouse)
        right.addWidget(self.lbl_res)

        right.addStretch()
        layout.addLayout(right, 1)

    def update_img(self, cv_img):
        self.curr_img = cv_img.copy()
        vis_img = cv_img.copy()
        
        # 绘制标记点
        if self.pt1:
            cv2.circle(vis_img, self.pt1, 5, (255, 0, 0), -1) # 蓝色
            cv2.putText(vis_img, "A", (self.pt1[0]+10, self.pt1[1]), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,0,0), 2)
        
        if self.pt2:
            cv2.circle(vis_img, self.pt2, 5, (0, 0, 255), -1) # 红色
            cv2.putText(vis_img, "B", (self.pt2[0]+10, self.pt2[1]), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,0,255), 2)

        # 如果两点都有，画连线
        if self.pt1 and self.pt2:
            cv2.line(vis_img, self.pt1, self.pt2, (0, 255, 0), 2)

        self.lbl_display.set_image(vis_img)

    def handle_click(self, x, y):
        # 简单的状态机：没有A就标A，有了A就标B
        if self.pt1 is None:
            self.pt1 = (x, y)
            self.lbl_pt1.setText(f"点 A (左): {x}, {y}")
        elif self.pt2 is None:
            self.pt2 = (x, y)
            self.lbl_pt2.setText(f"点 B (右): {x}, {y}")
        else:
            # 两个都满了，循环覆盖B？或者提示重置
            reply = QMessageBox.question(self, "覆盖", "已标记两点，是否用新点覆盖点 B？", 
                                         QMessageBox.Yes | QMessageBox.No)
            if reply == QMessageBox.Yes:
                self.pt2 = (x, y)
                self.lbl_pt2.setText(f"点 B (右): {x}, {y}")

    def reset_points(self):
        self.pt1 = None
        self.pt2 = None
        self.lbl_pt1.setText("点 A (左): 未标记")
        self.lbl_pt2.setText("点 B (右): 未标记")
        self.lbl_res.setText("等待计算...")

    def calculate(self):
        if not self.pt1 or not self.pt2:
            QMessageBox.warning(self, "错误", "请先标记两个点")
            return
        
        # 计算斜率
        # 图像坐标系: x向右, y向下
        x1, y1 = self.pt1
        x2, y2 = self.pt2
        
        dx = x2 - x1
        dy = y2 - y1
        
        if abs(dx) < 10:
            QMessageBox.warning(self, "错误", "两个点的水平距离太近，误差会很大！\n请转动 Yaw 轴跨越整个画面。")
            return

        # 计算角度 (弧度)
        angle_rad = math.atan2(dy, dx)
        angle_deg = math.degrees(angle_rad)
        
        # 判断方向
        # 如果从左到右 (dx>0)，y 变大了 (向下, dy>0)，说明是顺时针倾斜 (Slope > 0)
        # 此时相机相对于云台是顺时针歪了。
        # 要补偿回去，通常 rpy 中的 roll 需要反向？
        # 一般 URDF 中 rpy 是 child frame 相对于 parent 的旋转。
        # 如果相机顺时针歪了，说明 camera frame 的 x 轴不是水平的。
        
        # 建议直接输出原始值和 yaml 建议值
        
        res_text = (
            f"=== 标定结果 ===\n"
            f"像素高差 (dy): {dy} px\n"
            f"水平跨度 (dx): {dx} px\n"
            f"检测斜率角: {angle_deg:.4f}° ({angle_rad:.5f} rad)\n\n"
            "【建议配置】\n"
            "将此值填入 gimbal2camera 的 rpy 第一位 (Roll):\n"
            "--------------------------\n"
            "gimbal2camera:\n"
            f"  rpy: \"{angle_rad:.5f}  0.0  0.0\"\n"
            "--------------------------\n"
            "注意: 如果填入后发现歪得更厉害了，请尝试改成负值: \n"
            f"  rpy: \"{-angle_rad:.5f}  0.0  0.0\""
        )
        
        self.lbl_res.setText(res_text)
        print("\n" + res_text)

    def closeEvent(self, e):
        # 强行杀掉线程退出
        self.worker.terminate() 

if __name__ == '__main__':
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())