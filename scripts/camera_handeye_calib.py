#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import math
import numpy as np
import cv2
import transforms3d as t3d

# ROS 2 Imports
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import Buffer, TransformListener, TransformException

# PyQt5 Imports
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QTextEdit, QSplitter,
                             QTableWidget, QTableWidgetItem, QHeaderView, QFrame,
                             QCheckBox, QMessageBox, QAbstractItemView, QGroupBox)
from PyQt5.QtCore import Qt, pyqtSlot, QThread, QObject, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap, QColor, QFont, QIcon

# ================= 用户配置区域 =================
CONFIG = {
    "camera_topic": "/image_raw",       # 相机图像话题
    "camera_info_topic": "/camera_info", # 相机内参话题
    "base_frame": "odom",               # 基座 Frame
    "eef_frame": "gimbal_link",         # 末端 Frame (云台)
    "board_size": (9, 6),              # 内部角点数 (列, 行)
    "square_size": 0.0292,              # 棋盘格方块边长 (单位: 米)
}
# ============================================

# --- 样式表 (Dark Theme) ---
STYLESHEET = """
QMainWindow {
    background-color: #1e1e1e;
}
QWidget {
    background-color: #1e1e1e;
    color: #d4d4d4;
    font-family: "Segoe UI", "Microsoft YaHei", sans-serif;
    font-size: 10pt;
}
QGroupBox {
    border: 1px solid #3e3e3e;
    border-radius: 5px;
    margin-top: 10px;
    font-weight: bold;
    color: #61afef;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 0 5px;
}
QPushButton {
    background-color: #0e639c;
    color: white;
    border: none;
    padding: 8px 16px;
    border-radius: 4px;
    font-weight: bold;
}
QPushButton:hover {
    background-color: #1177bb;
}
QPushButton:pressed {
    background-color: #094770;
}
QPushButton#btn_delete {
    background-color: #c93c3c;
}
QPushButton#btn_delete:hover {
    background-color: #e64a4a;
}
QTableWidget {
    background-color: #252526;
    border: 1px solid #3e3e3e;
    gridline-color: #3e3e3e;
    selection-background-color: #264f78;
}
QHeaderView::section {
    background-color: #333333;
    padding: 4px;
    border: 1px solid #3e3e3e;
    color: #cccccc;
}
QTextEdit {
    background-color: #1e1e1e;
    border: 1px solid #3e3e3e;
    color: #9cdcfe;
    font-family: "Consolas", "Courier New", monospace;
}
QLabel#img_label {
    border: 2px solid #333;
    background-color: #000;
}
"""

class Signaler(QObject):
    new_image_signal = pyqtSignal(np.ndarray)
    log_signal = pyqtSignal(str)
    update_table_signal = pyqtSignal()
    result_signal = pyqtSignal(dict)

class CalibrationNode(Node):
    def __init__(self, signaler):
        super().__init__('handeye_calib_node_pro')
        self.signaler = signaler
        
        self.camera_matrix = None
        self.dist_coeffs = None
        
        # 缓存最新的一帧原始图像
        self.latest_image = None
        
        # 样本列表
        self.samples = [] 
        self.sample_id_counter = 1
        
        # 3D Points
        self.objp = np.zeros((CONFIG["board_size"][0] * CONFIG["board_size"][1], 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:CONFIG["board_size"][0], 0:CONFIG["board_size"][1]].T.reshape(-1, 2)
        self.objp *= CONFIG["square_size"]

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, CONFIG["camera_topic"], self.image_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, CONFIG["camera_info_topic"], self.info_callback, qos_profile_sensor_data)
        
        self.signaler.log_signal.emit("[System] ROS 2 节点初始化完成")

    def info_callback(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.signaler.log_signal.emit(f"[Camera] 内参已获取 ({msg.width}x{msg.height})")

    def image_callback(self, msg):
        """
        回调函数只负责接收图像并更新缓存，不再做耗时的 CV 检测。
        平时 UI 显示的是流畅的原始图像。
        """
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.latest_image = cv_image
            # 直接发送原始图像用于显示
            self.signaler.new_image_signal.emit(cv_image)
        except CvBridgeError:
            pass

    def capture_sample(self):
        """
        点击【采集样本】时触发：
        1. 拿取当前最新的一帧图像
        2. 进行棋盘格检测
        3. 如果成功 -> 记录 TF，保存样本，并在 UI 上绘制一次带角点的图
        """
        if self.latest_image is None:
            return False, "未接收到图像数据"
        if self.camera_matrix is None:
            return False, "等待相机内参..."

        # 拷贝一份图像进行处理，避免影响原始缓存
        image_to_process = self.latest_image.copy()
        
        gray = cv2.cvtColor(image_to_process, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, CONFIG["board_size"], None)

        if not ret:
            return False, "未检测到棋盘格"

        # 亚像素角点优化
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), 
                                  (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        
        # PnP 求解
        _, rvec, tvec = cv2.solvePnP(self.objp, corners2, self.camera_matrix, self.dist_coeffs)
        
        # --- 1. 获取 TF (Hand/Gimbal) ---
        try:
            # 获取最近的 TF 变换
            trans = self.tf_buffer.lookup_transform(CONFIG["base_frame"], CONFIG["eef_frame"], rclpy.time.Time())
        except TransformException as e:
            return False, f"TF 异常: {e}"

        # --- 2. 绘制检测结果并更新 UI ---
        # 这一步是为了让用户确认刚才那一下确实检测到了，并看到坐标轴
        cv2.drawChessboardCorners(image_to_process, CONFIG["board_size"], corners2, ret)
        cv2.drawFrameAxes(image_to_process, self.camera_matrix, self.dist_coeffs, rvec, tvec, CONFIG["square_size"]*3)
        # 强制发送这张处理过的图给 UI (注：下一帧原始图像到来时会被覆盖，形成“闪现”确认效果)
        self.signaler.new_image_signal.emit(image_to_process)

        # --- 3. 保存数据 ---
        # Target -> Camera
        R_t2c, _ = cv2.Rodrigues(rvec)
        t_t2c = tvec

        # Base -> Gimbal
        t_g2b = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z]).reshape(3, 1)
        quat = [trans.transform.rotation.w, trans.transform.rotation.x, trans.transform.rotation.y, trans.transform.rotation.z]
        R_g2b = t3d.quaternions.quat2mat(quat)

        self.samples.append({
            'id': self.sample_id_counter,
            'R_g2b': R_g2b, 't_g2b': t_g2b,
            'R_t2c': R_t2c, 't_t2c': t_t2c,
            'valid': True, 'err_trans': 0.0
        })
        self.sample_id_counter += 1

        return True, "样本采集成功"

    def calculate(self):
        active_samples = [s for s in self.samples if s['valid']]
        if len(active_samples) < 5:
            return False, "有效样本不足 5 个"

        R_g2b_list = [s['R_g2b'] for s in active_samples]
        t_g2b_list = [s['t_g2b'] for s in active_samples]
        R_t2c_list = [s['R_t2c'] for s in active_samples]
        t_t2c_list = [s['t_t2c'] for s in active_samples]

        try:
            # 1. 求解 AX=XB
            R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
                R_g2b_list, t_g2b_list, R_t2c_list, t_t2c_list,
                method=cv2.CALIB_HAND_EYE_TSAI
            )
            
            # 2. 计算误差 (Consistency Error)
            T_hc = np.eye(4)
            T_hc[:3, :3] = R_cam2gripper
            T_hc[:3, 3] = t_cam2gripper.flatten()
            
            computed_board_positions = []
            
            for s in active_samples:
                T_bg = np.eye(4)
                T_bg[:3, :3] = s['R_g2b']
                T_bg[:3, 3] = s['t_g2b'].flatten()
                
                T_ct = np.eye(4)
                T_ct[:3, :3] = s['R_t2c']
                T_ct[:3, 3] = s['t_t2c'].flatten()
                
                # Base -> Board = Base -> Hand -> Camera -> Board
                T_bt = T_bg @ T_hc @ T_ct
                computed_board_positions.append(T_bt[:3, 3])
                
            avg_pos = np.mean(computed_board_positions, axis=0)
            
            # 更新误差
            for idx, s in enumerate(active_samples):
                pos = computed_board_positions[idx]
                err_trans = np.linalg.norm(pos - avg_pos)
                s['err_trans'] = err_trans * 1000.0 # mm
                
                # 同步回原始列表
                for original_s in self.samples:
                    if original_s['id'] == s['id']:
                        original_s['err_trans'] = s['err_trans']
                        break

            return True, {
                "R": R_cam2gripper,
                "t": t_cam2gripper,
                "count": len(active_samples)
            }
        except Exception as e:
            return False, str(e)

# 独立的 ROS 线程
class RosThread(QThread):
    def __init__(self, node):
        super().__init__()
        self.node = node
    def run(self):
        rclpy.spin(self.node)

# ================= GUI 主窗口 =================
class HandEyeGUI(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.init_ui()
        
        # 信号连接
        self.node.signaler.new_image_signal.connect(self.update_image)
        self.node.signaler.log_signal.connect(self.log)
        self.node.signaler.result_signal.connect(self.show_result)

    def init_ui(self):
        self.setWindowTitle("ROS 2 云台手眼标定工具 Pro (单帧触发版)")
        self.resize(1280, 800)
        self.setStyleSheet(STYLESHEET)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        # === 左侧面板：图像 ===
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0,0,0,0)
        
        self.img_label = QLabel()
        self.img_label.setObjectName("img_label")
        self.img_label.setAlignment(Qt.AlignCenter)
        self.img_label.setMinimumSize(640, 480)
        self.img_label.setSizePolicy(self.img_label.sizePolicy().Expanding, self.img_label.sizePolicy().Expanding)
        
        self.status_label = QLabel("正在显示实时画面 (点击采集时进行检测)")
        self.status_label.setStyleSheet("color: #aaa; padding: 5px;")
        
        left_layout.addWidget(self.img_label)
        left_layout.addWidget(self.status_label)

        # === 右侧面板：控制与数据 ===
        right_panel = QWidget()
        right_panel.setFixedWidth(450)
        right_layout = QVBoxLayout(right_panel)

        # 1. 操作区
        grp_ctrl = QGroupBox("控制面板")
        ctrl_layout = QVBoxLayout(grp_ctrl)
        
        btn_layout = QHBoxLayout()
        self.btn_capture = QPushButton("📸 采集样本 (Space)")
        self.btn_capture.setShortcut("Space")
        self.btn_capture.clicked.connect(self.on_capture)
        
        self.btn_calib = QPushButton("⚙️ 开始标定")
        self.btn_calib.clicked.connect(self.on_calibrate)
        
        btn_layout.addWidget(self.btn_capture)
        btn_layout.addWidget(self.btn_calib)
        
        ctrl_layout.addLayout(btn_layout)

        # 2. 数据列表 (Table)
        grp_data = QGroupBox("样本列表")
        data_layout = QVBoxLayout(grp_data)
        
        self.table = QTableWidget()
        self.table.setColumnCount(5)
        self.table.setHorizontalHeaderLabels(["ID", "XYZ(m)", "RPY(°)", "误差(mm)", "有效"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        
        self.btn_delete = QPushButton("🗑️ 删除选中 / 禁用高误差样本")
        self.btn_delete.setObjectName("btn_delete")
        self.btn_delete.clicked.connect(self.on_delete_selected)

        data_layout.addWidget(self.table)
        data_layout.addWidget(self.btn_delete)

        # 3. 日志区
        grp_log = QGroupBox("输出日志")
        log_layout = QVBoxLayout(grp_log)
        self.console = QTextEdit()
        self.console.setReadOnly(True)
        log_layout.addWidget(self.console)

        right_layout.addWidget(grp_ctrl)
        right_layout.addWidget(grp_data)
        right_layout.addWidget(grp_log)
        right_layout.setStretch(1, 2)

        # 分割
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setStretchFactor(0, 1)
        
        main_layout.addWidget(splitter)

    # --- 逻辑处理 ---

    @pyqtSlot(np.ndarray)
    def update_image(self, cv_img):
        rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qt_img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        pixmap = QPixmap.fromImage(qt_img)
        
        scaled_pixmap = pixmap.scaled(self.img_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.img_label.setPixmap(scaled_pixmap)
        
        # 移除之前的连续状态监测代码，因为现在只在采集时监测

    @pyqtSlot(str)
    def log(self, text):
        t = time.strftime("%H:%M:%S")
        self.console.append(f"[{t}] {text}")
        sb = self.console.verticalScrollBar()
        sb.setValue(sb.maximum())

    def on_capture(self):
        # 触发核心检测逻辑
        success, msg = self.node.capture_sample()
        
        if success:
            self.log(f"✅ {msg}")
            self.refresh_table()
            self.status_label.setText(f"<span style='color:#4CAF50'>● 最近一次检测成功 (ID: {self.node.samples[-1]['id']})</span>")
        else:
            self.log(f"❌ {msg}")
            self.status_label.setText(f"<span style='color:#f44336'>● 检测失败: {msg}</span>")

    def refresh_table(self):
        self.table.setRowCount(0)
        for row, s in enumerate(self.node.samples):
            self.table.insertRow(row)
            
            # ID
            item_id = QTableWidgetItem(str(s['id']))
            item_id.setTextAlignment(Qt.AlignCenter)
            self.table.setItem(row, 0, item_id)
            
            # XYZ
            t = s['t_g2b'].flatten()
            xyz_str = f"{t[0]:.2f}, {t[1]:.2f}, {t[2]:.2f}"
            self.table.setItem(row, 1, QTableWidgetItem(xyz_str))
            
            # RPY
            r, p, y = t3d.euler.mat2euler(s['R_g2b'])
            rpy_str = f"{math.degrees(r):.0f}, {math.degrees(p):.0f}, {math.degrees(y):.0f}"
            self.table.setItem(row, 2, QTableWidgetItem(rpy_str))
            
            # Error (mm)
            err_val = s.get('err_trans', 0.0)
            item_err = QTableWidgetItem(f"{err_val:.2f}")
            item_err.setTextAlignment(Qt.AlignCenter)
            if err_val > 5.0 and s['valid']: # 超过5mm标红
                item_err.setForeground(QColor("#ff5555"))
            self.table.setItem(row, 3, item_err)
            
            # Valid Checkbox
            chk = QCheckBox()
            chk.setChecked(s['valid'])
            chk.stateChanged.connect(lambda state, r=row: self.toggle_sample_valid(r, state))
            
            cell_widget = QWidget()
            layout = QHBoxLayout(cell_widget)
            layout.addWidget(chk)
            layout.setAlignment(Qt.AlignCenter)
            layout.setContentsMargins(0,0,0,0)
            self.table.setCellWidget(row, 4, cell_widget)

            if not s['valid']:
                for c in range(4):
                    self.table.item(row, c).setForeground(QColor("#666666"))

    def toggle_sample_valid(self, row, state):
        self.node.samples[row]['valid'] = (state == Qt.Checked)
        self.refresh_table()

    def on_delete_selected(self):
        selected_rows = sorted(list(set(index.row() for index in self.table.selectedIndexes())), reverse=True)
        
        if not selected_rows:
            QMessageBox.information(self, "提示", "请先在表格中点击选择要删除的行。")
            return

        reply = QMessageBox.question(self, '确认', f"确定要删除这 {len(selected_rows)} 个样本吗？", 
                                     QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        
        if reply == QMessageBox.Yes:
            for r in selected_rows:
                del self.node.samples[r]
            self.refresh_table()
            self.log(f"已删除 {len(selected_rows)} 个样本")

    def on_calibrate(self):
        self.log("正在计算...")
        QApplication.processEvents()
        
        success, res = self.node.calculate()
        if success:
            self.refresh_table()
            self.node.signaler.result_signal.emit(res)
        else:
            QMessageBox.warning(self, "计算失败", str(res))
            self.log(f"❌ {res}")

    def show_result(self, res):
        R = res['R']
        t = res['t']
        
        # 光心变换修正 (根据实际相机坐标系调整，通常相机Z轴向前，OpenCV是这样，ROS有些不一样，这里假设OpenCV标准)
        # 如果标定结果旋转看起来很怪（比如差了90度），请检查这里的修正
        ai, aj, ak = math.radians(-90), 0, math.radians(-90)
        R_correction = t3d.euler.euler2mat(ai, aj, ak, axes='sxyz')
        
        R_mechanical = np.dot(R, np.linalg.inv(R_correction))
        
        roll_m, pitch_m, yaw_m = t3d.euler.mat2euler(R_mechanical, axes='sxyz')
        
        msg = "=== 标定成功 ===\n\n"
        msg += f"使用样本数: {res['count']}\n"
        msg += f"平移 (x,y,z): {t[0][0]:.5f}, {t[1][0]:.5f}, {t[2][0]:.5f}\n"
        msg += "已更新表格中的闭环误差。\n\n"
        
        msg += "=== 机械安装偏差 (去除光心变换后) ===\n"
        msg += f"Roll : {math.degrees(roll_m):.3f}°\n"
        msg += f"Pitch: {math.degrees(pitch_m):.3f}°\n"
        msg += f"Yaw  : {math.degrees(yaw_m):.3f}°\n"
        
        msg += "\n=== YAML 建议值 ===\n"
        msg += f"xyz : [{t[0][0]:.4f}, {t[1][0]:.4f}, {t[2][0]:.4f}]\n"
        msg += f"rpy : [{roll_m:.4f}, {pitch_m:.4f}, {yaw_m:.4f}]"
        
        self.log(msg)
        QMessageBox.information(self, "结果", msg)

def main():
    rclpy.init()
    app = QApplication(sys.argv)
    app.setFont(QFont("Segoe UI", 9))
    
    signaler = Signaler()
    node = CalibrationNode(signaler)
    
    thread = RosThread(node)
    thread.start()
    
    gui = HandEyeGUI(node)
    gui.show()
    
    try:
        sys.exit(app.exec_())
    finally:
        node.destroy_node()
        rclpy.shutdown()
        thread.wait()

if __name__ == '__main__':
    main()