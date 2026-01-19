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
    "base_frame": "odom",                      # 基座 Frame (如 odom, map)
    "eef_frame": "gimbal_link",                # 末端 Frame (云台)
    "board_size": (9, 6),                     # 内部角点数 (列, 行)
    "square_size": 0.0296,                      # 棋盘格方块边长 (单位: 米)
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
        self.current_rvec = None
        self.current_tvec = None
        
        # 样本列表，每个元素是一个字典
        # { 'id': int, 'R_g2b': mat, 't_g2b': vec, 'R_t2c': mat, 't_t2c': vec, 'valid': bool, 'err_R': float, 'err_t': float }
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
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.process_frame(cv_image)
        except CvBridgeError:
            pass

    def process_frame(self, image):
        # 核心算法处理原始图像
        if self.camera_matrix is None:
            # 即使没内参，也发送图像用于显示
            self.signaler.new_image_signal.emit(image)
            return

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, CONFIG["board_size"], None)

        self.current_rvec = None
        self.current_tvec = None

        if ret:
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), 
                                      (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            _, rvec, tvec = cv2.solvePnP(self.objp, corners2, self.camera_matrix, self.dist_coeffs)
            self.current_rvec = rvec
            self.current_tvec = tvec
            
            # 在原始图像上绘制（用于显示）
            cv2.drawChessboardCorners(image, CONFIG["board_size"], corners2, ret)
            cv2.drawFrameAxes(image, self.camera_matrix, self.dist_coeffs, rvec, tvec, CONFIG["square_size"]*3)

        self.signaler.new_image_signal.emit(image)

    def capture_sample(self):
        if self.camera_matrix is None: return False, "无相机内参"
        if self.current_rvec is None: return False, "未检测到标定板"

        # 1. Target -> Camera (Eye)
        R_t2c, _ = cv2.Rodrigues(self.current_rvec)
        t_t2c = self.current_tvec

        # 2. Base -> Gimbal (Hand)
        try:
            trans = self.tf_buffer.lookup_transform(CONFIG["base_frame"], CONFIG["eef_frame"], rclpy.time.Time())
        except TransformException as e:
            return False, f"TF 异常: {e}"

        t_g2b = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z]).reshape(3, 1)
        quat = [trans.transform.rotation.w, trans.transform.rotation.x, trans.transform.rotation.y, trans.transform.rotation.z]
        R_g2b = t3d.quaternions.quat2mat(quat)

        self.samples.append({
            'id': self.sample_id_counter,
            'R_g2b': R_g2b, 't_g2b': t_g2b,
            'R_t2c': R_t2c, 't_t2c': t_t2c,
            'valid': True, 'err_trans': 0.0, 'err_rot': 0.0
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
            
            # 2. 计算误差 (Consistency Error - 简化版平移误差)
            # T_base_board = T_base_hand * T_hand_cam * T_cam_target
            # 理论上所有样本计算出的 T_base_board 应该是同一个位置
            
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
        self.setWindowTitle("ROS 2 云台手眼标定工具 Pro")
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
        
        self.status_label = QLabel("Ready")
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
        self.btn_capture = QPushButton("📸 采集样本")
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
        right_layout.setStretch(1, 2) # 让表格占更多空间

        # 分割
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setStretchFactor(0, 1)
        
        main_layout.addWidget(splitter)

    # --- 逻辑处理 ---

    @pyqtSlot(np.ndarray)
    def update_image(self, cv_img):
        # 1. 后台已完成角点绘制 (在 cv_img 上)
        # 2. 转换为 QImage (RGB)
        rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qt_img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        
        # 3. 转换为 Pixmap
        pixmap = QPixmap.fromImage(qt_img)
        
        # 4. **关键优化**：根据 Label 的当前尺寸进行缩放，而不是显示原图
        # Qt.KeepAspectRatio 保证不拉伸变形
        # Qt.SmoothTransformation 保证缩放后的画质平滑
        scaled_pixmap = pixmap.scaled(self.img_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.img_label.setPixmap(scaled_pixmap)
        
        # 状态栏指示
        if self.node.current_rvec is not None:
            self.status_label.setText(f"<span style='color:#4CAF50'>● 标定板已检测 ({w}x{h})</span>")
        else:
            self.status_label.setText(f"<span style='color:#f44336'>● 未检测到标定板</span>")

    @pyqtSlot(str)
    def log(self, text):
        t = time.strftime("%H:%M:%S")
        self.console.append(f"[{t}] {text}")
        sb = self.console.verticalScrollBar()
        sb.setValue(sb.maximum())

    def on_capture(self):
        success, msg = self.node.capture_sample()
        if success:
            self.log(f"✅ {msg}")
            self.refresh_table()
        else:
            self.log(f"❌ {msg}")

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
            # 居中显示 Checkbox
            cell_widget = QWidget()
            layout = QHBoxLayout(cell_widget)
            layout.addWidget(chk)
            layout.setAlignment(Qt.AlignCenter)
            layout.setContentsMargins(0,0,0,0)
            self.table.setCellWidget(row, 4, cell_widget)

            # 如果无效，整行变灰
            if not s['valid']:
                for c in range(4):
                    self.table.item(row, c).setForeground(QColor("#666666"))

    def toggle_sample_valid(self, row, state):
        self.node.samples[row]['valid'] = (state == Qt.Checked)
        self.refresh_table() # 刷新颜色

    def on_delete_selected(self):
        # 获取选中的行
        selected_rows = sorted(list(set(index.row() for index in self.table.selectedIndexes())), reverse=True)
        
        if not selected_rows:
            QMessageBox.information(self, "提示", "请先在表格中点击选择要删除的行，\n或者取消勾选右侧复选框来临时禁用样本。")
            return

        reply = QMessageBox.question(self, '确认', f"确定要永久删除这 {len(selected_rows)} 个样本吗？", 
                                     QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        
        if reply == QMessageBox.Yes:
            for r in selected_rows:
                del self.node.samples[r]
            self.refresh_table()
            self.log(f"已删除 {len(selected_rows)} 个样本")

    def on_calibrate(self):
        self.log("正在计算...")
        QApplication.processEvents() # 刷新界面防止卡顿感
        
        success, res = self.node.calculate()
        if success:
            self.refresh_table() # 刷新误差列
            self.node.signaler.result_signal.emit(res)
        else:
            QMessageBox.warning(self, "计算失败", str(res))
            self.log(f"❌ {res}")

    def show_result(self, res):
        R = res['R']
        t = res['t']
        
        # 1. 移除光心变换 (-90, 0, -90)
        ai, aj, ak = math.radians(-90), 0, math.radians(-90)
        R_correction = t3d.euler.euler2mat(ai, aj, ak, axes='sxyz')
        
        # R_mechanical = R_calib * R_corr.inv
        R_mechanical = np.dot(R, np.linalg.inv(R_correction))
        
        roll_m, pitch_m, yaw_m = t3d.euler.mat2euler(R_mechanical, axes='sxyz')
        
        msg = "=== 标定成功 ===\n\n"
        msg += f"使用样本数: {res['count']}\n"
        msg += f"平移 (x,y,z): {t[0][0]:.5f}, {t[1][0]:.5f}, {t[2][0]:.5f}\n"
        msg += "已在表格中更新闭环重投影误差。\n"
        msg += "如果误差(mm)过大，请取消勾选对应行并重新计算。\n\n"
        
        msg += "=== 机械安装偏差 (去除光心变换后) ===\n"
        msg += f"Roll  (滚转): {math.degrees(roll_m):.3f}°\n"
        msg += f"Pitch (俯仰): {math.degrees(pitch_m):.3f}°\n"
        msg += f"Yaw   (偏航): {math.degrees(yaw_m):.3f}°\n"
        
        msg += "\n=== 建议参数配置 (YAML) ===\n"
        msg += f"xyz : [{t[0][0]:.4f}, {t[1][0]:.4f}, {t[2][0]:.4f}]\n"
        msg += f"rpy : [{roll_m:.4f}, {pitch_m:.4f}, {yaw_m:.4f}]" # 注意顺序 Yaw Pitch Roll 还是 Roll Pitch Yaw 取决于你的 yaml 解析器，ROS常用 rpy 对应 xyz 轴
        
        self.log(msg)
        QMessageBox.information(self, "结果", msg)

def main():
    rclpy.init()
    app = QApplication(sys.argv)
    app.setFont(QFont("Segoe UI", 9)) # 设置全局字体
    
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
