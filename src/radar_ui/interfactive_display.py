from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *


class ZoomableDraggableLabel(QLabel):
    """支持缩放和拖拽的图像标签"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 300)
        self.setAlignment(Qt.AlignCenter)

        # 缩放和拖拽相关变量
        self.scale_factor = 1.0
        self.min_scale = 0.1
        self.max_scale = 5.0
        self.scale_step = 0.1

        # 拖拽相关变量
        self.dragging = False
        self.last_pan_point = QPoint()
        self.image_offset = QPoint(0, 0)

        # 原始图像
        self.original_pixmap = None
        self.scaled_pixmap = None

        # 设置鼠标追踪和接受拖拽事件
        self.setMouseTracking(True)
        self.setAcceptDrops(False)

        # 设置样式
        self.setStyleSheet("border: 2px solid #333; background-color: #f0f0f0;")

    def setPixmap(self, pixmap):
        """设置图像并重置缩放"""
        self.original_pixmap = pixmap
        self.scale_factor = 1.0
        
        if self.original_pixmap:
            # 更新 scaled_pixmap
            scaled_size = self.original_pixmap.size() * self.scale_factor
            self.scaled_pixmap = self.original_pixmap.scaled(
                scaled_size, Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            # 居中
            self.center_image()
            # 创建显示图像
            self.create_display_image()
        else:
            self.update_display()

    def center_image(self):
        """将图像居中"""
        if self.scaled_pixmap is None:
            return
        widget_size = self.size()
        image_size = self.scaled_pixmap.size()
        x = (widget_size.width() - image_size.width()) // 2
        y = (widget_size.height() - image_size.height()) // 2
        self.image_offset = QPoint(x, y)

    def update_display(self):
        """更新图像显示"""
        if self.original_pixmap is None:
            return

        # 计算缩放后的尺寸
        scaled_size = self.original_pixmap.size() * self.scale_factor
        self.scaled_pixmap = self.original_pixmap.scaled(
            scaled_size, Qt.KeepAspectRatio, Qt.SmoothTransformation
        )

        # 创建显示图像
        self.create_display_image()

    def create_display_image(self):
        """创建用于显示的图像"""
        if self.scaled_pixmap is None:
            return

        # 获取控件尺寸
        widget_size = self.size()

        # 创建背景图像
        display_image = QPixmap(widget_size)
        display_image.fill(QColor(240, 240, 240))  # 浅灰色背景

        # 计算图像在控件中的位置
        image_rect = self.scaled_pixmap.rect()

        # 应用偏移
        image_rect.translate(self.image_offset)

        # 绘制图像
        painter = QPainter(display_image)
        painter.drawPixmap(image_rect, self.scaled_pixmap)

        # 绘制缩放信息
        painter.setPen(QPen(QColor(0, 0, 0), 1))
        painter.setFont(QFont("Arial", 12))
        scale_text = f"缩放: {self.scale_factor:.1f}x"
        painter.drawText(10, 25, scale_text)

        painter.end()

        # 显示最终图像
        super().setPixmap(display_image)

    def wheelEvent(self, event):
        """鼠标滚轮缩放"""
        if self.original_pixmap is None:
            return

        # 获取鼠标位置
        mouse_pos = event.pos()

        # 计算缩放前鼠标在图像中的相对位置
        # self.image_offset 就是图像左上角在控件中的坐标
        rel_x = mouse_pos.x() - self.image_offset.x()
        rel_y = mouse_pos.y() - self.image_offset.y()

        # 保存旧的缩放比例
        old_scale = self.scale_factor

        # 根据滚轮方向调整缩放
        if event.angleDelta().y() > 0:
            self.scale_factor = min(self.max_scale, self.scale_factor + self.scale_step)
        else:
            self.scale_factor = max(self.min_scale, self.scale_factor - self.scale_step)

        # 如果缩放发生变化，调整偏移以保持鼠标位置不变
        if old_scale != self.scale_factor:
            scale_ratio = self.scale_factor / old_scale

            # 计算新的相对偏移
            new_rel_x = rel_x * scale_ratio
            new_rel_y = rel_y * scale_ratio
            
            # 计算新的图像左上角位置，保持鼠标下的点不动
            new_x = mouse_pos.x() - new_rel_x
            new_y = mouse_pos.y() - new_rel_y
            
            self.image_offset = QPoint(int(new_x), int(new_y))

            self.update_display()

    def mousePressEvent(self, event):
        """鼠标按下事件"""
        if event.button() == Qt.LeftButton:
            self.dragging = True
            self.last_pan_point = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        """鼠标移动事件"""
        if self.dragging and self.original_pixmap is not None:
            # 计算偏移量
            delta = event.pos() - self.last_pan_point
            self.image_offset += delta
            self.last_pan_point = event.pos()

            # 限制拖拽范围（可选）
            self.constrain_offset()

            self.update_display()
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        """鼠标释放事件"""
        if event.button() == Qt.LeftButton:
            self.dragging = False
            self.setCursor(
                Qt.OpenHandCursor if self.original_pixmap else Qt.ArrowCursor
            )
        super().mouseReleaseEvent(event)

    def enterEvent(self, event):
        """鼠标进入控件"""
        if self.original_pixmap:
            self.setCursor(Qt.OpenHandCursor)
        super().enterEvent(event)

    def leaveEvent(self, event):
        """鼠标离开控件"""
        self.setCursor(Qt.ArrowCursor)
        super().leaveEvent(event)

    def constrain_offset(self):
        """限制偏移范围，防止图像完全移出视野"""
        if self.scaled_pixmap is None:
            return

        widget_size = self.size()
        image_size = self.scaled_pixmap.size()
        
        # 允许移出的边距（图像尺寸的0.5倍）
        margin_x = image_size.width() * 0.5
        margin_y = image_size.height() * 0.5

        # 计算允许的最大偏移
        if image_size.width() > widget_size.width():
            # 图像比控件宽
            # 原范围: [widget_width - image_width, 0]
            # 扩大后: [widget_width - image_width - margin_x, 0 + margin_x]
            min_offset_x = widget_size.width() - image_size.width() - margin_x
            max_offset_x = 0 + margin_x
        else:
            # 图像比控件小
            # 原范围: [0, widget_width - image_width]
            # 扩大后: [0 - margin_x, widget_width - image_width + margin_x]
            min_offset_x = 0 - margin_x
            max_offset_x = widget_size.width() - image_size.width() + margin_x
            
        self.image_offset.setX(
            int(max(min_offset_x, min(max_offset_x, self.image_offset.x())))
        )

        if image_size.height() > widget_size.height():
            # 图像比控件高
            min_offset_y = widget_size.height() - image_size.height() - margin_y
            max_offset_y = 0 + margin_y
        else:
            # 图像比控件小
            min_offset_y = 0 - margin_y
            max_offset_y = widget_size.height() - image_size.height() + margin_y
            
        self.image_offset.setY(
            int(max(min_offset_y, min(max_offset_y, self.image_offset.y())))
        )

    def reset_view(self):
        """重置视图到初始状态"""
        self.scale_factor = 1.0
        if self.original_pixmap:
            scaled_size = self.original_pixmap.size() * self.scale_factor
            self.scaled_pixmap = self.original_pixmap.scaled(
                scaled_size, Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.center_image()
            self.create_display_image()
        else:
            self.update_display()

    def fit_to_window(self):
        """适应窗口大小"""
        if self.original_pixmap is None:
            return

        widget_size = self.size()
        image_size = self.original_pixmap.size()

        # 计算适应窗口的缩放比例
        scale_x = widget_size.width() / image_size.width()
        scale_y = widget_size.height() / image_size.height()
        self.scale_factor = min(scale_x, scale_y, 1.0)  # 不放大，只缩小

        # 更新 scaled_pixmap
        scaled_size = self.original_pixmap.size() * self.scale_factor
        self.scaled_pixmap = self.original_pixmap.scaled(
            scaled_size, Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        
        self.center_image()
        self.create_display_image()

    def resizeEvent(self, event):
        """控件大小改变事件"""
        super().resizeEvent(event)
        if self.original_pixmap:
            self.update_display()


class ZoomableDraggableImageLabel(ZoomableDraggableLabel):
    """支持缩放、拖拽和关键点标记的图像标签"""
    
    left_clicked = pyqtSignal(float, float)  # 发送原图坐标
    right_clicked = pyqtSignal()
    keypoint_moved = pyqtSignal(int, float, float) # 发送移动后的关键点索引和坐标
    
    def __init__(self):
        super().__init__()
        self.keypoints = []  # 存储关键点在原图中的坐标
        self.click_threshold = 5  # 点击阈值（像素），小于此值认为是点击而非拖拽
        
        # 拖拽相关变量
        self.mouse_press_pos = None
        self.total_drag_distance = 0
        
        # 启用键盘焦点
        self.setFocusPolicy(Qt.StrongFocus)
        
    def set_keypoints(self, keypoints):
        """设置关键点列表"""
        self.keypoints = keypoints
        self.update_display()
        # 确保焦点不丢失
        if self.isVisible():
            self.setFocus()
    
    def mousePressEvent(self, event):
        """鼠标按下事件"""
        self.setFocus() # 获取焦点以接收键盘事件
        self.mouse_press_pos = event.pos()
        self.total_drag_distance = 0
        super().mousePressEvent(event)
    
    def mouseMoveEvent(self, event):
        """鼠标移动事件"""
        if self.mouse_press_pos is not None:
            # 计算拖拽距离
            current_distance = (event.pos() - self.mouse_press_pos).manhattanLength()
            self.total_drag_distance = max(self.total_drag_distance, current_distance)
        super().mouseMoveEvent(event)
    
    def mouseReleaseEvent(self, event):
        """鼠标释放事件"""
        if self.mouse_press_pos is not None:
            # 判断是点击还是拖拽
            if self.total_drag_distance < self.click_threshold:
                # 认为是点击操作
                if event.button() == Qt.LeftButton:
                    # 将屏幕坐标转换为原图坐标
                    original_coords = self.screen_to_image_coords(event.pos())
                    if original_coords is not None:
                        self.left_clicked.emit(original_coords[0], original_coords[1])
                elif event.button() == Qt.RightButton:
                    self.right_clicked.emit()
        
        self.mouse_press_pos = None
        self.total_drag_distance = 0
        super().mouseReleaseEvent(event)

    def keyPressEvent(self, event):
        """键盘按下事件 - WASD微调最后一个关键点"""
        if not self.keypoints:
            super().keyPressEvent(event)
            return

        key = event.key()
        step = 3.0 # 微调步长
        
        # 获取最后一个关键点
        last_idx = len(self.keypoints) - 1
        x, y = self.keypoints[last_idx]
        
        moved = False
        if key == Qt.Key_W:
            y -= step
            moved = True
        elif key == Qt.Key_S:
            y += step
            moved = True
        elif key == Qt.Key_A:
            x -= step
            moved = True
        elif key == Qt.Key_D:
            x += step
            moved = True
            
        if moved:
            # 更新关键点
            self.keypoints[last_idx] = (x, y)
            self.update_display()
            self.keypoint_moved.emit(last_idx, x, y)
            # 确保焦点不丢失
            self.setFocus()
        else:
            super().keyPressEvent(event)
    
    def screen_to_image_coords(self, screen_pos):
        """将屏幕坐标转换为原图坐标"""
        if self.original_pixmap is None:
            return None
        
        # 获取控件尺寸
        widget_size = self.size()
        
        # 计算缩放后的图像尺寸
        scaled_size = self.original_pixmap.size() * self.scale_factor
        
        # 计算图像在控件中的实际位置
        image_left = self.image_offset.x()
        image_top = self.image_offset.y()
        
        # 转换为图像内坐标
        image_x = screen_pos.x() - image_left
        image_y = screen_pos.y() - image_top
        
        # 检查是否在图像范围内
        if (image_x < 0 or image_y < 0 or 
            image_x >= scaled_size.width() or image_y >= scaled_size.height()):
            return None
        
        # 转换为原图坐标
        original_x = image_x / self.scale_factor
        original_y = image_y / self.scale_factor
        
        return (original_x, original_y)
    
    def image_to_screen_coords(self, image_x, image_y):
        """将原图坐标转换为屏幕坐标"""
        if self.original_pixmap is None:
            return None
        
        # 获取控件尺寸
        widget_size = self.size()
        
        # 计算缩放后的图像尺寸
        scaled_size = self.original_pixmap.size() * self.scale_factor
        
        # 计算缩放后的坐标
        scaled_x = image_x * self.scale_factor
        scaled_y = image_y * self.scale_factor
        
        # 计算图像在控件中的实际位置
        image_left = self.image_offset.x()
        image_top = self.image_offset.y()
        
        # 转换为屏幕坐标
        screen_x = scaled_x + image_left
        screen_y = scaled_y + image_top
        
        return (screen_x, screen_y)
    
    def create_display_image(self):
        """创建用于显示的图像（覆盖父类方法以添加关键点绘制）"""
        if self.scaled_pixmap is None:
            return

        # 获取控件尺寸
        widget_size = self.size()

        # 创建背景图像
        display_image = QPixmap(widget_size)
        display_image.fill(QColor(240, 240, 240))  # 浅灰色背景

        # 计算图像在控件中的位置
        image_rect = self.scaled_pixmap.rect()

        # 应用偏移
        image_rect.translate(self.image_offset)

        # 绘制图像
        painter = QPainter(display_image)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.drawPixmap(image_rect, self.scaled_pixmap)
        
        # 绘制关键点
        self.draw_keypoints_on_display(painter)

        # 绘制缩放信息
        painter.setPen(QPen(QColor(0, 0, 0), 1))
        painter.setFont(QFont("Arial", 12))
        scale_text = f"缩放: {self.scale_factor:.1f}x"
        painter.drawText(10, 25, scale_text)
        
        # 绘制操作提示
        painter.setPen(QPen(QColor(100, 100, 100), 1))
        painter.setFont(QFont("Arial", 10))
        help_text = "滚轮缩放 | 左键拖拽移动 | 单击标记关键点 | 右键撤销 | WASD微调"
        painter.drawText(10, widget_size.height() - 10, help_text)

        painter.end()

        # 显示最终图像
        super(ZoomableDraggableLabel, self).setPixmap(display_image)
    
    def draw_keypoints_on_display(self, painter):
        """在显示图像上绘制关键点"""
        if not self.keypoints:
            return
        
        # 定义关键点颜色
        colors = [
            QColor(0, 255, 0),      # 绿色
            QColor(255, 0, 255),    # 洋红
            QColor(255, 255, 0),    # 黄色
            QColor(0, 0, 0),        # 黑色
            QColor(255, 128, 0),    # 橙色
            QColor(128, 0, 255),    # 紫色
        ]
        
        for i, (x, y) in enumerate(self.keypoints):
            # 转换为屏幕坐标
            screen_coords = self.image_to_screen_coords(x, y)
            if screen_coords is None:
                continue
            
            screen_x, screen_y = screen_coords
            color = colors[i % len(colors)]
            
            # 根据缩放调整关键点大小
            point_radius = max(2, int(4 * self.scale_factor))
            border_radius = max(3, int(6 * self.scale_factor))
            
            # 绘制关键点
            painter.setBrush(QBrush(color))
            painter.setPen(QPen(color, 2))
            painter.drawEllipse(int(screen_x - point_radius), int(screen_y - point_radius), 
                              point_radius * 2, point_radius * 2)
            
            # 绘制边框
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QPen(QColor(255, 255, 255), 3))
            painter.drawEllipse(int(screen_x - border_radius), int(screen_y - border_radius), 
                              border_radius * 2, border_radius * 2)
            
            # 绘制点号
            font_size = max(10, int(16 * self.scale_factor))
            font = QFont("Arial", font_size, QFont.Bold)
            painter.setFont(font)
            
            # 白色文字
            painter.setPen(QPen(QColor(255, 255, 255), 1))
            painter.drawText(int(screen_x + border_radius + 5), int(screen_y - border_radius), str(i + 1))
