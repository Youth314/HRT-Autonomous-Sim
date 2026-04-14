import math

from python_qt_binding.QtCore import QEvent, QObject, QPointF, Qt
from python_qt_binding.QtGui import QBrush, QColor, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QGraphicsPolygonItem, QGraphicsScene


class TrackViewer(QObject):
    """赛道缩略图渲染器：将 track yaml 的配置绘制到 QGraphicsView。"""

    def __init__(self, graphics_view):
        super(TrackViewer, self).__init__(graphics_view)
        self.graphics_view = graphics_view
        self.scene = QGraphicsScene(self.graphics_view)
        self.graphics_view.setScene(self.scene)
        self.graphics_view.setRenderHint(QPainter.Antialiasing, True)
        self.graphics_view.setRenderHint(QPainter.SmoothPixmapTransform, True)
        # 监听视图显示/尺寸变化事件，确保首次显示和窗口缩放时都能正确 fitInView
        self.graphics_view.installEventFilter(self)

    def render_track(self, track_config):
        """根据赛道配置绘制缩略图。"""
        self.scene.clear()

        cones = track_config.get('cones', [])
        for cone in cones:
            self._draw_cone(cone)

        start_pose = track_config.get('start_pose', {})
        self._draw_start_pose(start_pose)

        self._fit_scene_to_view()

    def eventFilter(self, watched, event):
        """监听 QGraphicsView 关键事件并重算缩放。"""
        if watched is self.graphics_view and event.type() in (QEvent.Show, QEvent.Resize):
            self._fit_scene_to_view()
        return super(TrackViewer, self).eventFilter(watched, event)

    def _draw_cone(self, cone):
        """绘制单个锥桶。"""
        x = float(cone.get('x', 0.0))
        y = float(cone.get('y', 0.0))
        py = -y  # 图形坐标系 y 轴向下，和仿真坐标系保持视觉一致时需要取反

        color_name = str(cone.get('color', '')).lower()
        size_name = str(cone.get('size', '')).lower()
        radius = 0.22 if size_name == 'big' else 0.14

        brush = QBrush(self._cone_color(color_name))
        pen = QPen(QColor(20, 20, 20))
        pen.setWidthF(0.03)
        self.scene.addEllipse(x - radius, py - radius, 2 * radius, 2 * radius, pen, brush)

    def _draw_start_pose(self, start_pose):
        """绘制车辆起始位姿：绿色圆点 + 朝向箭头。"""
        x = float(start_pose.get('x', 0.0))
        y = float(start_pose.get('y', 0.0))
        yaw = float(start_pose.get('yaw', 0.0))
        py = -y

        # 起点圆点
        start_radius = 0.2
        start_pen = QPen(QColor(0, 90, 0))
        start_pen.setWidthF(0.04)
        start_brush = QBrush(QColor(60, 210, 90))
        self.scene.addEllipse(x - start_radius, py - start_radius, 2 * start_radius, 2 * start_radius, start_pen, start_brush)

        # 朝向箭头主干
        arrow_len = 1.0
        end_x = x + arrow_len * math.cos(yaw)
        end_py = -(y + arrow_len * math.sin(yaw))
        direction_pen = QPen(QColor(30, 150, 50))
        direction_pen.setWidthF(0.08)
        self.scene.addLine(x, py, end_x, end_py, direction_pen)

        # 箭头三角形
        head_len = 0.35
        head_angle = math.radians(30)
        left_x = end_x - head_len * math.cos(yaw - head_angle)
        left_py = -(y + arrow_len * math.sin(yaw) - head_len * math.sin(yaw - head_angle))
        right_x = end_x - head_len * math.cos(yaw + head_angle)
        right_py = -(y + arrow_len * math.sin(yaw) - head_len * math.sin(yaw + head_angle))
        polygon = QPolygonF()
        polygon.append(self._point(end_x, end_py))
        polygon.append(self._point(left_x, left_py))
        polygon.append(self._point(right_x, right_py))
        arrow_item = QGraphicsPolygonItem(polygon)
        arrow_item.setPen(QPen(Qt.NoPen))
        arrow_item.setBrush(QBrush(QColor(30, 150, 50)))
        self.scene.addItem(arrow_item)

    def _fit_scene_to_view(self):
        """根据绘制内容自动缩放视图，形成稳定的缩略图效果。"""
        items_rect = self.scene.itemsBoundingRect()
        if not items_rect.isNull():
            padding = 1.0
            padded = items_rect.adjusted(-padding, -padding, padding, padding)
            self.scene.setSceneRect(padded)
            self.graphics_view.fitInView(padded, Qt.KeepAspectRatio)

    def _cone_color(self, color_name):
        """锥桶颜色映射。"""
        if color_name == 'blue':
            return QColor(45, 105, 255)
        if color_name == 'yellow':
            return QColor(235, 200, 40)
        if color_name == 'red':
            return QColor(225, 70, 60)
        return QColor(160, 160, 160)

    @staticmethod
    def _point(x, y):
        """创建浮点型场景点。"""
        return QPointF(float(x), float(y))
