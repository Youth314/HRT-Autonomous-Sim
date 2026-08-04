import math

from python_qt_binding.QtCore import QEvent, QObject, QPointF, Qt, QTimer
from python_qt_binding.QtGui import QBrush, QColor, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QGraphicsPolygonItem, QGraphicsScene, QGraphicsView


class TrackViewer(QObject):
    """赛道缩略图渲染器：将 track yaml 的配置绘制到 QGraphicsView。"""

    # 相对 fit 缩放的放大倍数上限（fit 缩放 = 整条赛道刚好完整可见）
    MAX_ZOOM_TIMES = 50.0

    def __init__(self, graphics_view):
        super(TrackViewer, self).__init__(graphics_view)
        self.graphics_view = graphics_view
        # 固定白色背景：默认背景取 palette.Base，深色主题下为深色，显式覆盖为白色
        self.graphics_view.setBackgroundBrush(QBrush(Qt.white))
        self.scene = QGraphicsScene(self.graphics_view)
        self.graphics_view.setScene(self.scene)
        self.graphics_view.setRenderHint(QPainter.Antialiasing, True)
        self.graphics_view.setRenderHint(QPainter.SmoothPixmapTransform, True)
        # 交互：左键拖拽平移 + 滚轮缩放（以鼠标位置为锚点）+ 双击复位
        self.graphics_view.setDragMode(QGraphicsView.ScrollHandDrag)
        self.graphics_view.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        # 用户是否已手动缩放/平移：为真时窗口 Resize 不再强制 fitInView，保留用户视角
        self._user_interacted = False
        # 缩放范围：下限 = fit 缩放（保证整条赛道始终完整可见），上限 = fit 缩放 * MAX_ZOOM_TIMES
        self._min_scale = None
        self._max_scale = None
        # 监听视图显示/尺寸变化事件，确保首次显示和窗口缩放时都能正确 fitInView
        self.graphics_view.installEventFilter(self)
        # 鼠标/滚轮事件目标是 viewport 子控件，需在此再装一个事件过滤器
        self._viewport = self.graphics_view.viewport()
        self._viewport.installEventFilter(self)

    def render_track(self, track_config):
        """根据赛道配置绘制缩略图。"""
        self.scene.clear()
        # 切换赛道时回到自适应视图，不再保留上一次的用户视角
        self._user_interacted = False

        cones = track_config.get('cones', [])
        for cone in cones:
            self._draw_cone(cone)

        start_pose = track_config.get('start_pose', {})
        self._draw_start_pose(start_pose)

        # 插件初始化阶段视图可能尚未完成布局（viewport 尺寸为 0），此时立即
        # fitInView 会静默失效；推迟到下一个事件循环再适配，保证首次打开即显示。
        QTimer.singleShot(0, self._fit_scene_to_view)

    def eventFilter(self, watched, event):
        """监听 QGraphicsView 关键事件并重算缩放/处理交互。"""
        try:
            return self._handle_filter_event(watched, event)
        except RuntimeError:
            # 插件关闭、视图销毁期间的事件会访问到已失效的底层对象，直接忽略
            return False

    def _handle_filter_event(self, watched, event):
        # 鼠标/滚轮事件：目标为 viewport
        if watched is self._viewport:
            if event.type() == QEvent.Wheel:
                self._handle_wheel(event)
                return True
            if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                self._user_interacted = True
            elif event.type() == QEvent.MouseButtonDblClick and event.button() == Qt.LeftButton:
                # 双击复位为自适应视图
                self._user_interacted = False
                self._fit_scene_to_view()
                return True
            return super(TrackViewer, self).eventFilter(watched, event)
        # 视图显示/尺寸变化事件：目标为 QGraphicsView 本身
        if watched is self.graphics_view and event.type() in (QEvent.Show, QEvent.Resize):
            # 用户已手动缩放/平移后调整窗口大小时保留其视角，不再强制重 fit
            if event.type() != QEvent.Resize or not self._user_interacted:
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

    def _handle_wheel(self, event):
        """滚轮缩放：以鼠标位置为锚点，并将总缩放限制在 [fit 缩放, fit 缩放*MAX_ZOOM_TIMES]。"""
        if self._min_scale is None or self._max_scale is None:
            # 尚未完成首次 fit，暂无缩放基准，忽略本次滚轮
            return
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.15 ** (delta / 120.0)
        current = self.graphics_view.transform().m11()
        new_scale = max(self._min_scale, min(self._max_scale, current * factor))
        effective = new_scale / current
        if effective == 1.0:
            return
        self._user_interacted = True
        self.graphics_view.scale(effective, effective)

    def _fit_scene_to_view(self):
        """根据绘制内容自动缩放视图，形成稳定的缩略图效果。"""
        items_rect = self.scene.itemsBoundingRect()
        if items_rect.isNull():
            return
        # 视图尚未完成布局/显示（viewport 尺寸为 0）时，下次事件循环再试，直到拿到真实尺寸
        if self.graphics_view.viewport().width() <= 0 or self.graphics_view.viewport().height() <= 0:
            QTimer.singleShot(0, self._fit_scene_to_view)
            return
        padding = 1.0
        padded = items_rect.adjusted(-padding, -padding, padding, padding)
        self.scene.setSceneRect(padded)
        self.graphics_view.fitInView(padded, Qt.KeepAspectRatio)
        # 记录 fit 时的缩放作为缩放下限（不可能小于"整条赛道可见"），上限为其 MAX_ZOOM_TIMES 倍
        self._min_scale = self.graphics_view.transform().m11()
        self._max_scale = self._min_scale * self.MAX_ZOOM_TIMES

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
