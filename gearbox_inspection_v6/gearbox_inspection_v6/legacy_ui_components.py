#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""变速箱智能检测系统 - 双检测面四图版 + YOLOv8s/YOLOv8-seg 双模型推理。

运行：conda activate industrial_ai && python gearbox_inspection_ui_v5.py
依赖：PyQt5、ultralytics、PyTorch、OpenCV（使用现有 industrial_ai 环境）。

第一检测面 RGB 用于零件漏装 YOLOv8s；第二检测面 RGB 用于漆面漏喷 YOLOv8-seg。
点击两张结果图可在大窗口查看；漆膜厚度测点分析和工业设备尚未接入。
漏装/漏喷单项检测不能代替完整变速箱的综合质量判定。
"""

import csv
import json
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import (
    QByteArray, QEasingCurve, QPointF, QPropertyAnimation, QRectF,
    Qt, QTimer, QThread, pyqtProperty, pyqtSignal,
)
from PyQt5.QtGui import (
    QColor, QFont, QFontMetrics, QIcon, QImage, QLinearGradient, QPainter,
    QPainterPath, QPen, QPixmap,
)
from PyQt5.QtWidgets import (
    QAbstractButton, QApplication, QFrame, QFileDialog, QGridLayout,
    QHBoxLayout, QHeaderView, QLabel, QMainWindow, QMessageBox,
    QPushButton, QScrollArea, QSizePolicy, QStackedWidget, QTableWidget, QDialog,
    QTableWidgetItem, QVBoxLayout, QWidget, QPlainTextEdit,
)

try:
    from PyQt5.QtSvg import QSvgRenderer
except ImportError:
    QSvgRenderer = None  # 极少数定制 Qt 环境中的降级显示


# ====================== 可配置区域 ======================
APP_TITLE = "变速箱智能检测系统"
APP_SHORT = "变速箱质检"
APP_SUBTITLE = "GEARBOX INSPECTION"
VERSION = "v1.4.0 · 双模型检测版"

# 用户提供的权重路径。原消息中 models/ 后有一个空格，按常规文件名 best.pt 处理。
# 如果实际路径不同，可在“系统设置”页中点击“选择模型文件”更改。
PART_MODEL_PATH = Path(__file__).resolve().parent / "models" / "part" / "best.pt"
# 用户提供的 YOLOv8-seg 漆面漏喷模型。
PAINT_MODEL_PATH = Path(__file__).resolve().parent / "models" / "paint" / "best.pt"
# 根据之前数据集中的类别定义：0=小零件、1=竖杆、2=线束。
# 每个目标预期为 1 个；请与自己 best.pt 中的 model.names 再次核对。
EXPECTED_PART_COUNTS = {0: ("小零件", 1), 1: ("竖杆", 1), 2: ("线束", 1)}
PART_CONF = 0.35
PART_IMGSZ = 1024
PART_IOU = 0.50
# "auto" 优先 CUDA:0，没有可用 GPU 则用 CPU（较慢）。
PART_DEVICE = "auto"
PART_OUTPUT_ROOT = Path(__file__).resolve().parent / "inspection_outputs"
PAINT_CONF = 0.35  # 初始置信度；需结合正常漆面样本验证后再调整。
PAINT_IMGSZ = 640  # YOLOv8-seg 常用推理尺寸，必要时可按训练配置调整。
PAINT_IOU = 0.50
PAINT_DEVICE = "auto"
PAINT_OUTPUT_ROOT = Path(__file__).resolve().parent / "inspection_outputs"

# Sidebar 组件不包含任何固定业务逻辑：更换此配置即可增删菜单或分组。
NAVIGATION = [
    {"group": "工作台", "items": [
        {"route": "home", "title": "检测主页", "icon": "home"},
        {"route": "records", "title": "检测记录", "icon": "file"},
    ]},
    {"group": "系统管理", "items": [
        {"route": "devices", "title": "设备状态", "icon": "monitor"},
        {"route": "settings", "title": "系统设置", "icon": "settings"},
    ]},
]

# 四个图片槽位统一配置：图像区、导入菜单、导出报告均读此处。
# face1 和 face2 分别对应物理工件的两个不同检测面，不得互相替代。
# face1：零件漏装 YOLOv8s 实际输入 RGB；face2：漆面漏喷 YOLOv8-seg 实际输入 RGB，后续也用于测厚点分析。
IMAGE_SLOTS = [
    ("face1", "第一检测面 · 漏装RGB图像"),
    ("face2", "第二检测面 · 漏喷/测厚RGB图像"),
    ("part_result", "零件漏装结果图"),
    ("paint_result", "漆面漏喷结果图"),
]
INPUT_SLOTS = IMAGE_SLOTS[:2]
RESULT_SLOTS = IMAGE_SLOTS[2:]


# =======================================================

ICONS = {
    "logo": '<path d="M12 2 14.2 4.1 17.3 3.4 18.1 6.4 21 7.5 20.2 10.5 22 12 20.2 13.5 21 16.5 18.1 17.6 17.3 20.6 14.2 19.9 12 22 9.8 19.9 6.7 20.6 5.9 17.6 3 16.5 3.8 13.5 2 12 3.8 10.5 3 7.5 5.9 6.4 6.7 3.4 9.8 4.1Z"/><circle cx="12" cy="12" r="3.5"/>',
    "home": '<path d="m3 10 9-7 9 7v10H3z"/><path d="M9 20v-7h6v7"/>',
    "file": '<path d="M5 3h10l4 4v14H5z"/><path d="M15 3v5h4M8 12h8M8 16h8"/>',
    "monitor": '<rect x="3" y="4" width="18" height="14" rx="2"/><path d="M8 21h8M12 18v3M6 14l4-4 3 2 4-5"/>',
    "settings": '<circle cx="12" cy="12" r="3.5"/><path d="M9.5 2.5h5l.6 2.2 2 1.1 2.1-.7 2.5 4.3-1.6 1.7v2.3l1.6 1.7-2.5 4.3-2.1-.7-2 1.1-.6 2.2h-5l-.6-2.2-2-1.1-2.1.7-2.5-4.3 1.6-1.7v-2.3L2.3 9.4l2.5-4.3 2.1.7 2-1.1z"/>',
    "image": '<rect x="3" y="3" width="18" height="18" rx="2"/><circle cx="8" cy="8" r="1.5"/><path d="m5 18 5-5 3 3 3-4 3 4"/>',
    "play": '<path d="m8 5 11 7-11 7z"/>',
    "stop": '<rect x="6" y="6" width="12" height="12" rx="2"/>',
    "trash": '<path d="M4 7h16M9 4h6M6 7l1 14h10l1-14M10 11v6M14 11v6"/>',
    "upload": '<path d="M12 17V3m-5 5 5-5 5 5M4 15v5h16v-5"/>',
    "check": '<path d="m4 12 5 5L20 6"/>',
    "alert": '<circle cx="12" cy="12" r="9"/><path d="M12 7v6m0 4v.5"/>',
    "clock": '<circle cx="12" cy="12" r="9"/><path d="M12 6v6l4 2"/>',
    "menu": '<path d="M4 6h16M4 12h16M4 18h16"/>',
    "layers": '<path d="m2 9 10-6 10 6-10 6zM2 13l10 6 10-6M2 17l10 6 10-6"/>',
    "paint": '<path d="m4 13 9-9 7 7-9 9zM12 5l7 7M3 21l5-5"/>',
    "bolt": '<path d="M8 3h8l3 4-3 4H8L5 7zM10 11v9M14 11v9M8 20h8"/>',
}


def icon_pixmap(name, color="#FFFFFF", size=22):
    """统一线性 SVG 图标：不依赖磁盘上的图标文件。"""
    body = ICONS.get(name, ICONS["image"])
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" '
           f'viewBox="0 0 24 24" fill="none" stroke="{color}" '
           f'stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round">'
           f'{body}</svg>')
    result = QPixmap(size, size)
    result.fill(Qt.transparent)
    if QSvgRenderer is not None:
        renderer = QSvgRenderer(QByteArray(svg.encode("utf-8")))
        painter = QPainter(result)
        renderer.render(painter)
        painter.end()
    else:
        painter = QPainter(result)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor(color), 2))
        painter.drawRoundedRect(3, 3, size - 6, size - 6, 4, 4)
        painter.end()
    return result


def pixmap_from_bytes(data, depth=False, diagnostics=None):
    """Read camera PNGs, including raw 16-bit depth, with a Qt-safe byte buffer."""
    errors = diagnostics if diagnostics is not None else []
    pixmap = QPixmap()
    if not depth and pixmap.loadFromData(data):
        return pixmap
    errors.append('Qt 原生图像读取失败或该图为原始深度数据')
    try:
        from camera_image_data import display_pixels
        packed, width, height, mode = display_pixels(data, depth=depth)
        channels = 1 if mode == 'L' else 3 if mode == 'RGB' else 4
        formats = {'L': QImage.Format_Grayscale8, 'RGB': QImage.Format_RGB888,
                   'RGBA': QImage.Format_RGBA8888}
        image = QImage(packed, width, height, width * channels, formats[mode]).copy()
        result = QPixmap.fromImage(image)
        if result.isNull():
            errors.append('Qt 无法把解码后的像素转换为显示图像')
        return result
    except Exception as error:
        errors.append('%s: %s' % (type(error).__name__, error))
        return QPixmap()


def make_label(text="", size=12, color="#233B5B", bold=False):
    label = QLabel(text)
    font = QFont()
    font.setPointSize(size)
    font.setBold(bold)
    label.setFont(font)
    label.setStyleSheet(f"color: {color}; background: transparent;")
    return label


def make_icon_label(icon_name, color="#1661CF", size=20):
    label = QLabel()
    label.setPixmap(icon_pixmap(icon_name, color, size))
    label.setFixedSize(size, size)
    return label


def card_frame():
    frame = QFrame()
    frame.setObjectName("surfaceCard")
    return frame


class AppNotice:
    """Use one layout for application messages and yes/no confirmations."""
    Yes, No = QMessageBox.Yes, QMessageBox.No

    @classmethod
    def information(cls, parent, title, text):
        cls._dialog(parent, title, text).exec_()

    @classmethod
    def warning(cls, parent, title, text):
        cls._dialog(parent, title, text, warning=True).exec_()

    @classmethod
    def question(cls, parent, title, text, *, confirm_text='确认', frameless=False):
        dialog = cls._dialog(parent, title, text, confirm_text=confirm_text, frameless=frameless)
        return cls.Yes if dialog.exec_() == QDialog.Accepted else cls.No

    @staticmethod
    def _dialog(parent, title, text, *, warning=False, confirm_text=None, frameless=False):
        dialog = QDialog(parent)
        dialog.setObjectName('inspectionNotice')
        dialog.setWindowTitle(title)
        if frameless:
            dialog.setWindowFlag(Qt.FramelessWindowHint)
            dialog.setAttribute(Qt.WA_TranslucentBackground)
            dialog.setProperty('frameless', True)
        dialog.setMinimumWidth(450)
        dialog.setMaximumWidth(660)
        dialog.setStyleSheet("""
            QDialog#inspectionNotice { background: #F1F6FC; }
            QDialog#inspectionNotice[frameless="true"] { background: transparent; }
            QFrame#noticeContent { background: white; border: 1px solid #DFEAF6; border-radius: 12px; }
            QPushButton#noticePrimary, QPushButton#noticeSecondary {
                border-radius: 8px; padding: 8px 16px; min-width: 86px;
            }
            QPushButton#noticePrimary { color: white; background: #1168C8; border: 1px solid #0D5CB4; }
            QPushButton#noticePrimary:hover { background: #0D59AD; }
            QPushButton#noticeSecondary { color: #29496D; background: #F6FAFF; border: 1px solid #CBDDF1; }
            QPushButton#noticeSecondary:hover { background: #E7F1FE; }
            QPushButton#noticePrimary:focus, QPushButton#noticeSecondary:focus { border: 2px solid #5997DC; }
            QPlainTextEdit { color: #29496D; background: #F7FAFE; border: 1px solid #DCE9F6; padding: 8px; }
        """)
        outer = QVBoxLayout(dialog)
        margin = 0 if frameless else 15
        outer.setContentsMargins(margin, margin, margin, margin)
        content = QFrame()
        content.setObjectName('noticeContent')
        outer.addWidget(content)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(20, 17, 20, 17)
        layout.setSpacing(13)
        heading = make_label(title, 16, '#A4373C' if warning else '#17375F', True)
        heading.setTextFormat(Qt.PlainText)
        heading.setWordWrap(True)
        layout.addWidget(heading)
        text = str(text)
        if len(text) > 420 or text.count('\n') > 4:
            description = QPlainTextEdit(text)
            description.setReadOnly(True)
            description.setMaximumHeight(220)
            description.setMinimumHeight(132)
        else:
            description = make_label(text, 11, '#29496D')
            description.setTextFormat(Qt.PlainText)
            description.setWordWrap(True)
            description.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(description)
        actions = QHBoxLayout()
        actions.addStretch(1)
        primary = QPushButton(confirm_text or '关闭')
        primary.setObjectName('noticePrimary')
        primary.clicked.connect(dialog.accept)
        if confirm_text:
            cancel = QPushButton('取消')
            cancel.setObjectName('noticeSecondary')
            cancel.clicked.connect(dialog.reject)
            actions.addWidget(cancel)
            default = cancel
        else:
            default = primary
        actions.addWidget(primary)
        layout.addLayout(actions)
        default.setDefault(True)
        default.setFocus()
        return dialog


def card_heading(icon, title, subtitle=None):
    container = QWidget()
    layout = QHBoxLayout(container)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(10)
    layout.addWidget(make_icon_label(icon, "#176FE5", 22))
    layout.addWidget(make_label(title, 13, "#0C2C57", True))
    if subtitle:
        label = make_label(subtitle, 9, "#879CB2")
        layout.addSpacing(4)
        layout.addWidget(label)
    layout.addStretch(1)
    return container, layout


class NavButton(QAbstractButton):
    """可配置 Sidebar 交互控件：矢量图标、键盘焦点、180ms hover 过渡。"""
    def __init__(self, title, icon_name, route, parent=None):
        super().__init__(parent)
        self.title = title
        self.icon_name = icon_name
        self.route = route
        self._hover_level = 0.0
        self.setCheckable(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip(title)
        self.setAccessibleName(title)
        self.setFixedHeight(48)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._animation = QPropertyAnimation(self, b"hover_level", self)
        self._animation.setDuration(180)
        self._animation.setEasingCurve(QEasingCurve.OutCubic)
        self.toggled.connect(lambda checked: self.update())

    @pyqtProperty(float)
    def hover_level(self):
        return self._hover_level

    @hover_level.setter
    def hover_level(self, value):
        self._hover_level = value
        self.update()

    def enterEvent(self, event):
        self._animate(1.0)
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._animate(0.0)
        super().leaveEvent(event)

    def _animate(self, value):
        self._animation.stop()
        self._animation.setStartValue(self._hover_level)
        self._animation.setEndValue(value)
        self._animation.start()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(2, 2, self.width() - 4, self.height() - 4)
        if self.isChecked():
            gradient = QLinearGradient(rect.topLeft(), rect.topRight())
            gradient.setColorAt(0, QColor("#147CF0"))
            gradient.setColorAt(1, QColor("#0965D1"))
            painter.setBrush(gradient)
            painter.setPen(Qt.NoPen)
            painter.drawRoundedRect(rect, 9, 9)
            painter.setPen(QPen(QColor(125, 195, 255, 95), 1))
            painter.setBrush(Qt.NoBrush)
            painter.drawRoundedRect(rect.adjusted(0.5, 0.5, -0.5, -0.5), 9, 9)
        elif self._hover_level > 0:
            painter.setBrush(QColor(37, 116, 199, round(65 * self._hover_level)))
            painter.setPen(Qt.NoPen)
            painter.drawRoundedRect(rect, 9, 9)

        color = "#FFFFFF" if self.isChecked() else "#C2D7ED"
        if self._hover_level > 0.2:
            color = "#FFFFFF"
        shift = min(2, self._hover_level * 2) if not self.isChecked() else 0
        x = 18 + shift
        painter.drawPixmap(int(x), 13, icon_pixmap(self.icon_name, color, 22))
        if self.width() > 100:
            font = QFont()
            font.setPointSize(11)
            font.setBold(self.isChecked())
            painter.setFont(font)
            painter.setPen(QColor(color))
            shown_text = QFontMetrics(font).elidedText(
                self.title, Qt.ElideRight, max(1, self.width() - 74)
            )
            painter.drawText(QRectF(53 + shift, 0, self.width() - 65, self.height()),
                             Qt.AlignVCenter | Qt.AlignLeft, shown_text)
        if self.hasFocus():
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QPen(QColor("#7AB9FF"), 1.2, Qt.DashLine))
            painter.drawRoundedRect(rect.adjusted(1, 1, -1, -1), 8, 8)
        painter.end()


class Sidebar(QWidget):
    navigationRequested = pyqtSignal(str)

    def __init__(self, navigation, parent=None):
        super().__init__(parent)
        self.setObjectName("sidebar")
        # 部分麒麟/UKUI Qt 样式下 QWidget 背景 QSS 不生效，使用 paintEvent 确保深蓝渐变可见。
        self.setAttribute(Qt.WA_StyledBackground, True)
        self._collapsed = False
        self._buttons = {}
        self._group_labels = []
        self.setFixedWidth(224)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 18, 10, 18)
        outer.setSpacing(5)
        self.brand = QWidget()
        self.brand.setAutoFillBackground(False)
        brand_layout = QHBoxLayout(self.brand)
        brand_layout.setContentsMargins(4, 0, 0, 0)
        brand_layout.setSpacing(10)
        self.logo_shell = QFrame()
        self.logo_shell.setObjectName("sidebarLogoShell")
        self.logo_shell.setFixedSize(45, 45)
        shell_layout = QVBoxLayout(self.logo_shell)
        shell_layout.setContentsMargins(6, 6, 6, 6)
        self.logo = QLabel()
        self.logo.setAlignment(Qt.AlignCenter)
        self.logo.setPixmap(icon_pixmap("logo", "#59B9FF", 31))
        shell_layout.addWidget(self.logo)
        brand_layout.addWidget(self.logo_shell)
        self.brand_texts = QWidget()
        titles = QVBoxLayout(self.brand_texts)
        titles.setSpacing(2)
        titles.setContentsMargins(0, 0, 0, 0)
        titles.addWidget(make_label(APP_SHORT, 12, "#FFFFFF", True))
        titles.addWidget(make_label(APP_SUBTITLE, 7, "#94B8D8"))
        brand_layout.addWidget(self.brand_texts)
        brand_layout.addStretch(1)
        outer.addWidget(self.brand)
        outer.addSpacing(18)
        separator = QFrame()
        separator.setObjectName("sidebarDivider")
        separator.setFixedHeight(1)
        outer.addWidget(separator)
        outer.addSpacing(13)
        for group in navigation:
            group_label = make_label(group.get("group", ""), 9, "#89AED5")
            group_label.setContentsMargins(13, 10, 0, 5)
            outer.addWidget(group_label)
            self._group_labels.append(group_label)
            for item in group.get("items", []):
                route = item["route"]
                if route in self._buttons:
                    raise ValueError(f"重复菜单路由：{route}")
                button = NavButton(item["title"], item.get("icon", "file"), route)
                button.clicked.connect(lambda checked=False, key=route: self.select_route(key))
                outer.addWidget(button)
                self._buttons[route] = button
            outer.addSpacing(12)
        outer.addStretch(1)
        self.version_label = make_label(VERSION, 8, "#6D96C2")
        self.version_label.setContentsMargins(10, 0, 0, 0)
        outer.addWidget(self.version_label)

    def paintEvent(self, event):
        """将渐变直接绘制到左栏，避免出现麒麟系统中侧栏变为浅灰色的问题。"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        background = QLinearGradient(0, 0, 0, max(1, self.height()))
        background.setColorAt(0.0, QColor("#082F59"))
        background.setColorAt(0.5, QColor("#06274B"))
        background.setColorAt(1.0, QColor("#051E3A"))
        painter.fillRect(self.rect(), background)
        # 极淡竖向饰线，不干扰菜单文字
        painter.setPen(QPen(QColor(56, 112, 165, 24), 1))
        for x in range(20, self.width(), 44):
            painter.drawLine(x, self.height() * 2 // 3, x, self.height())
        painter.end()

    def select_route(self, route):
        if route not in self._buttons:
            return
        for key, button in self._buttons.items():
            button.setChecked(key == route)
        self.navigationRequested.emit(route)

    def set_collapsed(self, collapsed):
        if collapsed == self._collapsed:
            return
        self._collapsed = collapsed
        self.setFixedWidth(68 if collapsed else 224)
        self.brand_texts.setVisible(not collapsed)
        self.version_label.setVisible(not collapsed)
        for label in self._group_labels:
            label.setVisible(not collapsed)
        for button in self._buttons.values():
            button.update()

    @property
    def collapsed(self):
        return self._collapsed


class ImageCanvas(QWidget):
    """支持直接单击导入本地图片；无图片时绘制示意占位图。"""
    clicked = pyqtSignal(str)

    def __init__(self, key, parent=None):
        super().__init__(parent)
        self.key = key
        self.image = None
        self.file_path = None
        self.picture_source = None
        self.setMinimumHeight(135)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setCursor(Qt.PointingHandCursor)
        hint = {
            "face1": "第一面海康 RGB：供漆面漏喷模型推理",
            "face2": "第二面海康 RGB：供零件漏装模型推理",
            "part_result": "漏装模型生成的结果图；点击可放大查看，不能手动导入",
            "paint_result": "漏喷分割模型生成的结果图；点击可放大查看，不能手动导入",
        }
        self.setToolTip(hint.get(key, "点击导入本地图片"))

    def set_picture(self, path, source="手动导入"):
        """加载 RGB/深度图，保留原始文件路径供模型和归档使用。"""
        self.last_error = None
        try:
            data = Path(path).read_bytes()
        except OSError as error:
            self.last_error = str(error)
            return False
        errors = []
        pixmap = pixmap_from_bytes(data, depth=self.key == 'depth_raw', diagnostics=errors)
        if pixmap.isNull():
            self.last_error = '；'.join(errors) or '无法解码图片'
            return False
        self.image = pixmap
        self.file_path = str(path)
        self.picture_source = source
        self.update()
        return True

    def clear_picture(self):
        self.image = None
        self.file_path = None
        self.picture_source = None
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked.emit(self.key)
        super().mousePressEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = self.rect().adjusted(1, 1, -1, -1)
        path = QPainterPath()
        path.addRoundedRect(QRectF(rect), 7, 7)
        p.setClipPath(path)
        p.fillRect(rect, QColor("#11253C"))
        if self.image is not None:
            scaled = self.image.scaled(rect.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            x = rect.x() + (rect.width() - scaled.width()) // 2
            y = rect.y() + (rect.height() - scaled.height()) // 2
            p.drawPixmap(x, y, scaled)
        else:
            self._draw_schematic(p, rect)
        tag = (self.picture_source if self.image is not None
               else "示意占位 · 点击导入图片")
        p.setFont(QFont("Sans Serif", 8))
        tag_width = min(rect.width() - 20, max(115, p.fontMetrics().horizontalAdvance(tag) + 22))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(5, 22, 44, 195))
        p.drawRoundedRect(QRectF(rect.x() + 10, rect.bottom() - 30,
                                 tag_width, 22), 5, 5)
        p.setPen(QColor("#E3F1FF"))
        p.drawText(QRectF(rect.x() + 19, rect.bottom() - 29,
                          tag_width - 12, 21), Qt.AlignVCenter, tag)
        p.end()

    def _draw_schematic(self, p, rect):
        x, y, w, h = rect.x(), rect.y(), rect.width(), rect.height()
        bg = QLinearGradient(x, y, x + w, y + h)
        bg.setColorAt(0, QColor("#233F59"))
        bg.setColorAt(1, QColor("#0C1E31"))
        p.fillRect(rect, bg)
        p.save()
        p.translate(x, y)
        p.scale(w / 470.0, h / 290.0)
        # 工业设备简化线稿（绝非真实图像或模型预测）
        p.setPen(QPen(QColor("#34516D"), 1))
        for line_x in range(0, 470, 48):
            p.drawLine(line_x, 0, line_x, 290)
        for line_y in range(0, 290, 48):
            p.drawLine(0, line_y, 470, line_y)
        p.setPen(QPen(QColor("#90AABF"), 3))
        p.setBrush(QColor("#6B879D"))
        p.drawRoundedRect(QRectF(72, 77, 325, 145), 25, 25)
        p.setBrush(QColor("#9DB3C4"))
        p.drawRoundedRect(QRectF(105, 61, 245, 176), 32, 32)
        p.setBrush(QColor("#506E85"))
        p.drawEllipse(QRectF(51, 100, 93, 95))
        p.drawEllipse(QRectF(343, 101, 76, 93))
        p.setPen(QPen(QColor("#D3E1EB"), 3))
        for xx in (158, 198, 238, 278, 318):
            p.drawLine(xx, 80, xx, 220)
        for yy in (116, 160, 201):
            p.drawLine(120, yy, 341, yy)
        for px, py in ((131, 91), (331, 93), (130, 212), (330, 212), (233, 116)):
            p.setBrush(QColor("#DCE5EC"))
            p.drawEllipse(QPointF(px, py), 10, 10)
            p.setBrush(QColor("#5A7388"))
            p.drawEllipse(QPointF(px, py), 4, 4)
        if self.key == "face2":
            # 仅用浅蓝几何框区分第二检测面；不是深度数据，也不是测厚点分析结果。
            p.setPen(QPen(QColor("#4BA6E5"), 2, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawRoundedRect(QRectF(90, 68, 284, 164), 20, 20)
        elif self.key in ("part_result", "paint_result"):
            p.setPen(QPen(QColor("#32CDA8"), 4))
            p.setBrush(Qt.NoBrush)
            p.drawRect(117, 78, 33, 32)
            p.drawRect(315, 78, 34, 31)
            p.drawRect(113, 192, 37, 35)
            if self.key == "paint_result":
                p.setPen(QPen(QColor("#FF5B63"), 4))
                p.setBrush(QColor(255, 80, 90, 65))
                p.drawRoundedRect(QRectF(261, 142, 78, 49), 7, 7)
        p.restore()


class ZoomScrollArea(QScrollArea):
    """在大图查看器内保留滚动，并把 Ctrl+滚轮转换为缩放事件。"""
    zoomRequested = pyqtSignal(int)

    def wheelEvent(self, event):
        if event.modifiers() & Qt.ControlModifier:
            self.zoomRequested.emit(event.angleDelta().y())
            event.accept()
        else:
            super().wheelEvent(event)


class ImageViewerDialog(QDialog):
    """大图查看器：适应窗口、原始尺寸、放大/缩小，并支持 Ctrl+滚轮缩放。"""
    def __init__(self, title, image_path, parent=None, source_pixmap=None):
        super().__init__(parent)
        self.setObjectName('inspectionImageViewer')
        self.setStyleSheet('QDialog#inspectionImageViewer { background: #F1F6FC; }')
        self.setWindowTitle(title)
        self.resize(1100, 780)
        self.setMinimumSize(620, 460)
        self.original = source_pixmap.copy() if source_pixmap is not None else pixmap_from_bytes(Path(image_path).read_bytes())
        self.zoom = 1.0
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(8)
        toolbar = QHBoxLayout()
        self.info = make_label(f"{Path(image_path).name}  ·  {self.original.width()} × {self.original.height()}", 9, "#526B87")
        toolbar.addWidget(self.info, 1)
        self.btn_fit = QPushButton("适应窗口")
        self.btn_actual = QPushButton("原始尺寸")
        self.btn_zoom_out = QPushButton("−")
        self.btn_zoom_in = QPushButton("＋")
        self.btn_close = QPushButton("关闭")
        for button in (self.btn_fit, self.btn_actual, self.btn_zoom_out, self.btn_zoom_in, self.btn_close):
            button.setObjectName("minorButton")
            toolbar.addWidget(button)
        root.addLayout(toolbar)
        self.scroll = ZoomScrollArea()
        self.scroll.setWidgetResizable(False)
        self.scroll.setAlignment(Qt.AlignCenter)
        self.scroll.setStyleSheet("QScrollArea { background: #101F31; border: 1px solid #D7E2EF; border-radius: 7px; }")
        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setStyleSheet("background: #101F31;")
        self.scroll.setWidget(self.image_label)
        root.addWidget(self.scroll, 1)
        self.btn_fit.clicked.connect(self.fit_to_window)
        self.btn_actual.clicked.connect(self.actual_size)
        self.btn_zoom_out.clicked.connect(lambda: self.set_zoom(self.zoom / 1.25))
        self.btn_zoom_in.clicked.connect(lambda: self.set_zoom(self.zoom * 1.25))
        self.btn_close.clicked.connect(self.accept)
        self.scroll.zoomRequested.connect(self._on_zoom_wheel)
        QTimer.singleShot(0, self.fit_to_window)

    def _render(self):
        if self.original.isNull():
            return
        width = max(1, int(self.original.width() * self.zoom))
        height = max(1, int(self.original.height() * self.zoom))
        scaled = self.original.scaled(width, height, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.image_label.setPixmap(scaled)
        self.image_label.resize(scaled.size())
        self.info.setText(f"{self.original.width()} × {self.original.height()}  ·  缩放 {self.zoom * 100:.0f}%")

    def set_zoom(self, value):
        self.zoom = min(8.0, max(0.1, float(value)))
        self._render()

    def fit_to_window(self):
        if self.original.isNull():
            return
        viewport = self.scroll.viewport().size()
        sx = max(1, viewport.width() - 8) / max(1, self.original.width())
        sy = max(1, viewport.height() - 8) / max(1, self.original.height())
        self.set_zoom(min(sx, sy, 1.0))

    def actual_size(self):
        self.set_zoom(1.0)

    def _on_zoom_wheel(self, delta):
        self.set_zoom(self.zoom * (1.15 if delta > 0 else 1 / 1.15))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        # 窗口调整大小时不强制重置用户缩放；可点击“适应窗口”重新适配。


class ImageCard(QFrame):
    imageRequested = pyqtSignal(str)

    def __init__(self, title, key):
        super().__init__()
        self.setObjectName("imageTile")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(6)
        caption = make_label(title, 10, "#175BB9", True)
        caption.setContentsMargins(6, 3, 0, 0)
        layout.addWidget(caption)
        self.canvas = ImageCanvas(key)
        self.canvas.clicked.connect(self.imageRequested)
        layout.addWidget(self.canvas, 1)


class ResultRow(QFrame):
    COLORS = {
        "待检测": "#8394A9", "检测中": "#1677E8", "合格": "#0F9E63",
        "异常": "#E24650", "已停止": "#A27629",
        "未接入": "#8394A9", "失败": "#D93645",
    }

    def __init__(self, icon, title, detail, *, show_reading=False):
        super().__init__()
        self.setObjectName("resultRow")
        self.setMinimumHeight(112 if show_reading else 83)
        outer = QHBoxLayout(self)
        outer.setContentsMargins(13, 11, 13, 11)
        outer.setSpacing(13)
        symbol = QLabel()
        symbol.setFixedSize(38, 38)
        symbol.setPixmap(icon_pixmap(icon, "#1267D0", 33))
        outer.addWidget(symbol)
        texts = QVBoxLayout()
        texts.setSpacing(4)
        texts.addWidget(make_label(title, 11, "#17375F", True))
        if show_reading:
            self.reading = make_label("— μm", 22, "#17375F", True)
            texts.addWidget(self.reading)
        self.detail = make_label(detail, 8, "#899BAE")
        self.detail.setWordWrap(True)
        texts.addWidget(self.detail)
        outer.addLayout(texts, 1)
        self.status = make_label("待检测", 12, "#8394A9", True)
        self.status.setMinimumWidth(60)
        self.status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        outer.addWidget(self.status)

    def set_result(self, state, detail=None):
        self.status.setText(state)
        self.status.setStyleSheet(f"color: {self.COLORS.get(state, '#8394A9')};")
        if detail is not None:
            self.detail.setText(detail)

    def set_reading(self, value_um):
        self.reading.setText("— μm" if value_um is None else f"{value_um:.6g} μm")




def evaluate_part_counts(detected, expected=None):
    """仅判断零件数量，不代表完整变速箱检测结论。

    detected: Counter 或 dict，键是整数类别 ID，值是该类别的检测框数量。
    返回 (state, detail, discrepancies)；未匹配期望数量时需人工复核。
    """
    expected = EXPECTED_PART_COUNTS if expected is None else expected
    parts = []
    discrepancies = []
    for class_id, (label, required) in expected.items():
        found = int(detected.get(class_id, 0))
        parts.append(f"{label} {found}/{required}")
        if found != required:
            discrepancies.append(f"{label}应为{required}，检测到{found}")
    state = "异常" if discrepancies else "合格"
    return state, "；".join(parts), discrepancies


class PartDetectionWorker(QThread):
    """后台推理：YOLO、磁盘保存都不阻塞 Qt 主线程。"""
    progress = pyqtSignal(str)
    modelReady = pyqtSignal(str)
    detectionReady = pyqtSignal(dict)
    failed = pyqtSignal(str)

    def __init__(self, model_path, image_path, parent=None, gearbox_model=None, inspection_id=None):
        super().__init__(parent)
        self.model_path = str(model_path)
        self.image_path = str(image_path)
        self.gearbox_model = gearbox_model
        self.inspection_id = inspection_id

    def run(self):
        try:
            weights = Path(self.model_path)
            photo = Path(self.image_path)
            if not weights.is_file():
                raise FileNotFoundError(f"找不到模型权重：{weights}")
            if not photo.is_file():
                raise FileNotFoundError(f"找不到 RGB 输入图片：{photo}")
            if self.isInterruptionRequested():
                return

            # 延迟导入，Qt 窗口可以先打开，依赖问题会反馈在运行日志中。
            from ultralytics import YOLO
            import torch
            import cv2
            model = YOLO(str(weights))
            names = model.names
            names_dict = (dict(names) if isinstance(names, dict)
                          else {idx: name for idx, name in enumerate(names)})
            names_dict = {int(key): str(value) for key, value in names_dict.items()}
            missing_ids = [i for i in EXPECTED_PART_COUNTS if i not in names_dict]
            if missing_ids:
                raise ValueError(f"权重类别 ID 中缺少 {missing_ids}；请先核对类别配置")
            label_display = "，".join(f"{i}={names_dict[i]}" for i in sorted(names_dict))
            self.progress.emit(f"模型已加载，类别：{label_display}")
            self.modelReady.emit(weights.name)
            if self.isInterruptionRequested():
                return

            device = (0 if torch.cuda.is_available() else "cpu") if PART_DEVICE == "auto" else PART_DEVICE
            self.progress.emit(f"开始推理：device={device}，imgsz={PART_IMGSZ}，conf={PART_CONF}")
            prediction = model.predict(
                source=str(photo), device=device, imgsz=PART_IMGSZ,
                conf=PART_CONF, iou=PART_IOU, verbose=False, save=False,
            )
            if not prediction:
                raise RuntimeError("模型未返回任何预测结果对象")
            if self.isInterruptionRequested():
                return
            result = prediction[0]
            counts = Counter()
            if result.boxes is not None and len(result.boxes):
                counts.update(int(i) for i in result.boxes.cls.cpu().tolist())
            state, detail, discrepancies = evaluate_part_counts(counts)

            # 保存 YOLO 真实输出。中文文件路径用 imencode(...).tofile，避免 imwrite 路径兼容问题。
            output_dir = PART_OUTPUT_ROOT / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            output_dir.mkdir(parents=True, exist_ok=True)
            annotated_path = output_dir / "part_detection_result.jpg"
            image_bgr = result.plot()
            encoded_ok, encoded = cv2.imencode(".jpg", image_bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not encoded_ok:
                raise OSError("无法编码 YOLO 检测结果图片")
            encoded.tofile(str(annotated_path))
            summary = {
                "gearbox_model": self.gearbox_model,
                "inspection_id": self.inspection_id,
                "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "mode": "真实模型（仅零件漏装）",
                "model_path": str(weights),
                "rgb_path": str(photo),  # 兼容第三版 JSON 字段：此处为第一检测面 RGB
                "second_face_rgb_path": str(photo),
                "result_image_path": str(annotated_path),
                "device": str(device),
                "imgsz": PART_IMGSZ,
                "conf": PART_CONF,
                "iou": PART_IOU,
                "model_names": names_dict,
                "detected_counts": {int(k): int(v) for k, v in counts.items()},
                "expected_counts": {i: {"name": name, "count": n}
                                    for i, (name, n) in EXPECTED_PART_COUNTS.items()},
                "part_state": state,
                "part_detail": detail,
                "discrepancies": discrepancies,
                "paint_state": "未接入",
                "thickness_state": "未接入",
                "overall_state": "未判定",
            }
            (output_dir / "part_detection_record.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            if not self.isInterruptionRequested():
                self.detectionReady.emit(summary)
        except Exception as exc:
            if not self.isInterruptionRequested():
                self.failed.emit(f"{type(exc).__name__}: {exc}")


class PaintDetectionWorker(QThread):
    """后台执行 YOLOv8-seg 漆面漏喷分割推理。"""
    progress = pyqtSignal(str)
    modelReady = pyqtSignal(str)
    detectionReady = pyqtSignal(dict)
    failed = pyqtSignal(str)

    def __init__(self, model_path, image_path, parent=None, gearbox_model=None, inspection_id=None):
        super().__init__(parent)
        self.model_path = str(model_path)
        self.image_path = str(image_path)
        self.gearbox_model = gearbox_model
        self.inspection_id = inspection_id

    def run(self):
        try:
            weights = Path(self.model_path)
            photo = Path(self.image_path)
            if not weights.is_file():
                raise FileNotFoundError(f"找不到漆面漏喷模型权重：{weights}")
            if not photo.is_file():
                raise FileNotFoundError(f"找不到第一检测面 RGB 输入图片：{photo}")
            if self.isInterruptionRequested():
                return

            from ultralytics import YOLO
            import torch
            import cv2

            model = YOLO(str(weights))
            names = model.names
            names_dict = (dict(names) if isinstance(names, dict)
                          else {idx: name for idx, name in enumerate(names)})
            names_dict = {int(key): str(value) for key, value in names_dict.items()}
            task = getattr(model, "task", "unknown") or "unknown"
            if task not in ("segment", "unknown"):
                raise ValueError(f"当前权重任务类型为 {task!r}，不是 YOLO 分割模型。请确认所选 best.pt。")
            label_display = "，".join(f"{i}={names_dict[i]}" for i in sorted(names_dict)) or "未读取到类别名"
            if names_dict and not any(("missing" in name.lower()) or ("漏喷" in name) for name in names_dict.values()):
                self.progress.emit("注意：当前权重类别名中未发现 missing/漏喷，请核对训练类别定义；仍将显示模型输出供人工检查。")
            self.progress.emit(f"漏喷分割模型已加载，task={task}，类别：{label_display}")
            self.modelReady.emit(weights.name)
            if self.isInterruptionRequested():
                return

            device = (0 if torch.cuda.is_available() else "cpu") if PAINT_DEVICE == "auto" else PAINT_DEVICE
            self.progress.emit(f"开始漏喷分割推理：device={device}，imgsz={PAINT_IMGSZ}，conf={PAINT_CONF}，iou={PAINT_IOU}")
            predictions = model.predict(
                source=str(photo), device=device, imgsz=PAINT_IMGSZ,
                conf=PAINT_CONF, iou=PAINT_IOU, verbose=False, save=False,
            )
            if not predictions:
                raise RuntimeError("漏喷模型未返回预测结果对象")
            if self.isInterruptionRequested():
                return
            result = predictions[0]
            detections = []
            counts = Counter()
            confidences = []
            if result.boxes is not None and len(result.boxes):
                class_ids = [int(value) for value in result.boxes.cls.cpu().tolist()]
                confidences = [float(value) for value in result.boxes.conf.cpu().tolist()]
                counts.update(class_ids)
                for idx, class_id in enumerate(class_ids):
                    detections.append({
                        "class_id": class_id,
                        "class_name": names_dict.get(class_id, str(class_id)),
                        "confidence": confidences[idx],
                    })
            mask_count = 0
            if getattr(result, "masks", None) is not None and getattr(result.masks, "data", None) is not None:
                mask_count = int(len(result.masks.data))

            # 当前训练集只定义 missing（漏喷）类别：检出目标视为疑似漏喷，需人工复核；
            # 没有检出目标只表示模型未发现，不应作为整机合格结论。
            detected_count = sum(counts.values())
            state = "异常" if detected_count > 0 else "合格"
            if detected_count > 0:
                class_summary = "、".join(
                    f"{names_dict.get(cid, str(cid))} {count}处" for cid, count in sorted(counts.items())
                )
                max_conf = max(confidences) if confidences else 0.0
                detail = f"检出{detected_count}处疑似漏喷区域（{class_summary}，最高置信度 {max_conf:.2f}），需复核"
            else:
                detail = "模型未检出漏喷目标；受训练样本与反光影响，仍建议人工复核"

            output_dir = PAINT_OUTPUT_ROOT / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            output_dir.mkdir(parents=True, exist_ok=True)
            annotated_path = output_dir / "paint_detection_result.jpg"
            image_bgr = result.plot()
            encoded_ok, encoded = cv2.imencode(".jpg", image_bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not encoded_ok:
                raise OSError("无法编码 YOLOv8-seg 漏喷结果图片")
            encoded.tofile(str(annotated_path))
            summary = {
                "gearbox_model": self.gearbox_model,
                "inspection_id": self.inspection_id,
                "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "mode": "真实模型（仅漆面漏喷 YOLOv8-seg）",
                "model_path": str(weights),
                "rgb_path": str(photo),
                "first_face_rgb_path": str(photo),
                "result_image_path": str(annotated_path),
                "device": str(device),
                "task": str(task),
                "imgsz": PAINT_IMGSZ,
                "conf": PAINT_CONF,
                "iou": PAINT_IOU,
                "model_names": names_dict,
                "detected_counts": {int(k): int(v) for k, v in counts.items()},
                "detection_count": int(detected_count),
                "mask_count": int(mask_count),
                "detections": detections,
                "max_confidence": max(confidences) if confidences else None,
                "paint_state": state,
                "paint_detail": detail,
                "part_state": "未在本次任务运行",
                "thickness_state": "未接入",
                "overall_state": "未判定",
                "warning": "模型仅训练 missing 类别；无检测不等于整机合格，结果需结合现场验证和人工复核。",
            }
            (output_dir / "paint_detection_record.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            if not self.isInterruptionRequested():
                self.detectionReady.emit(summary)
        except Exception as exc:
            if not self.isInterruptionRequested():
                self.failed.emit(f"{type(exc).__name__}: {exc}")


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.records = []
        self.results = {}
        self.part_data = None
        self.paint_data = None
        self.part_model_path = Path(PART_MODEL_PATH)
        self.paint_model_path = Path(PAINT_MODEL_PATH)
        self.worker = None
        self.active_task = None
        self.running = False
        self.cancel_requested = False
        self.close_when_finished = False
        self.completed = False
        self.sidebar_user_choice = None
        self.setWindowTitle(APP_TITLE + " · 双模型检测版")
        self.resize(1500, 900)
        self.setMinimumSize(880, 610)
        self._build_ui()
        self._connect_signals()
        self.clock_timer = QTimer(self)
        self.clock_timer.timeout.connect(self._update_clock)
        self.clock_timer.start(1000)
        self._update_clock()
        self.sidebar.select_route("home")
        self._reset_results()
        self.log("界面初始化完成：零件漏装 YOLOv8s 与漆面漏喷 YOLOv8-seg 已接入调用流程。")
        self.log(f"预设漏装模型路径：{self.part_model_path}")
        self.log(f"预设漏喷模型路径：{self.paint_model_path}")
        self.log("第一面海康 RGB 用于漏喷检测；第二面海康 RGB 用于漏装检测。")
        self.log("测厚点模型与第二面位姿接口待接入；单项模型结果不代表整机综合合格。")

    def _build_ui(self):
        root = QWidget()
        root.setObjectName("rootWidget")
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(0)
        root_layout.addWidget(self._build_header())
        body = QWidget()
        body_layout = QHBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(0)
        self.sidebar = Sidebar(NAVIGATION)
        body_layout.addWidget(self.sidebar)
        self.pages = QStackedWidget()
        self.pages.setObjectName("pageStack")
        body_layout.addWidget(self.pages, 1)
        self.page_by_route = {
            "home": self._build_home_page(),
            "records": self._build_records_page(),
            "devices": self._build_devices_page(),
            "settings": self._build_settings_page(),
        }
        # 用户可在 NAVIGATION 中添加新菜单；未知路由先显示占位页，
        # 后续把相应 QWidget 接到 page_by_route 即可。
        for group in NAVIGATION:
            for item in group.get("items", []):
                route = item["route"]
                if route not in self.page_by_route:
                    self.page_by_route[route] = self._build_placeholder_page(item["title"])
        for route, page in self.page_by_route.items():
            self.pages.addWidget(page)
        root_layout.addWidget(body, 1)
        self.setStyleSheet(STYLE)

    def _build_header(self):
        bar = QFrame()
        bar.setObjectName("topBar")
        bar.setFixedHeight(72)
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(22, 0, 23, 0)
        layout.setSpacing(14)
        self.btn_sidebar = QPushButton()
        self.btn_sidebar.setObjectName("headerIconButton")
        self.btn_sidebar.setFixedSize(38, 38)
        self.btn_sidebar.setIcon(QIcon(icon_pixmap("menu", "#D2E7FF", 22)))
        self.btn_sidebar.setToolTip("展开 / 折叠左侧导航")
        layout.addWidget(self.btn_sidebar)
        layout.addWidget(make_icon_label("logo", "#2997FA", 30))
        self.header_title = make_label(APP_TITLE, 17, "#FFFFFF", True)
        layout.addWidget(self.header_title)
        layout.addStretch(1)
        self.chip_system = make_label("●  单项检测模式", 10, "#C5DDFC", True)
        self.chip_model = make_label("●  漏装模型：待验证", 10, "#EDC58D", True)
        self.chip_paint = make_label("●  漏喷模型：待验证", 10, "#EDC58D", True)
        self.chip_device = make_label("●  设备未连接", 10, "#EDC58D", True)
        for label in (self.chip_system, self.chip_model, self.chip_paint, self.chip_device):
            label.setObjectName("topChip")
            label.setContentsMargins(9, 5, 9, 5)
            layout.addWidget(label)
        self.clock_label = make_label("", 10, "#D2E4F9")
        layout.addWidget(self.clock_label)
        return bar

    def _scroll_page(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setObjectName("contentScroll")
        page = QWidget()
        page.setObjectName("contentPage")
        scroll.setWidget(page)
        column = QVBoxLayout(page)
        column.setContentsMargins(18, 18, 18, 16)
        column.setSpacing(13)
        return scroll, column

    def _build_home_page(self):
        scroll, column = self._scroll_page()
        line = QHBoxLayout()
        titles = QVBoxLayout()
        titles.setSpacing(4)
        titles.addWidget(make_label("检测总览", 17, "#0D315B", True))
        titles.addWidget(make_label("第一检测面 RGB 漏装检测 · 第二检测面 RGB 漏喷分割 · 两张结果图可点击放大", 9, "#8195AA"))
        line.addLayout(titles)
        line.addStretch(1)
        hint = make_label("漏装与漏喷模型已接入；漆膜厚度测点分析待接入", 9, "#B16A18")
        line.addWidget(hint)
        column.addLayout(line)

        mid = QHBoxLayout()
        mid.setSpacing(12)
        image_section = card_frame()
        left = QVBoxLayout(image_section)
        left.setContentsMargins(14, 14, 14, 14)
        left.setSpacing(12)
        title, title_layout = card_heading("image", "图像展示区", "两张 RGB 输入 + 两张模型结果 · 输入图点击导入，结果图点击放大")
        self.btn_import = QPushButton("导入图片")
        self.btn_import.setObjectName("minorButton")
        self.btn_import.setIcon(QIcon(icon_pixmap("upload", "#155DC1", 17)))
        title_layout.addWidget(self.btn_import)
        left.addWidget(title)
        # 上排：第一面 RGB / 第二面 RGB；下排：漏装结果 / 漏喷结果。
        # 第二面的 RGB 仅预留给漏喷及测厚点分析，与第一面的漏装模型输入完全独立。
        image_grid = QGridLayout()
        image_grid.setHorizontalSpacing(9)
        image_grid.setVerticalSpacing(9)
        self.image_cards = {}
        for index, (key, title_text) in enumerate(IMAGE_SLOTS):
            card = ImageCard(title_text, key)
            self.image_cards[key] = card
            image_grid.addWidget(card, index // 2, index % 2)
        image_grid.setColumnStretch(0, 1)
        image_grid.setColumnStretch(1, 1)
        image_grid.setRowStretch(0, 1)
        image_grid.setRowStretch(1, 1)
        left.addLayout(image_grid, 1)
        image_section.setMinimumHeight(505)
        mid.addWidget(image_section, 17)

        results_section = card_frame()
        right = QVBoxLayout(results_section)
        right.setContentsMargins(14, 14, 14, 14)
        right.setSpacing(11)
        right_title, right_title_layout = card_heading("check", "检测结果")
        self.btn_report = QPushButton("导出单项报告")
        self.btn_report.setObjectName("minorButton")
        self.btn_report.setEnabled(False)
        right_title_layout.addWidget(self.btn_report)
        right.addWidget(right_title)
        self.result_rows = {
            "part": ResultRow("bolt", "零件漏装检测", "等待导入第一检测面 RGB 图像"),
            "paint": ResultRow("paint", "漆面漏喷检测", "等待第二检测面 RGB 图像并运行 YOLOv8-seg"),
            "thickness": ResultRow("layers", "漆膜厚度检测", "待接入第二检测面的测厚点分析",
                                   show_reading=True),
        }
        for row in self.result_rows.values():
            right.addWidget(row)
        right.addStretch(1)
        self.final_card = QFrame()
        self.final_card.setObjectName("finalWaiting")
        final = QVBoxLayout(self.final_card)
        final.setContentsMargins(14, 12, 14, 12)
        final.setSpacing(4)
        final.addWidget(make_label("综合质量判定", 10, "#546F91", True))
        self.final_result = QLabel("--")
        self.final_result.setAlignment(Qt.AlignCenter)
        self.final_result.setObjectName("finalLabel")
        final.addWidget(self.final_result)
        self.final_description = make_label("等待全部项目完成", 9, "#7F92A7")
        self.final_description.setAlignment(Qt.AlignCenter)
        final.addWidget(self.final_description)
        right.addWidget(self.final_card)
        mid.addWidget(results_section, 10)
        column.addLayout(mid, 1)

        controls = card_frame()
        control_layout = QHBoxLayout(controls)
        control_layout.setContentsMargins(15, 10, 15, 10)
        control_layout.setSpacing(11)
        control_layout.addWidget(make_icon_label("settings", "#176FE5", 20))
        control_layout.addWidget(make_label("操作控制", 13, "#0C2C57", True))
        control_layout.addStretch(1)
        self.btn_start = QPushButton("开始漏装检测")
        self.btn_start.setObjectName("primaryButton")
        self.btn_start.setIcon(QIcon(icon_pixmap("play", "#FFFFFF", 18)))
        self.btn_start_paint = QPushButton("开始漏喷检测")
        self.btn_start_paint.setObjectName("paintButton")
        self.btn_start_paint.setIcon(QIcon(icon_pixmap("play", "#FFFFFF", 18)))
        self.btn_stop = QPushButton("停止检测")
        self.btn_stop.setObjectName("secondaryButton")
        self.btn_stop.setIcon(QIcon(icon_pixmap("stop", "#5B718A", 17)))
        self.btn_clear = QPushButton("清除结果")
        self.btn_clear.setObjectName("minorButton")
        self.btn_clear.setIcon(QIcon(icon_pixmap("trash", "#155DC1", 17)))
        self.btn_start.setMinimumHeight(39)
        self.btn_start_paint.setMinimumHeight(39)
        self.btn_stop.setMinimumHeight(39)
        self.btn_clear.setMinimumHeight(39)
        self.btn_stop.setEnabled(False)
        for button in (self.btn_start, self.btn_start_paint, self.btn_stop, self.btn_clear):
            control_layout.addWidget(button)
        column.addWidget(controls)

        log_card = card_frame()
        log_layout = QVBoxLayout(log_card)
        log_layout.setContentsMargins(14, 12, 14, 12)
        log_layout.setSpacing(8)
        log_title, log_title_layout = card_heading("file", "运行日志")
        self.btn_log_clear = QPushButton("清空日志")
        self.btn_log_clear.setObjectName("textButton")
        log_title_layout.addWidget(self.btn_log_clear)
        log_layout.addWidget(log_title)
        self.log_text = QPlainTextEdit()
        self.log_text.setObjectName("logText")
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumBlockCount(1000)
        self.log_text.setMinimumHeight(112)
        log_layout.addWidget(self.log_text)
        column.addWidget(log_card)
        return scroll

    def _simple_page(self, heading, desc):
        scroll, column = self._scroll_page()
        column.addWidget(make_label(heading, 17, "#0D315B", True))
        column.addWidget(make_label(desc, 10, "#8195AA"))
        return scroll, column

    def _build_placeholder_page(self, title):
        scroll, column = self._simple_page(title, "功能页面已预留，尚未接入具体业务逻辑。")
        column.addStretch()
        return scroll

    def _build_records_page(self):
        scroll, column = self._simple_page("检测记录", "记录本次软件运行以来完成的漏装/漏喷单项推理；不代表整机综合质量判定。")
        frame = card_frame()
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(18, 16, 18, 16)
        top = QHBoxLayout()
        top.addWidget(make_label("本次运行记录", 13, "#0C2C57", True))
        top.addStretch()
        self.btn_export_csv = QPushButton("导出 CSV")
        self.btn_export_csv.setObjectName("minorButton")
        top.addWidget(self.btn_export_csv)
        layout.addLayout(top)
        self.history_table = QTableWidget(0, 4)
        self.history_table.setHorizontalHeaderLabels(["时间", "模式", "综合判定", "检测说明"])
        self.history_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.history_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.history_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.history_table.setAlternatingRowColors(True)
        self.history_table.verticalHeader().setVisible(False)
        layout.addWidget(self.history_table)
        column.addWidget(frame, 1)
        return scroll

    def _build_devices_page(self):
        scroll, column = self._simple_page("设备状态", "第一版界面不执行任何设备控制指令。")
        frame = card_frame()
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(15)
        layout.addWidget(make_label("设备连接概况", 13, "#0C2C57", True))
        for name, desc in [
            ("工业相机", "尚未接入采集 SDK"),
            ("深度相机", "尚未接入定位接口"),
            ("六自由度机械臂", "尚未接入控制接口"),
            ("AGV 小车", "尚未接入通信接口"),
            ("漆膜测厚仪", "尚未接入测量数据接口"),
        ]:
            row = QFrame()
            row.setObjectName("resultRow")
            h = QHBoxLayout(row)
            h.addWidget(make_label(name, 11, "#183A62", True))
            h.addStretch()
            h.addWidget(make_label(desc, 9, "#8095AA"))
            h.addWidget(make_label("未连接", 10, "#B57329", True))
            layout.addWidget(row)
        column.addWidget(frame)
        column.addStretch()
        return scroll

    def _build_settings_page(self):
        scroll, column = self._simple_page("系统设置", "配置漏装与漏喷模型；漆膜厚度分析和设备接口仍待接入。")
        frame = card_frame()
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(15)
        layout.addWidget(make_label("基础信息", 13, "#0C2C57", True))
        for label, value in [
            ("运行模式", "YOLOv8s 漏装与 YOLOv8-seg 漏喷单项检测；不输出整机综合 OK/NG"),
            ("第一检测面", "导入第一面 RGB，供 YOLOv8s 漏装模型真实推理"),
            ("第二检测面", "导入第二面 RGB，供 YOLOv8-seg 漏喷模型推理；测厚点分析待接入"),
            ("检测结果图", "漏装和漏喷结果均由对应模型自动生成；点击结果图可放大查看"),
            ("零件判定", "0:小零件=1；1:竖杆=1；2:线束=1"),
            ("漏装推理参数", f"imgsz={PART_IMGSZ}，conf={PART_CONF}，iou={PART_IOU}，device={PART_DEVICE}"),
            ("漏喷推理参数", f"imgsz={PAINT_IMGSZ}，conf={PAINT_CONF}，iou={PAINT_IOU}，device={PAINT_DEVICE}"),
            ("左侧导航配置", "脚本顶部 NAVIGATION"),
            ("部署环境", "银河麒麟 V10 SP1 / Python 3.10 / PyQt5"),
        ]:
            row = QHBoxLayout()
            field = make_label(label, 10, "#5E7893", True)
            field.setMinimumWidth(140)
            row.addWidget(field)
            row.addWidget(make_label(value, 10, "#203D60"), 1)
            layout.addLayout(row)
        model_box = card_frame()
        mlayout = QVBoxLayout(model_box)
        mlayout.setContentsMargins(20, 18, 20, 18)
        mlayout.addWidget(make_label("漏装检测权重文件", 13, "#0C2C57", True))
        self.model_path_label = make_label(str(self.part_model_path), 9, "#244967")
        self.model_path_label.setWordWrap(True)
        mlayout.addWidget(self.model_path_label)
        self.btn_choose_model = QPushButton("选择漏装模型文件 best.pt")
        self.btn_choose_model.setObjectName("minorButton")
        mlayout.addWidget(self.btn_choose_model)
        mlayout.addWidget(make_label("注：必须与训练时的类别 ID 定义一致，否则判断会出错。", 9, "#B16A18"))
        paint_model_box = card_frame()
        paint_layout = QVBoxLayout(paint_model_box)
        paint_layout.setContentsMargins(20, 18, 20, 18)
        paint_layout.addWidget(make_label("漆面漏喷 YOLOv8-seg 权重文件", 13, "#0C2C57", True))
        self.paint_model_path_label = make_label(str(self.paint_model_path), 9, "#244967")
        self.paint_model_path_label.setWordWrap(True)
        paint_layout.addWidget(self.paint_model_path_label)
        self.btn_choose_paint_model = QPushButton("选择漏喷模型文件 best.pt")
        self.btn_choose_paint_model.setObjectName("minorButton")
        paint_layout.addWidget(self.btn_choose_paint_model)
        paint_layout.addWidget(make_label("当前数据集主要训练 missing（漏喷）类别；检出区域标记为疑似异常，无检出也建议人工复核。", 9, "#B16A18"))
        column.addWidget(frame)
        column.addWidget(model_box)
        column.addWidget(paint_model_box)
        column.addStretch()
        return scroll

    def _connect_signals(self):
        self.sidebar.navigationRequested.connect(self._open_page)
        self.btn_sidebar.clicked.connect(self._toggle_sidebar)
        for tile in self.image_cards.values():
            tile.imageRequested.connect(self.on_image_clicked)
        self.btn_import.clicked.connect(self._import_menu)
        self.btn_start.clicked.connect(self.start_part_detection)
        self.btn_start_paint.clicked.connect(self.start_paint_detection)
        self.btn_stop.clicked.connect(self.stop_part_detection)
        self.btn_choose_model.clicked.connect(self.choose_part_model)
        self.btn_choose_paint_model.clicked.connect(self.choose_paint_model)
        self.btn_clear.clicked.connect(self.clear_results)
        self.btn_log_clear.clicked.connect(self.log_text.clear)
        self.btn_report.clicked.connect(self.export_report)
        self._connect_record_actions()

    def _connect_record_actions(self):
        self.btn_export_csv.clicked.connect(self.export_csv)

    def _open_page(self, route):
        page = self.page_by_route.get(route)
        if page is not None:
            self.pages.setCurrentWidget(page)

    def _toggle_sidebar(self):
        self.sidebar.set_collapsed(not self.sidebar.collapsed)
        self.sidebar_user_choice = self.sidebar.collapsed

    def resizeEvent(self, event):
        super().resizeEvent(event)
        # 自动折叠，用户手动选择后保留选择。
        if hasattr(self, "sidebar") and self.sidebar_user_choice is None:
            self.sidebar.set_collapsed(self.width() < 1120)
        if hasattr(self, "chip_device"):
            self.chip_device.setVisible(self.width() >= 1270)
            self.chip_paint.setVisible(self.width() >= 1160)
            self.chip_model.setVisible(self.width() >= 1060)

    def _update_clock(self):
        self.clock_label.setText(datetime.now().strftime("%Y-%m-%d  %H:%M:%S"))

    def log(self, message):
        self.log_text.appendPlainText(f"[{datetime.now():%H:%M:%S}]  {message}")

    def _import_menu(self):
        from PyQt5.QtWidgets import QMenu
        menu = QMenu(self)
        for key, title in INPUT_SLOTS:
            action = menu.addAction("导入" + title)
            action.setData(key)
        chosen = menu.exec_(self.btn_import.mapToGlobal(self.btn_import.rect().bottomLeft()))
        if chosen:
            self.import_image(chosen.data())

    def on_image_clicked(self, key):
        """输入图单击时导入；模型结果图单击时只打开大图查看器。"""
        if key in ("part_result", "paint_result"):
            canvas = self.image_cards[key].canvas
            if not canvas.file_path:
                label = dict(IMAGE_SLOTS).get(key, "检测结果图")
                AppNotice.information(self, "结果图尚未生成", f"{label}由对应模型自动生成，不能手动导入。请先运行相应检测。")
                return
            ImageViewerDialog(dict(IMAGE_SLOTS).get(key, "检测结果图"), canvas.file_path, self).exec_()
            return
        self.import_image(key)

    def import_image(self, key):
        title = dict(IMAGE_SLOTS).get(key)
        if not title or key not in dict(INPUT_SLOTS):
            return
        if self.worker is not None and self.worker.isRunning():
            AppNotice.information(self, "正在推理", "推理尚未结束，请先等待后台线程结束。")
            return
        filter_text = "图片 (*.png *.jpg *.jpeg *.bmp *.webp *.tif *.tiff);;所有文件 (*)"
        path, _ = QFileDialog.getOpenFileName(
            self, f"选择{title}", str(Path.home()), filter_text,
        )
        if not path:
            return
        if not self.image_cards[key].canvas.set_picture(path, source="RGB 手动导入"):
            AppNotice.warning(self, "读取失败", "图片无法读取。请使用 RGB 图片或常规图像文件（PNG/JPG/BMP/TIFF）。")
            return
        self.log(f"已导入{title}：{Path(path).name}")
        if key == "face1":
            self.image_cards["part_result"].canvas.clear_picture()
            self._reset_part_result()
            self._set_summary("--", "第一检测面已更新；请重新运行漏装检测，综合判定仍不可用")
            self.log("第一检测面已更新：旧漏装结果图已清除；第二检测面及漏喷结果保持不变。")
        elif key == "face2":
            self.image_cards["paint_result"].canvas.clear_picture()
            self._reset_paint_result()
            self._set_summary("--", "第二检测面已更新；请重新运行漏喷检测，测厚模块仍未接入")
            self.log("第二检测面已更新：旧漏喷结果图已清除；第一检测面及漏装结果保持不变。")

    def _set_summary(self, value, desc, kind="waiting"):
        self.final_result.setText(value)
        self.final_description.setText(desc)
        # 直接更新结果字色，避免切换 objectName 后子控件样式缓存不刷新。
        color = {"waiting": "#546F91", "good": "#07965A",
                 "bad": "#D93645", "stopped": "#A47A30"}.get(kind, "#546F91")
        self.final_result.setStyleSheet(
            f"background: transparent; color: {color}; font-size: 37px; font-weight: 800;"
        )
        self.final_card.setObjectName({
            "waiting": "finalWaiting", "good": "finalGood",
            "bad": "finalBad", "stopped": "finalStopped",
        }.get(kind, "finalWaiting"))
        self.final_card.style().unpolish(self.final_card)
        self.final_card.style().polish(self.final_card)
        self.final_card.update()

    def _reset_part_result(self):
        self.result_rows["part"].set_result("待检测", "等待第一检测面 RGB 图像并运行 YOLOv8s 漏装模型")
        self.results.pop("part", None)
        self.part_data = None
        self.completed = False
        self.btn_report.setEnabled(False)

    def _reset_paint_result(self):
        self.result_rows["paint"].set_result("待检测", "等待第二检测面 RGB 图像并运行 YOLOv8-seg 漆面漏喷模型")
        self.results.pop("paint", None)
        self.paint_data = None

    def _reset_results(self):
        self._reset_part_result()
        self._reset_paint_result()
        self.result_rows["thickness"].set_result("未接入", "漆膜厚度测点分析与测厚仪接口尚未接入")
        self._set_summary("--", "漏装和漏喷可单项检测；漆膜厚度尚未接入，不输出整机综合结论")

    def choose_part_model(self):
        if self.worker is not None and self.worker.isRunning():
            AppNotice.information(self, "正在推理", "请在推理结束后修改模型文件。")
            return
        path, _ = QFileDialog.getOpenFileName(
            self, "选择 YOLOv8s 漏装权重", str(self.part_model_path.parent),
            "PyTorch 权重 (*.pt);;所有文件 (*)"
        )
        if not path:
            return
        self.part_model_path = Path(path)
        self.model_path_label.setText(path)
        self.chip_model.setText("●  漏装模型：待验证")
        self._reset_part_result()
        self.image_cards["part_result"].canvas.clear_picture()
        self.chip_model.setText("●  漏装模型：待验证")
        self.log(f"已切换漏装模型：{path}。下次检测时验证并加载。")

    def start_part_detection(self):
        if self.worker is not None and self.worker.isRunning():
            return
        canvas = self.image_cards["face1"].canvas
        if not canvas.file_path:
            AppNotice.information(self, "需要第一检测面图像", "请先点击左上角第一检测面，导入用于漏装检测的 RGB 图片。")
            self.import_image("face1")
            if not canvas.file_path:
                return
        if not self.part_model_path.is_file():
            AppNotice.warning(
                self, "权重文件不存在",
                f"未找到漏装模型：\n{self.part_model_path}\n\n"
                "请核对硬盘挂载路径及 best.pt 文件名；也可在‘系统设置’选择实际文件。"
            )
            self.log(f"无法开始推理：找不到权重 {self.part_model_path}")
            return
        self._reset_part_result()
        self.image_cards["part_result"].canvas.clear_picture()
        self.cancel_requested = False
        self.running = True
        self.active_task = "part"
        self.btn_start.setEnabled(False)
        self.btn_start_paint.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_clear.setEnabled(False)
        self.btn_import.setEnabled(False)
        self.result_rows["part"].set_result("检测中", "正在加载模型并执行 YOLO 推理...")
        self._set_summary("--", "零件漏装检测中；漏喷与漆膜厚度结果不纳入本次任务")
        self.chip_model.setText("●  漏装模型：加载中")
        self.log(f"开始真实漏装检测，第一检测面 RGB：{canvas.file_path}")
        self.worker = PartDetectionWorker(self.part_model_path, canvas.file_path, self)
        self.worker.progress.connect(self.log)
        self.worker.modelReady.connect(self._on_model_loaded)
        self.worker.detectionReady.connect(self._on_part_ready)
        self.worker.failed.connect(self._on_part_error)
        self.worker.finished.connect(self._on_worker_finished)
        self.worker.start()

    def choose_paint_model(self):
        if self.worker is not None and self.worker.isRunning():
            AppNotice.information(self, "正在推理", "请在推理结束后修改模型文件。")
            return
        path, _ = QFileDialog.getOpenFileName(
            self, "选择 YOLOv8-seg 漆面漏喷权重", str(self.paint_model_path.parent),
            "PyTorch 权重 (*.pt);;所有文件 (*)"
        )
        if not path:
            return
        self.paint_model_path = Path(path)
        self.paint_model_path_label.setText(path)
        self.chip_paint.setText("●  漏喷模型：待验证")
        self._reset_paint_result()
        self.image_cards["paint_result"].canvas.clear_picture()
        self.log(f"已切换漏喷模型：{path}。下次漏喷检测时验证并加载。")

    def start_paint_detection(self):
        if self.worker is not None and self.worker.isRunning():
            AppNotice.information(self, "检测正在运行", "当前模型推理尚未结束，请完成或停止后再运行另一个模型。")
            return
        canvas = self.image_cards["face2"].canvas
        if not canvas.file_path:
            AppNotice.information(self, "需要第二检测面图像", "请先点击第二检测面，导入用于漆面漏喷检测的 RGB 图片。")
            self.import_image("face2")
            if not canvas.file_path:
                return
        if not self.paint_model_path.is_file():
            AppNotice.warning(
                self, "权重文件不存在",
                f"未找到漆面漏喷模型：\n{self.paint_model_path}\n\n"
                "请核对硬盘挂载路径及 best.pt 文件名；也可在‘系统设置’选择实际文件。"
            )
            self.log(f"无法开始漏喷推理：找不到权重 {self.paint_model_path}")
            return
        self._reset_paint_result()
        self.image_cards["paint_result"].canvas.clear_picture()
        self.cancel_requested = False
        self.running = True
        self.active_task = "paint"
        self.btn_start.setEnabled(False)
        self.btn_start_paint.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_clear.setEnabled(False)
        self.btn_import.setEnabled(False)
        self.result_rows["paint"].set_result("检测中", "正在加载 YOLOv8-seg 并执行漏喷分割推理...")
        self._set_summary("--", "漆面漏喷检测中；漆膜厚度分析尚未接入")
        self.chip_paint.setText("●  漏喷模型：加载中")
        self.log(f"开始真实漏喷检测，第二检测面 RGB：{canvas.file_path}")
        self.worker = PaintDetectionWorker(self.paint_model_path, canvas.file_path, self)
        self.worker.progress.connect(self.log)
        self.worker.modelReady.connect(self._on_paint_model_loaded)
        self.worker.detectionReady.connect(self._on_paint_ready)
        self.worker.failed.connect(self._on_paint_error)
        self.worker.finished.connect(self._on_worker_finished)
        self.worker.start()

    def _on_paint_model_loaded(self, name):
        if not self.cancel_requested:
            self.chip_paint.setText("●  漏喷模型：已加载")

    def _on_paint_ready(self, data):
        if self.cancel_requested:
            return
        result_path = data["result_image_path"]
        if not self.image_cards["paint_result"].canvas.set_picture(result_path, source="YOLOv8-seg 真实输出"):
            self._on_paint_error(f"漏喷检测完成，但无法加载结果图：{result_path}")
            return
        self.paint_data = data
        self.results["paint"] = data["paint_state"]
        self.result_rows["paint"].set_result(data["paint_state"], data["paint_detail"])
        self._set_summary("--", "漏喷模型已完成；等待其余项目完成后形成综合结论")
        self.log(f"漏喷结果：{data['paint_state']}；{data['paint_detail']}")
        self.log(f"漏喷模型类别：{data['model_names']}；目标数={data['detection_count']}，分割掩膜数={data['mask_count']}")
        self.log(f"漏喷结果图与 JSON 记录已保存：{Path(result_path).parent}")
        self.log("注意：当前模型主要训练 missing（漏喷）类别；检出区域需复核，无检出不代表整机合格。")
        record = [data["time"], "真实漆面漏喷单项", "未判定", f"漏喷：{data['paint_state']}；{data['paint_detail']}"]
        self.records.append(record)
        self._append_history(record)

    def _on_paint_error(self, message):
        if self.cancel_requested:
            return
        self.result_rows["paint"].set_result("失败", "模型加载或分割推理失败，请查看运行日志")
        self._set_summary("--", "漏喷检测失败；不输出综合质量判定")
        self.chip_paint.setText("●  漏喷模型：错误")
        self.log("漏喷检测出错：" + message)
        AppNotice.warning(self, "漆面漏喷检测失败", message)

    def _on_model_loaded(self, name):
        if not self.cancel_requested:
            self.chip_model.setText("●  漏装模型：已加载")

    def _on_part_ready(self, data):
        if self.cancel_requested:
            return
        result_path = data["result_image_path"]
        if not self.image_cards["part_result"].canvas.set_picture(result_path, source="YOLO 真实输出"):
            self._on_part_error(f"检测完成，但无法加载结果图：{result_path}")
            return
        self.part_data = data
        self.results["part"] = data["part_state"]
        self.result_rows["part"].set_result(data["part_state"], data["part_detail"])
        self._set_summary("--", "漏装模型已完成；等待其余项目完成后形成综合结论")
        self.completed = True  # 指单项可导出报告，不代表综合任务完成。
        self.btn_report.setEnabled(True)
        self.log(f"漏装结果：{data['part_state']}；{data['part_detail']}")
        if data["discrepancies"]:
            self.log("数量不匹配（需人工复核）：" + "；".join(data["discrepancies"]))
        self.log(f"结果图与 JSON 记录已保存：{Path(result_path).parent}")
        self.log("综合质量判定等待漏喷、测厚和漏装三项完整结果。")
        current_time = data["time"]
        self.records.append([current_time, "真实漏装单项", "未判定", f"漏装：{data['part_state']}；{data['part_detail']}"])
        self._append_history(self.records[-1])

    def _on_part_error(self, message):
        if self.cancel_requested:
            return
        self.result_rows["part"].set_result("失败", "模型加载或推理失败，请查看运行日志")
        self._set_summary("--", "漏装检测失败，无法形成任何综合结论")
        self.chip_model.setText("●  漏装模型：错误")
        self.log("漏装检测出错：" + message)
        AppNotice.warning(self, "漏装检测失败", message)

    def _on_worker_finished(self):
        task = self.active_task
        if self.cancel_requested:
            self.log(f"后台{('漏装' if task == 'part' else '漏喷')}任务已退出，本次结果不予采用。")
        self.running = False
        self.btn_start.setEnabled(True)
        self.btn_start_paint.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.btn_import.setEnabled(True)
        self.btn_clear.setEnabled(True)
        if task == "part":
            if self.cancel_requested:
                self.chip_model.setText("●  漏装模型：已停止")
            elif self.part_data is not None:
                self.chip_model.setText("●  漏装模型：已验证")
        elif task == "paint":
            if self.cancel_requested:
                self.chip_paint.setText("●  漏喷模型：已停止")
            elif self.paint_data is not None:
                self.chip_paint.setText("●  漏喷模型：已验证")
        worker = self.worker
        self.worker = None
        self.active_task = None
        if worker is not None:
            worker.deleteLater()
        if self.close_when_finished:
            self.close_when_finished = False
            self.close()

    def stop_part_detection(self):
        if self.worker is None or not self.worker.isRunning():
            return
        self.cancel_requested = True
        self.worker.requestInterruption()
        self.btn_stop.setEnabled(False)
        if self.active_task == "paint":
            self.result_rows["paint"].set_result("已停止", "已请求停止，不采用本次分割推理输出")
            self.chip_paint.setText("●  漏喷模型：停止中")
        else:
            self.result_rows["part"].set_result("已停止", "已请求停止，不采用本次推理输出")
            self.chip_model.setText("●  漏装模型：停止中")
        self._set_summary("--", "检测已停止；不输出质量判定", "stopped")
        self.log("已请求停止：若模型正在 GPU 推理，线程需完成当前调用后退出。")

    def clear_results(self):
        if self.worker is not None and self.worker.isRunning():
            self.stop_part_detection()
            self.log("正在取消任务，后台任务退出后可重新开始。")
            return
        self._reset_results()
        self.image_cards["part_result"].canvas.clear_picture()
        self.image_cards["paint_result"].canvas.clear_picture()
        self.log("已清除两张模型结果图和单项结果状态；第一、第二检测面 RGB 图像及历史记录保留。")

    def closeEvent(self, event):
        if self.worker is not None and self.worker.isRunning():
            confirm = AppNotice.question(
                self, "后台推理尚未结束",
                "当前 YOLO 推理尚在运行。是否请求停止并在后台线程退出后关闭窗口？",
                confirm_text="停止并关闭"
            )
            if confirm == AppNotice.Yes:
                self.close_when_finished = True
                self.stop_part_detection()
            event.ignore()
            return
        super().closeEvent(event)

    def _append_history(self, record):
        row = self.history_table.rowCount()
        self.history_table.insertRow(row)
        for col, text in enumerate(record):
            self.history_table.setItem(row, col, QTableWidgetItem(text))

    def export_csv(self):
        if not self.records:
            AppNotice.information(self, "暂无记录", "本次软件运行尚无完成的真实漏装单项记录。")
            return
        filename, _ = QFileDialog.getSaveFileName(
            self, "导出单项检测记录", str(Path.home() / "变速箱单项检测记录.csv"), "CSV (*.csv)"
        )
        if not filename:
            return
        try:
            with open(filename, "w", encoding="utf-8-sig", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["时间", "模式", "综合判定", "单项检测结果说明"])
                writer.writerows(self.records)
        except OSError as exc:
            AppNotice.warning(self, "保存失败", str(exc))
            return
        self.log(f"已导出单项检测记录：{filename}")

    def export_report(self):
        if not self.part_data:
            AppNotice.information(self, "尚未完成", "请先完成一次真实漏装检测。")
            return
        filename, _ = QFileDialog.getSaveFileName(
            self, "导出漏装检测阶段报告", str(Path.home() / "漏装单项检测报告.txt"),
            "文本文件 (*.txt)"
        )
        if not filename:
            return
        data = self.part_data
        images = {title: self.image_cards[key].canvas.file_path or "未导入"
                  for key, title in IMAGE_SLOTS}
        images["零件漏装结果图（模型生成）"] = data["result_image_path"]
        lines = [
            APP_TITLE,
            "=== 真实模型漏装单项报告（非整机验收报告）===",
            f"导出时间：{datetime.now():%Y-%m-%d %H:%M:%S}",
            f"检测时间：{data['time']}",
            f"权重文件：{data['model_path']}",
            f"第一检测面 RGB 输入（漏装模型实际输入）：{data['rgb_path']}",
            f"第二检测面 RGB 输入（漏喷 YOLOv8-seg 模型输入）：{self.image_cards['face2'].canvas.file_path or '未导入'}",
            f"推理设备：{data['device']}",
            f"参数：imgsz={data['imgsz']}，conf={data['conf']}，iou={data['iou']}",
            f"实际权重类别：{data['model_names']}",
            "",
            f"零件漏装检测：{data['part_state']}",
            f"类别数量：{data['part_detail']}",
            "数量异常：" + ("；".join(data['discrepancies']) or "无"),
            (f"漆面漏喷检测：{self.paint_data['paint_state']}；{self.paint_data['paint_detail']}" if self.paint_data else "漆面漏喷检测：尚未执行"),
            (f"漏喷模型权重：{self.paint_data['model_path']}" if self.paint_data else "漏喷模型权重：尚未执行"),
            "漆膜厚度检测：未接入",
            "综合质量判定：未判定（禁止将单项合格作为整机合格）",
            "",
            "双检测面及结果图来源：",
        ]
        lines.extend(f"  {label}：{source}" for label, source in images.items())
        try:
            Path(filename).write_text("\n".join(lines) + "\n", encoding="utf-8")
        except OSError as exc:
            AppNotice.warning(self, "保存失败", str(exc))
            return
        self.log(f"已导出漏装单项报告：{filename}")


STYLE = """
QWidget#rootWidget, QWidget#contentPage, QStackedWidget#pageStack,
QScrollArea#contentScroll { background: #EDF3FA; }
QScrollArea#contentScroll { border: none; }
QFrame#topBar { background: qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #05264B,stop:0.55 #063B73,stop:1 #05254B); }
QWidget#sidebar { background: transparent; }
QFrame#sidebarLogoShell { background: rgba(31, 104, 171, 85); border: 1px solid #2B5B84; border-radius: 11px; }
QFrame#sidebarDivider { background: #16446E; border: none; }
QFrame#surfaceCard { background: #FFFFFF; border: 1px solid #E3EBF5; border-radius: 11px; }
QFrame#imageTile { background: #F3F7FC; border: 1px solid #DCE7F2; border-radius: 8px; }
QFrame#resultRow { background: #FBFDFF; border: 1px solid #E4ECF5; border-radius: 9px; }
QFrame#finalWaiting { background: #F0F5FA; border: 1px solid #DFE9F2; border-radius: 10px; }
QFrame#finalGood { background: #E7F8F0; border: 1px solid #A8E5C6; border-radius: 10px; }
QFrame#finalBad { background: #FEF0F0; border: 1px solid #F3C3C3; border-radius: 10px; }
QFrame#finalStopped { background: #FFF6E6; border: 1px solid #F1D8A5; border-radius: 10px; }
QLabel#finalLabel { background: transparent; color: #546F91; font-size: 37px; font-weight: 800; }
QFrame#finalGood QLabel#finalLabel { color: #07965A; }
QFrame#finalBad QLabel#finalLabel { color: #D93645; }
QFrame#finalStopped QLabel#finalLabel { color: #A47A30; }
QLabel#topChip { background: #123D66; border: 1px solid #285C8C; border-radius: 9px; }
QPushButton { border-radius: 8px; padding: 8px 14px; font-size: 12px; font-weight: 600; }
QPushButton#headerIconButton { background: transparent; padding: 4px; border: 1px solid transparent; }
QPushButton#headerIconButton:hover { background: #245184; border-color: #4385B4; }
QPushButton#primaryButton { color: #FFFFFF; background: #1377EE; border: 1px solid #096ADD; min-width: 140px; }
QPushButton#primaryButton:hover { background: #0969D7; }
QPushButton#paintButton { color: #FFFFFF; background: #0C82A6; border: 1px solid #087394; min-width: 125px; }
QPushButton#paintButton:hover { background: #086F8E; }
QPushButton#secondaryButton { color: #3F607F; background: #E5ECF4; border: 1px solid #D7E2EC; min-width: 105px; }
QPushButton#secondaryButton:hover { background: #D4E2F0; }
QPushButton#minorButton { color: #155DC1; background: #F3F8FF; border: 1px solid #D5E4F6; }
QPushButton#minorButton:hover { background: #E1EFFF; border-color: #A5CAF9; }
QPushButton#textButton { color: #2479DC; border: none; background: transparent; font-size: 10px; }
QPushButton#textButton:hover { color: #0D4E9A; }
QPushButton:disabled { color: #96A6B8; background: #E5EAF0; border: 1px solid #DAE3ED; }
QPlainTextEdit#logText { background: #FBFDFF; color: #395472; border: 1px solid #DFE9F3; border-radius: 6px; padding: 7px; font-size: 11px; }
QTableWidget { background: #FFFFFF; alternate-background-color: #F5F9FE; border: 1px solid #E1EAF3; color: #304761; gridline-color: #E5EDF5; selection-background-color: #DDEEFE; }
QHeaderView::section { background: #E9F2FA; border: none; border-bottom: 1px solid #D5E0EC; padding: 10px; font-weight: bold; color: #1F4169; }
QScrollBar:vertical { background: #EFF4FA; width: 9px; }
QScrollBar::handle:vertical { background: #C2D4E7; min-height: 24px; border-radius: 4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
"""


def main():
    app = QApplication(sys.argv)
    app.setApplicationName(APP_TITLE)
    app.setStyle("Fusion")
    app.setFont(QFont("Sans Serif", 10))
    window = MainWindow()
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
