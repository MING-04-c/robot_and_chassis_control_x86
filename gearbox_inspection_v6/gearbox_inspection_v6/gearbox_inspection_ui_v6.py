#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""麒麟变速箱检测界面，接收机器人采图、状态和逐台检测结果。"""
from datetime import datetime
import json
from math import isfinite
import os
from pathlib import Path
from statistics import fmean
import sys
import threading
from time import monotonic
from uuid import uuid4
import zipfile

from PyQt5.QtCore import QBuffer, QIODevice, QSize, Qt, QThread, QTimer, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QIcon
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QListWidget, QListWidgetItem, QPushButton, QScrollArea, QSizePolicy, QTableWidget,
    QTableWidgetItem, QToolButton, QVBoxLayout, QWidget,
    QPlainTextEdit,
)

import legacy_ui_components as old
from capture_storage import file_path
from industrial_pc_protocol import decode, validate_detection_result, validate_result
from inspection_xlsx import export_records
from listen_robot import RobotListener
from robot_tcp_common import configuration, request
from send_points import prepare_result
from session_archive import SessionArchive, atomic_json, average_thickness


HERE = Path(__file__).resolve().parent
DATA = HERE / 'inspection_data'
PREFERENCES = DATA / 'preferences.json'
COMMAND_LABELS = {
    'start': '启动任务',
    'detect': '第一面检测',
    'second_face': '第二面检测',
    'points': '发送测厚点',
    'go_home': '返回充电',
    'stop': '中止任务',
}
DEVICE_CHANNEL_STATES = {
    'starting': ('等待数据', 'neutral'),
    'connecting': ('连接中', 'waiting'),
    'connected': ('已连接', 'good'),
    'reconnecting': ('重连中', 'waiting'),
    'waiting_sender': ('等待拍照', 'neutral'),
    'listening': ('等待图像', 'neutral'),
    'receiving': ('接收图像中', 'waiting'),
    'verifying': ('校验图像中', 'waiting'),
    'saved': ('图像已保存', 'good'),
    'stopped': ('已停止', 'error'),
    'error': ('通信异常', 'error'),
}
DEVICE_STATUS_COLORS = {
    'neutral': ('#526B87', '#EDF2F7'),
    'waiting': ('#946018', '#FFF2DA'),
    'good': ('#087654', '#E1F5EB'),
    'error': ('#A4373C', '#FCEBED'),
}
old.VERSION = 'v1.5.3'
old.IMAGE_SLOTS = [
    ('face1', '第一面 · 海康漏喷原图'),
    ('paint_result', '第一面 · 漏喷模型结果'),
    ('depth_rgb', '第一面 · 深度相机 RGB 原图'),
    ('depth_raw', '第一面 · 原始深度图'),
    ('face2', '第二面 · 海康漏装原图'),
    ('part_result', '第二面 · 漏装模型结果'),
]
old.INPUT_SLOTS = [item for item in old.IMAGE_SLOTS
                   if item[0] in ('face1', 'depth_rgb', 'depth_raw', 'face2')]
old.RESULT_SLOTS = [item for item in old.IMAGE_SLOTS
                    if item[0] in ('paint_result', 'part_result')]


class RobotCommand(QThread):
    done = pyqtSignal(str, dict)
    failed = pyqtSignal(str, str)

    def __init__(self, config, name, payload, parent=None):
        super().__init__(parent)
        self.config, self.name, self.payload = config, name, payload

    def run(self):
        try:
            self.done.emit(self.name, request(
                self.config, self.payload, cancelled=self.isInterruptionRequested))
        except InterruptedError as error:
            if not self.isInterruptionRequested():
                self.failed.emit(self.name, str(error))
        except Exception as error:
            self.failed.emit(self.name, str(error))


class ManualXYZForm(QFrame):
    send_requested = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.batch_key = None
        self.retry = False
        self.available = False
        self.setObjectName('manualXyzPanel')
        self.setStyleSheet("""
            QFrame#manualXyzPanel { background: #F4F8FE; border: 1px solid #D5E4F6; border-radius: 10px; }
            QFrame#manualXyzPanel QLineEdit { background: white; color: #17375F; border: 1px solid #D5E4F6;
                                            border-radius: 5px; padding: 3px 6px; }
            QFrame#manualXyzPanel QLineEdit:focus { border-color: #1168C8; }
            QFrame#manualXyzPanel QPushButton#xyzSecondary:enabled {
                background: #FFFFFF; border: 1px solid #CDDFF5; color: #155DC1;
            }
            QFrame#manualXyzPanel QPushButton#xyzSecondary:enabled:hover { background: #E5F0FF; }
            QFrame#manualXyzPanel QCheckBox { color: #29486D; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 9, 12, 10)
        top = QHBoxLayout()
        top.addWidget(old.make_label('手工输入测厚点', 12, '#0C2C57', True))
        top.addStretch(1)
        close_button = QPushButton('收起')
        close_button.setObjectName('xyzSecondary')
        close_button.clicked.connect(self.hide)
        top.addWidget(close_button)
        layout.addLayout(top)
        note = old.make_label('填写本轮 RGB-D 图像对应的相机坐标，单位 mm。', 10, '#526B87')
        note.setWordWrap(True)
        layout.addWidget(note)

        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(['点位', 'X (mm)', 'Y (mm)', 'Z (mm)', '操作'])
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeToContents)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(36)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setFocusPolicy(Qt.NoFocus)
        layout.addWidget(self.table)

        actions = QHBoxLayout()
        self.add_button = QPushButton('添加点')
        self.add_button.setObjectName('xyzSecondary')
        self.add_button.clicked.connect(lambda: self.add_point(f'P{self.table.rowCount()+1}'))
        actions.addWidget(self.add_button)
        actions.addStretch(1)
        self.confirm = QCheckBox('已核对本轮坐标与触碰区域')
        self.confirm.toggled.connect(self._sync_controls)
        actions.addWidget(self.confirm)
        self.send_button = QPushButton('发送测厚点')
        self.send_button.clicked.connect(self.send_requested)
        actions.addWidget(self.send_button)
        layout.addLayout(actions)
        self.feedback = old.make_label('', 10, '#155DC1')
        self.feedback.setTextFormat(Qt.PlainText)
        self.feedback.setWordWrap(True)
        self.feedback.hide()
        layout.addWidget(self.feedback)
        self.hide()

    def load_batch(self, key, remaining):
        self.batch_key = key
        self.retry = remaining is not None
        self.table.setRowCount(0)
        for identity in remaining if self.retry else ('P1',):
            self.add_point(identity)
        self._coordinates_changed()

    def add_point(self, identity):
        row = self.table.rowCount()
        if row >= 100:
            return
        self.table.insertRow(row)
        item = QTableWidgetItem(identity if self.retry else f'点 {row+1}')
        item.setData(Qt.UserRole, identity)
        self.table.setItem(row, 0, item)
        for column, axis in enumerate('XYZ', start=1):
            field = QLineEdit()
            field.setAccessibleName(f'{axis} 坐标（毫米）')
            field.textChanged.connect(self._coordinates_changed)
            self.table.setCellWidget(row, column, field)
        remove = QPushButton('删除')
        remove.setObjectName('xyzSecondary')
        remove.clicked.connect(lambda: self._remove_point(remove))
        self.table.setCellWidget(row, 4, remove)
        self._coordinates_changed()
        if not self.isHidden():
            self.table.scrollToItem(item)
            self.table.cellWidget(row, 1).setFocus()

    def _remove_point(self, button):
        if self.retry or self.table.rowCount() <= 1:
            return
        row = next(row for row in range(self.table.rowCount()) if self.table.cellWidget(row, 4) is button)
        self.table.removeRow(row)
        for index in range(row, self.table.rowCount()):
            item = self.table.item(index, 0)
            item.setText(f'点 {index+1}')
            item.setData(Qt.UserRole, f'P{index+1}')
        self._coordinates_changed()

    def _coordinates_changed(self, *_):
        rows = self.table.rowCount()
        self.table.setFixedHeight(self.table.horizontalHeader().height() + 2
                                  + self.table.verticalHeader().defaultSectionSize() * min(max(rows, 1), 3))
        self.confirm.setChecked(False)
        self.show_feedback('')
        self._sync_controls()

    def _sync_controls(self, *_):
        count = self.table.rowCount()
        self.add_button.setEnabled(self.available and not self.retry and count < 100)
        self.confirm.setEnabled(self.available and count > 0)
        self.send_button.setEnabled(self.available and count > 0 and self.confirm.isChecked())
        for row in range(count):
            self.table.cellWidget(row, 4).setEnabled(self.available and not self.retry and count > 1)

    def set_available(self, available):
        self.available = available
        self.table.setEnabled(available)
        self._sync_controls()

    def show_feedback(self, message, *, warning=False):
        color = '#9B3B21' if warning else '#155DC1'
        self.feedback.setStyleSheet(f'color: {color}; background: transparent;')
        self.feedback.setText(message)
        self.feedback.setVisible(bool(message))

    def coordinates(self):
        points = []
        for row in range(self.table.rowCount()):
            identity = self.table.item(row, 0).data(Qt.UserRole)
            values = []
            for column, axis in enumerate('XYZ', start=1):
                field = self.table.cellWidget(row, column)
                try:
                    value = float(field.text().strip())
                except ValueError:
                    value = None
                if value is None or not isfinite(value) or (axis == 'Z' and value <= 0):
                    field.setFocus()
                    field.selectAll()
                    requirement = '正数' if axis == 'Z' else '有效数字'
                    raise ValueError(f'第 {row+1} 行的 {axis} 坐标须填写{requirement}。')
                values.append(value)
            points.append({'point_id': identity, 'xyz_camera_mm': values})
        return points


class InspectionWindow(old.MainWindow):
    def __init__(self):
        self.store = SessionArchive(DATA)
        self.listener = None
        self.listener_thread = None
        self.connection_error = ''
        self.next_connection_attempt = 0.
        self.command = None
        self.stop_command = None
        self.pending_commands = set()
        self.abort_after_count = None
        self.program_stop_marker = DATA / 'program_stop.json'
        self.program_stop_reason = self._restore_program_stop()
        self.program_stop_ack_count = None
        self.program_stop_next_try = 0.
        self.return_requested = False
        self.expected_face = None
        self.capture_requested_from = None
        self.capture_id = None
        self.retry_capture = False
        self.seen_capture_ids = set()
        self.first_hash = None
        self.first_capture_root = None
        self.second_capture_id = None
        self.second_capture_requested = False
        self.second_face_model_pending = False
        self.returned_to_first_photo = False
        self.point_batches = {}
        self.point_results = {}
        self.expected_point_ids = ()
        self.thickness_state = None
        self.last_phase = None
        self.prefs = self._load_prefs()
        super().__init__()
        self.setWindowTitle(old.APP_TITLE)
        self._apply_prefs()
        self.result_rows['paint'].set_result('待检测', '第一面海康原图用于漏喷检测')
        self.result_rows['part'].set_result('待检测', '第二面海康原图用于漏装检测')
        self.result_rows['thickness'].set_result('待检测', '等待本轮测厚点和仪器读数')
        self.chip_system.hide()
        self.chip_device.setText('● 未连接机器人')
        self.btn_start.setText('重新运行漏装模型')
        self.btn_start_paint.setText('重新运行漏喷模型')
        self.btn_report.setText('查看本次归档')
        self.device_timer = QTimer(self)
        self.device_timer.timeout.connect(self._poll_device)
        self.device_timer.start(1000)
        self._refresh_task_controls()
        self._refresh_history()
        self.log('检测界面已启动。第一面为漏喷和测厚，第二面为漏装。')

    def _load_prefs(self):
        try:
            value = json.loads(PREFERENCES.read_text(encoding='utf-8'))
            return value if isinstance(value, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_prefs(self):
        DATA.mkdir(exist_ok=True)
        models = [self.model_box.itemText(i) for i in range(self.model_box.count())]
        value = {'models': models, 'current_model': self.model_box.currentText().strip(),
                 'thickness_min_um': self.standard_min.text().strip(),
                 'thickness_max_um': self.standard_max.text().strip()}
        for key in ('part_model_path', 'paint_model_path'):
            path = getattr(self, key)
            value[key] = str(path.relative_to(HERE) if path.is_relative_to(HERE) else path)
        temporary = PREFERENCES.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        os.replace(temporary, PREFERENCES)

    def _apply_prefs(self):
        for model in self.prefs.get('models', []):
            if isinstance(model, str) and model.strip():
                self.model_box.addItem(model)
        self.model_box.setCurrentText(self.prefs.get('current_model', ''))
        self.standard_min.setText(str(self.prefs.get('thickness_min_um', '')))
        self.standard_max.setText(str(self.prefs.get('thickness_max_um', '')))
        for key in ('part_model_path', 'paint_model_path'):
            saved = self.prefs.get(key)
            if isinstance(saved, str) and saved.strip():
                setattr(self, key, HERE / Path(saved).expanduser())
        self._show_model_paths()

    def _show_model_paths(self):
        for path, label in ((self.part_model_path, self.model_path_label),
                            (self.paint_model_path, self.paint_model_path_label)):
            label.setText(str(path) if path.is_file() else f'{path}（未找到，请选择权重文件）')
            label.setWordWrap(True)

    def _persist_selected_models(self):
        self._show_model_paths()
        try:
            self._save_prefs()
        except OSError as error:
            old.AppNotice.warning(self, '权重路径保存失败', str(error))

    def choose_part_model(self):
        previous = self.part_model_path
        super().choose_part_model()
        if self.part_model_path != previous:
            self._persist_selected_models()

    def choose_paint_model(self):
        previous = self.paint_model_path
        super().choose_paint_model()
        if self.paint_model_path != previous:
            self._persist_selected_models()

    def _build_header(self):
        header = QWidget()
        layout = QVBoxLayout(header)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        layout.addWidget(super()._build_header())
        controls = QWidget()
        controls.setStyleSheet('background: #F1F5FA;')
        row = QHBoxLayout(controls)
        row.setContentsMargins(16, 6, 16, 6)
        self.program_stop_status = old.make_label('程序急停未锁定', 11, '#304761', True)
        self.program_stop_status.setTextFormat(Qt.PlainText)
        self.program_stop_status.setWordWrap(True)
        row.addWidget(self.program_stop_status, 1)
        self.btn_program_stop = QPushButton('程序急停')
        self.btn_program_stop.setStyleSheet("""
            QPushButton { color: white; background: #B42326; border: 1px solid #9A1D20; }
            QPushButton:hover { background: #971C20; }
            QPushButton:pressed { background: #7D181B; }
        """)
        self.btn_program_reset = QPushButton('复位')
        self.btn_program_reset.setStyleSheet("""
            QPushButton:enabled { color: white; background: #1168C8; border: 1px solid #0D5CB4; }
            QPushButton:disabled { color: #5C6B7A; background: #E5EAF0; border: 1px solid #D7DFE8; }
        """)
        self.btn_program_reset.setMinimumWidth(84)
        row.addWidget(self.btn_program_stop)
        row.addWidget(self.btn_program_reset)
        layout.addWidget(controls)
        return header

    def _build_home_page(self):
        scroll = super()._build_home_page()
        column = scroll.widget().layout()
        for label in scroll.findChildren(QLabel):
            replacements = {
                '第一检测面 RGB 漏装检测 · 第二检测面 RGB 漏喷分割 · 两张结果图可点击放大':
                    '第一面：漏喷与测厚 · 第二面：漏装 · 原图和结果图均可放大',
                '漏装与漏喷模型已接入；漆膜厚度测点分析待接入':
                    '第一面和终点第二面照片自动导入。测厚点支持 JSON 或手工 XYZ 输入。',
                '两张 RGB 输入 + 两张模型结果 · 输入图点击导入，结果图点击放大':
                    '四张原始图 + 两张模型结果 · 点击图片查看大图',
            }
            if label.text() in replacements:
                label.setText(replacements[label.text()])
        production = old.card_frame()
        p = QHBoxLayout(production)
        p.addWidget(old.make_label('当前变速箱型号', 12, '#0C2C57', True))
        self.model_box = QComboBox()
        self.model_box.setEditable(True)
        self.model_box.setMinimumWidth(210)
        self.model_box.setInsertPolicy(QComboBox.NoInsert)
        p.addWidget(self.model_box, 2)
        p.addWidget(old.make_label('膜厚下限 μm', 10, '#3F607F'))
        self.standard_min = QLineEdit()
        self.standard_min.setPlaceholderText('现场输入')
        self.standard_min.setMaximumWidth(105)
        p.addWidget(self.standard_min)
        p.addWidget(old.make_label('上限 μm', 10, '#3F607F'))
        self.standard_max = QLineEdit()
        self.standard_max.setPlaceholderText('现场输入')
        self.standard_max.setMaximumWidth(105)
        p.addWidget(self.standard_max)
        self.btn_save_setup = QPushButton('保存生产配置')
        self.btn_save_setup.setObjectName('minorButton')
        p.addWidget(self.btn_save_setup)
        column.insertWidget(1, production)
        robot = old.card_frame()
        robot.setStyleSheet("""
            QPushButton:enabled { color: white; background: #1168C8; border: 1px solid #0D5CB4; }
            QPushButton:enabled:hover { background: #0D59AD; }
            QPushButton:enabled:pressed { background: #0A4587; }
            QPushButton:disabled { color: #5C6B7A; background: #E5EAF0; border: 1px solid #D7DFE8; }
        """)
        r = QVBoxLayout(robot)
        top = QHBoxLayout()
        top.addWidget(old.make_label('机器人任务控制', 13, '#0C2C57', True))
        self.robot_phase = old.make_label('设备未连接', 10, '#B57329')
        top.addWidget(self.robot_phase)
        self.connection_status = old.make_label('正在连接机器人…', 10, '#526B87', True)
        self.connection_status.setTextFormat(Qt.PlainText)
        top.addWidget(self.connection_status)
        top.addStretch()
        self.session_label = old.make_label('当前无检测任务', 10, '#526B87')
        top.addWidget(self.session_label)
        r.addLayout(top)
        controls = QGridLayout()
        self.btn_task_start = QPushButton('启动任务')
        self.btn_first_face = QPushButton('第一面检测')
        self.btn_second_face = QPushButton('第二面检测')
        self.btn_points = QPushButton('发送测厚点 JSON')
        self.btn_manual_xyz = QPushButton('手工 XYZ 联调')
        self.btn_home = QPushButton('返回充电')
        self.btn_abort = QPushButton('中止任务')
        self.btn_archive = QPushButton('归档本次检测')
        for index, button in enumerate((self.btn_task_start, self.btn_first_face,
                                        self.btn_second_face, self.btn_points, self.btn_manual_xyz,
                                        self.btn_home, self.btn_abort, self.btn_archive)):
            controls.addWidget(button, index // 4, index % 4)
        r.addLayout(controls)
        self.next_action = old.make_label('', 11, '#155DC1', True)
        self.next_action.setTextFormat(Qt.PlainText)
        self.next_action.setWordWrap(True)
        r.addWidget(self.next_action)
        self.command_feedback = old.make_label('', 10, '#526B87')
        self.command_feedback.setTextFormat(Qt.PlainText)
        self.command_feedback.setWordWrap(True)
        self.command_feedback.hide()
        r.addWidget(self.command_feedback)
        self.manual_xyz = ManualXYZForm()
        r.addWidget(self.manual_xyz)
        column.insertWidget(2, robot)
        return scroll

    def _build_records_page(self):
        page, column = self._scroll_page()
        toolbar = QHBoxLayout()
        toolbar.addWidget(old.make_label('检测记录', 17, '#0D315B', True))
        self.record_count = old.make_label('', 10, '#526B87')
        toolbar.addWidget(self.record_count)
        toolbar.addStretch(1)
        self.show_cleaned_records = False
        self.record_filters = QButtonGroup(page)
        for index, title in enumerate(('全部记录', '已清理')):
            button = QPushButton(title)
            button.setCheckable(True)
            button.setChecked(not index)
            button.setStyleSheet(
                'QPushButton { color: #526B87; background: #F7FAFE; border: 1px solid #DCE9F6; } '
                'QPushButton:checked { color: #155DC1; background: #E2EEFB; border-color: #AACBF1; }')
            self.record_filters.addButton(button, index)
            toolbar.addWidget(button)
        self.btn_clean_records = QPushButton('清理所选')
        self.btn_clean_records.setObjectName('minorButton')
        toolbar.addWidget(self.btn_clean_records)
        self.btn_export_excel = QPushButton('导出 Excel')
        self.btn_export_excel.setObjectName('primaryButton')
        for button in (self.btn_clean_records, self.btn_export_excel):
            button.setStyleSheet(
                'QPushButton:disabled { color: #687D94; background: #EDF2F7; border: 1px solid #DFE7F0; }')
        toolbar.addWidget(self.btn_export_excel)
        column.addLayout(toolbar)

        self.record_notice = old.make_label('', 10, '#526B87')
        self.record_notice.setTextFormat(Qt.PlainText)
        self.record_notice.setWordWrap(True)
        self.record_notice.hide()
        column.addWidget(self.record_notice)

        body = QHBoxLayout()
        body.setSpacing(12)
        table_card = old.card_frame()
        table_layout = QVBoxLayout(table_card)
        table_layout.setContentsMargins(12, 12, 12, 12)
        self.history_list = QListWidget()
        self.history_list.setFrameShape(QFrame.NoFrame)
        self.history_list.setSpacing(5)
        self.history_list.setMinimumHeight(350)
        self.history_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.history_list.setStyleSheet(
            'QListWidget { background: white; } '
            'QListWidget::item:selected, QListWidget::item:hover { background: transparent; }')
        table_layout.addWidget(self.history_list)
        body.addWidget(table_card, 2)

        detail_card = old.card_frame()
        detail_layout = QVBoxLayout(detail_card)
        detail_layout.setContentsMargins(14, 12, 14, 12)
        detail_layout.addWidget(old.make_label('记录详情', 13, '#0C2C57', True))
        self.record_details = QScrollArea()
        self.record_details.setWidgetResizable(True)
        self.record_details.setFrameShape(QFrame.NoFrame)
        self.record_details.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.record_details.setMinimumWidth(320)
        self.record_details.setMinimumHeight(350)
        detail_layout.addWidget(self.record_details)
        body.addWidget(detail_card, 3)
        column.addLayout(body, 1)
        self.history_rows = []
        self.record_checks = {}
        self.selected_record_card = None
        return page

    def _build_devices_page(self):
        page, column = self._scroll_page()
        column.addWidget(old.make_label('设备状态', 17, '#0D315B', True))
        self.device_fields = {}
        grid = QGridLayout()
        grid.setSpacing(12)
        grid.addWidget(self._device_group('底盘电源', (('battery', '电量'), ('charging', '充电状态'))), 0, 0)
        grid.addWidget(self._device_group('安全', (('safety', '安全状态'),)), 0, 1)
        for index, (key, title, icon) in enumerate((
            ('control', '机器人控制通信', 'monitor'),
            ('agv', 'AGV底盘', 'settings'),
            ('hk', '海康相机', 'image'),
            ('rgbd', '深度相机', 'layers'),
        )):
            card = old.card_frame()
            layout = QVBoxLayout(card)
            layout.setContentsMargins(16, 14, 16, 14)
            layout.setSpacing(10)
            heading, _ = old.card_heading(icon, title)
            layout.addWidget(heading)
            value = self._device_value_label(key)
            value.setProperty('deviceBadge', True)
            state = QHBoxLayout()
            state.addWidget(value)
            if key == 'control':
                state.addSpacing(10)
                state.addWidget(old.make_label('机械臂', 10, '#526B87'))
                state.addWidget(self._device_value_label('arm'))
            state.addStretch(1)
            layout.addLayout(state)
            grid.addWidget(card, 1 + index // 2, index % 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.addWidget(self._device_group('诊断信息', (
            ('capture_ack', '照片保存确认'), ('fault', '活动异常'),
        )), 3, 0, 1, 2)
        column.addLayout(grid)
        column.addStretch()
        self._render_device_state({})
        return page

    def _device_value_label(self, key):
        value = old.make_label('', 11, '#526B87', True)
        value.setTextFormat(Qt.PlainText)
        value.setWordWrap(True)
        self.device_fields[key] = value
        return value

    def _device_group(self, title, fields):
        card = old.card_frame()
        layout = QVBoxLayout(card)
        layout.setContentsMargins(16, 14, 16, 14)
        heading = old.make_label(title, 12, '#0C2C57', True)
        layout.addWidget(heading)
        rows = QGridLayout()
        rows.setHorizontalSpacing(20)
        rows.setVerticalSpacing(9)
        rows.setColumnMinimumWidth(0, 100)
        rows.setColumnStretch(1, 1)
        for index, (key, label) in enumerate(fields):
            rows.addWidget(old.make_label(label, 10, '#526B87'), index, 0, Qt.AlignTop)
            rows.addWidget(self._device_value_label(key), index, 1)
        layout.addLayout(rows)
        layout.addStretch(1)
        return card

    def _build_settings_page(self):
        page = super()._build_settings_page()
        for label in page.findChildren(QLabel):
            value = label.text()
            if value == '导入第一面 RGB，供 YOLOv8s 漏装模型真实推理':
                label.setText('第一面：海康 RGB 供漏喷模型；深度相机 RGB-D 供测厚点分析')
            elif value == '导入第二面 RGB，供 YOLOv8-seg 漏喷模型推理；测厚点分析待接入':
                label.setText('第二面：终点海康图自动导入并运行漏装模型')
            elif '漆膜厚度分析和设备接口仍待接入' in value:
                label.setText('双模型已接入；机器人现有收图及状态接口已接入；测厚点模型待接入')
        return page

    def _connect_signals(self):
        super()._connect_signals()
        self.btn_program_stop.pressed.connect(lambda: self.request_program_stop('界面按钮'))
        self.btn_program_reset.clicked.connect(self.reset_program_stop)
        self.model_box.currentTextChanged.connect(lambda _: self._refresh_task_controls())
        self.btn_save_setup.clicked.connect(self.save_production_setup)
        self.btn_task_start.clicked.connect(self.start_robot_task)
        self.btn_first_face.clicked.connect(self.first_face)
        self.btn_second_face.clicked.connect(self.second_face)
        self.btn_points.clicked.connect(self.send_points_file)
        self.btn_manual_xyz.clicked.connect(self.toggle_manual_xyz)
        self.manual_xyz.send_requested.connect(self.send_manual_xyz)
        self.btn_home.clicked.connect(lambda: self._send_action('go_home'))
        self.btn_abort.clicked.connect(lambda: self._send_action('stop'))
        self.btn_archive.clicked.connect(self.archive_current)

    def _connect_record_actions(self):
        self.history_list.currentRowChanged.connect(self._open_record)
        self.record_filters.buttonClicked[int].connect(self._change_record_filter)
        self.btn_clean_records.clicked.connect(self._clean_selected_records)
        self.btn_export_excel.clicked.connect(self.export_excel)

    def log(self, message):
        super().log(message)
        DATA.mkdir(exist_ok=True)
        with (DATA / 'application.log').open('a', encoding='utf-8') as stream:
            stream.write(old.datetime.now().astimezone().isoformat(timespec='seconds') + ' ' + message + '\n')
        if self.store.current:
            self.store.event(message)

    def save_production_setup(self):
        model = self.model_box.currentText().strip()
        if not model:
            old.AppNotice.warning(self, '型号不能为空', '请输入或选择当前变速箱型号。')
            return
        try:
            standard = self._read_standard()
        except ValueError as error:
            old.AppNotice.warning(self, '膜厚标准无效', str(error))
            return
        if self.model_box.findText(model) < 0:
            self.model_box.addItem(model)
        self._save_prefs()
        self.log('生产配置已保存：型号=' + model + '，膜厚标准=' + str(standard))

    def _read_standard(self):
        import math
        low, high = self.standard_min.text().strip(), self.standard_max.text().strip()
        if not low and not high:
            return None
        if not low or not high:
            raise ValueError('请同时填写膜厚下限和上限，或两项都留空。')
        try:
            minimum, maximum = float(low), float(high)
        except ValueError:
            raise ValueError('膜厚上下限须为数字。')
        if not (math.isfinite(minimum) and math.isfinite(maximum) and
                0 <= minimum <= maximum < 100000):
            raise ValueError('膜厚标准须满足 0 ≤ 下限 ≤ 上限。')
        return {'minimum': minimum, 'maximum': maximum}

    def connect_device(self):
        if self.listener or monotonic() < self.next_connection_attempt:
            return
        self.next_connection_attempt = monotonic() + 3.
        try:
            from argparse import Namespace
            self.config = configuration(Namespace(config=str(HERE / 'config.json'), host=None))
            self.listener = RobotListener(self.config)
        except (OSError, ValueError) as error:
            if self.connection_error != str(error):
                self.connection_error = str(error)
                self.log('连接准备失败，正在自动重试：' + self.connection_error)
        else:
            if self.program_stop_reason:
                self.listener.pause_capture_acknowledgements.set()
            self.listener_thread = threading.Thread(target=self.listener.run, daemon=True)
            self.listener_thread.start()
            self.connection_error = ''
            self.log('设备监听已启动：9010 状态/命令、9002 海康、9030 RGB-D。')
        self._refresh_task_controls()

    def _camera(self):
        if not self.listener:
            return {}
        status = self.listener.snapshot().get('robot_status') or {}
        return self._fresh_status(status, 'camera_detection')

    @staticmethod
    def _fresh_status(status, name):
        sample = status.get(name) or {}
        return (sample.get('data') or {}) if sample.get('fresh') is True else {}

    def _command_busy(self):
        return bool(self.pending_commands)

    def _show_command_feedback(self, message, *, warning=False):
        self.command_feedback.setText(message)
        self.command_feedback.setStyleSheet('color: #9B3B21' if warning else 'color: #3F607F')
        self.command_feedback.setVisible(bool(message))

    def _restore_program_stop(self):
        try:
            data = json.loads(self.program_stop_marker.read_text(encoding='utf-8'))
            return str(data['source']) or '上次程序急停'
        except FileNotFoundError:
            return None
        except (OSError, ValueError, KeyError, TypeError):
            return '急停记录无法读取'

    @pyqtSlot(str)
    def request_program_stop(self, source):
        """Entry point for the UI and future USB input, called on the Qt thread."""
        if self.program_stop_reason:
            return
        self.program_stop_reason = source.strip() or '外部程序'
        self.abort_after_count = None
        self.program_stop_ack_count = None
        self.program_stop_next_try = 0.
        if self.listener:
            self.listener.pause_capture_acknowledgements.set()
            self._poll_program_stop(self.listener.snapshot(), immediate=True)
        self.expected_face = None
        self.second_face_model_pending = False
        try:
            atomic_json(self.program_stop_marker, {'source': self.program_stop_reason})
            self.log('程序急停已锁定，来源：' + self.program_stop_reason)
        except OSError as error:
            self._show_command_feedback('无法保存程序急停记录：' + str(error), warning=True)
        self.stop_part_detection()
        self._refresh_task_controls()

    def _program_stop_confirmed(self, snapshot):
        control = (snapshot.get('channels') or {}).get('control') or {}
        task = self._fresh_status(snapshot.get('robot_status') or {}, 'task')
        return (self.program_stop_ack_count is not None and control.get('state') == 'connected'
                and control.get('count', 0) > self.program_stop_ack_count
                and task.get('active') is False and task.get('failure_reason') == 'stopped by user')

    def _poll_program_stop(self, snapshot, *, immediate=False):
        if ('stop' in self.pending_commands or monotonic() < self.program_stop_next_try
                or self._program_stop_confirmed(snapshot)):
            return
        control = (snapshot.get('channels') or {}).get('control') or {}
        if not immediate and control.get('state') != 'connected':
            return
        if self.program_stop_ack_count is not None and control.get('count', 0) <= self.program_stop_ack_count:
            return
        self.program_stop_ack_count = None
        self.program_stop_next_try = monotonic() + 2.
        self._send_payload('stop', {'schema': 'paint_robot_task_request_v1',
                                    'message_id': uuid4().hex, 'action': 'stop'})

    def _program_stop_status(self, snapshot):
        if not self.program_stop_reason:
            return False, '程序急停未锁定'
        if self.listener is None:
            return False, '程序急停已锁定 · 自动连接后发送停止请求'
        control = (snapshot.get('channels') or {}).get('control') or {}
        if control.get('state') != 'connected':
            return False, '程序急停已锁定 · 控制通信未连接，停止尚未确认'
        if not self._program_stop_confirmed(snapshot):
            return False, '程序急停已锁定 · 等待机器人确认任务中止'
        status = snapshot.get('robot_status') or {}
        task = self._fresh_status(status, 'task')
        camera = self._fresh_status(status, 'camera_detection')
        normal = status.get('normal_status') or {}
        safety = normal.get('safety_status') or {}
        if (task.get('safety_inhibited') or task.get('safety_checkpoint')
                or safety.get('latched') or safety.get('inhibited')):
            return False, '程序急停已锁定 · 请在机器人端处理安全保护状态'
        if (task.get('stop_pending') or camera.get('stop_pending') or camera.get('active')
                or normal.get('arm_active') or self._command_busy() or self.worker is not None):
            return False, '程序急停已锁定 · 等待检测和未完成的请求退出'
        return True, '机器人任务已中止 · 确认现场后可点「复位」'

    def reset_program_stop(self):
        if not self.listener or not self._program_stop_status(self.listener.snapshot())[0]:
            return
        text = ('请确认底盘和机械臂已停止，现场具备从头启动的条件。'
                '复位只解除麒麟端的程序锁定，后续需手动启动。')
        if old.AppNotice.question(self, '确认程序复位', text, confirm_text='复位') != old.AppNotice.Yes:
            return
        if not self.listener or not self._program_stop_status(self.listener.snapshot())[0]:
            return
        if self.store.current:
            self._finish('程序急停中止', '未判定')
            if self.store.current:
                return
        try:
            self.program_stop_marker.unlink(missing_ok=True)
        except OSError as error:
            self._show_command_feedback('程序复位失败：' + str(error), warning=True)
            return
        self.program_stop_reason = None
        self.program_stop_ack_count = None
        self.listener.pause_capture_acknowledgements.clear()
        self._show_command_feedback('程序已复位。确认小车位于正常出发位置、机械臂位于行车位后，手动启动新任务。')
        self.log('程序急停已人工复位')
        self._refresh_task_controls()

    def _send_payload(self, name, payload):
        if (self.program_stop_reason or self.abort_after_count is not None) and name != 'stop':
            return False
        if not self.listener:
            self._show_command_feedback('正在自动连接机器人，请等待控制通信就绪。', warning=True)
            return False
        if ((name != 'stop' and self._command_busy())
                or 'stop' in self.pending_commands):
            old.AppNotice.information(self, '命令执行中', '请等待当前命令回执。')
            return False
        command = RobotCommand(self.config, name, payload, self)
        if name == 'stop':
            if self.command is not None and self.command.isRunning():
                self.command.requestInterruption()
            self.stop_command = command
        else:
            self.command = command
        command.done.connect(self._command_done)
        command.failed.connect(self._command_failed)
        command.finished.connect(self._command_finished)
        self.pending_commands.add(name)
        self._show_command_feedback('')
        command.start()
        self._refresh_task_controls()
        try:
            self.log('发送机器人请求：' + name + '，message_id=' + payload['message_id'])
        except OSError as error:
            self._show_command_feedback('请求已发送，日志保存失败：' + str(error), warning=True)
        return True

    def _send_action(self, action):
        if action in ('stop', 'go_home'):
            caption = '中止任务' if action == 'stop' else '返回充电'
            confirm_text = '中止任务' if action == 'stop' else '确认回桩'
            message = ('确认中止当前检测任务？' if action == 'stop'
                       else '机械臂收回行车位后，底盘将驶向充电桩。')
            if action == 'go_home' and self.listener:
                status = self.listener.snapshot().get('robot_status') or {}
                task = self._fresh_status(status, 'task')
                if task.get('failed'):
                    recovery = task.get('return_recovery') or {}
                    message = ('机械臂将沿本轮已确认的点位收回行车位，随后底盘回桩。'
                               '请确认机械臂和回桩通道畅通。' if recovery.get('retracting')
                               else '请确认机械臂已停在行车位，回桩通道畅通。')
            if old.AppNotice.question(self, caption, message, confirm_text=confirm_text,
                                      frameless=action == 'go_home') != old.AppNotice.Yes:
                return False
        payload = {'schema': 'paint_robot_task_request_v1', 'message_id': uuid4().hex, 'action': action}
        if action != 'stop':
            return self._send_payload(action, payload)
        if not self.listener or self.program_stop_reason:
            return False
        snapshot = self.listener.snapshot()
        control = snapshot.get('channels', {}).get('control', {})
        status = snapshot.get('robot_status') or {}
        reason = self._fresh_status(status, 'task').get('failure_reason')
        if self._send_payload(action, payload):
            self.abort_after_count = control.get('count', 0)
            self.listener.pause_capture_acknowledgements.set()
            if reason and self.store.current:
                self.store.robot({'failure_before_stop': reason})
            self.second_face_model_pending = False
            self.stop_part_detection()
            self._refresh_task_controls()
            return True
        return False

    def _command_done(self, name, response):
        accepted = response.get('ok') is True
        if self.program_stop_reason:
            if name != 'stop':
                return
            # A motion request interrupted in flight may still reach the server.
            # Reissue the stop after that request's thread exits.
            if accepted and self.command is None and self.listener:
                control = self.listener.snapshot().get('channels', {}).get('control', {})
                self.program_stop_ack_count = control.get('count', 0)
        label = COMMAND_LABELS[name]
        if accepted:
            feedback = label + '已受理，实际进度以机器人状态为准。'
        elif response.get('execution_unknown'):
            feedback = label + '未确认，核对机器人当前状态后再操作。'
        else:
            feedback = label + '被拒绝。' + str(response.get('reason') or response.get('message')
                                             or '机器人未受理本次请求。')
        if name == 'points' and not accepted and not self.manual_xyz.isHidden():
            self.manual_xyz.show_feedback(feedback, warning=True)
        else:
            self._show_command_feedback(feedback, warning=not accepted)
        self.log(feedback)
        if accepted and name == 'points':
            self.manual_xyz.hide()
        if accepted and name == 'go_home':
            self.return_requested = True
        if not accepted and name == 'second_face':
            self.second_capture_requested = False
        if not accepted and not response.get('execution_unknown'):
            if name == 'stop' and not self.program_stop_reason:
                self.abort_after_count = None
                self.listener.pause_capture_acknowledgements.clear()
            if name == 'points':
                rejected = response.get('message_id')
                for key, batch in list(self.point_batches.items()):
                    if batch['message_id'] == rejected:
                        del self.point_batches[key]
                        if self.store.current:
                            self.store.result('thickness_batches', list(self.point_batches.values()))
                            self.store.result('thickness_points', None)
                if not self.point_batches and not self.point_results:
                    self.expected_point_ids = ()
            if name == 'detect':
                self.expected_face = None
                self.capture_requested_from = None
            if name == 'start' and self.store.current:
                self._finish('启动失败', '未判定')

    def _command_failed(self, name, error):
        if self.program_stop_reason and name != 'stop':
            return
        if name == 'second_face':
            self.second_capture_requested = False
        feedback = COMMAND_LABELS[name] + '未收到回执，核对机器人当前状态后再操作。'
        if name == 'points' and not self.manual_xyz.isHidden():
            self.manual_xyz.show_feedback(feedback, warning=True)
        else:
            self._show_command_feedback(feedback, warning=True)
        self.log(feedback + ' 通信错误：' + error)

    def _command_finished(self):
        command = self.sender()
        self.pending_commands.discard(command.name)
        if command is self.stop_command:
            self.stop_command = None
        else:
            self.command = None
        command.deleteLater()
        self._refresh_task_controls()

    def start_robot_task(self):
        if self.program_stop_reason or self.abort_after_count is not None:
            return
        if self.store.current:
            old.AppNotice.information(self, '任务进行中', '请先完成或归档当前检测。')
            return
        if not self.listener:
            old.AppNotice.information(self, '设备未连接', '请先连接机器人。')
            return
        if self._command_busy():
            old.AppNotice.information(self, '命令执行中', '请等待当前命令回执。')
            return
        if self.worker is not None:
            old.AppNotice.information(self, '模型正在运行', '请等待当前模型结束后再启动下一台检测。')
            return
        model = self.model_box.currentText().strip()
        try:
            standard = self._read_standard()
            identity = self.store.start(model, standard)
        except ValueError as error:
            old.AppNotice.warning(self, '无法启动', str(error))
            return
        self.save_production_setup()
        self.model_box.setEnabled(False)
        self.standard_min.setEnabled(False)
        self.standard_max.setEnabled(False)
        self.btn_save_setup.setEnabled(False)
        self.btn_clear.setEnabled(False)
        self.session_label.setText('编号：' + identity + ' · ' + model)
        self.return_requested = False
        self.abort_after_count = None
        self.seen_capture_ids.clear()
        self.expected_face = None
        self.capture_requested_from = None
        self.capture_id = None
        self.retry_capture = False
        self.point_batches.clear()
        self.point_results.clear()
        self.expected_point_ids = ()
        self.first_hash = None
        self.first_capture_root = None
        self.second_capture_id = None
        self.second_capture_requested = False
        self.second_face_model_pending = False
        self.returned_to_first_photo = False
        self.thickness_state = None
        self.results.clear()
        for card in self.image_cards.values():
            card.canvas.clear_picture()
        self._reset_results()
        self._send_action('start')

    def first_face(self):
        if not self.store.current:
            old.AppNotice.information(self, '尚未启动', '请先启动本台变速箱的检测任务。')
            return
        camera = self._camera()
        phase = camera.get('state')
        if (phase not in ('WAIT_DETECT', 'WAIT_NEXT', 'WAIT_RETRY')
                or camera.get('station_role', 'standard') not in ('standard', 'middle_detect')):
            old.AppNotice.information(self, '阶段不匹配', '请等待机器人到达拍照位或返回拍照位后重试。当前阶段：' + str(phase))
            return
        retry = phase == 'WAIT_RETRY' or (phase == 'WAIT_NEXT' and bool(camera.get('last_cycle_error')))
        if not retry and self.worker is not None and self.worker.isRunning():
            old.AppNotice.information(self, '模型正在运行', '请等待当前模型处理完成后重新采图。')
            return
        if self._send_action('detect'):
            self.expected_face = 1
            self.capture_requested_from = camera.get('run_id')
            self.retry_capture = retry and self.capture_id is not None

    def second_face(self):
        camera = self._camera()
        if not self.btn_second_face.isEnabled():
            return
        if camera.get('station_role') == 'terminal_photo' and camera.get('state') == 'WAIT_RETRY':
            if self._send_action('detect'):
                self.second_capture_id = None
                self.second_face_model_pending = False
            return
        if camera.get('station_role') != 'middle_detect' or camera.get('state') != 'WAIT_SECOND_REQUEST':
            return
        payload = {'schema': 'paint_robot_task_request_v1', 'message_id': uuid4().hex, 'action': 'detect'}
        self.second_capture_requested = self._send_payload('second_face', payload)

    def _complete_aborted_session(self, snapshot):
        channel = snapshot.get('channels', {}).get('control', {})
        status = snapshot.get('robot_status') or {}
        task = self._fresh_status(status, 'task')
        if (self._command_busy() or channel.get('state') != 'connected'
                or channel.get('count', 0) <= self.abort_after_count
                or task.get('active') is not False or task.get('failure_reason') != 'stopped by user'
                or self._robot_stop_pending(status, task)):
            return
        if self.store.current:
            self._finish('已中止', '未判定')
            if self.store.current:
                return
        self.abort_after_count = None
        self.listener.pause_capture_acknowledgements.clear()
        self.return_requested = False
        self._show_command_feedback('本轮已中止。确认设备处于正常出发位置后，可启动新任务。')

    def _robot_stop_pending(self, status, task):
        camera = self._fresh_status(status, 'camera_detection')
        normal = status.get('normal_status') or {}
        return (task.get('stop_pending') or camera.get('stop_pending') or camera.get('active')
                or normal.get('arm_active'))

    def _points_capture(self):
        camera = self._camera()
        if not self._points_match_capture(camera):
            old.AppNotice.information(self, '阶段不匹配', '请等待第一面本轮三图保存并进入 WAIT_RESULT。')
            return None
        return camera

    def _points_match_capture(self, camera):
        return (bool(self.store.current) and camera.get('state') == 'WAIT_RESULT'
                and camera.get('station_role', 'standard') in ('standard', 'middle_detect')
                and bool(self.first_hash) and camera.get('run_id') == self.capture_id
                and camera.get('capture_manifest_sha256') == self.first_hash)

    def _points_problem(self, message, inline):
        if inline:
            self.manual_xyz.show_feedback(message, warning=True)
        else:
            old.AppNotice.warning(self, '测厚点未发送', message)
        return False

    def _submit_points(self, payload, source, *, inline=False):
        camera = self._camera()
        if not self._points_match_capture(camera):
            return self._points_problem('请等待第一面本轮三图保存并进入 WAIT_RESULT。', inline)
        if payload.get('capture_manifest_sha256') != self.first_hash:
            return self._points_problem('请使用当前照片批次计算的坐标。', inline)
        key = (self.capture_id, self.first_hash)
        if key in self.point_batches:
            return self._points_problem('本批已提交。请查看机器人状态和逐点回传。', inline)
        records = payload['points_xyz_camera_mm']
        ids = tuple(point['point_id'] for point in records)
        if self.retry_capture and self.expected_point_ids:
            planned = set(self.expected_point_ids)
            completed = {item['point_id'] for item in self.point_results.values() if item['success']}
            pending = planned - completed
            supplied = set(ids)
            if not pending or not pending <= supplied <= planned:
                return self._points_problem('请提供本次新照片中所有剩余点的坐标：' + '、'.join(sorted(pending)), inline)
            records = [point for point in records if point['point_id'] in pending]
            payload = dict(payload, points_xyz_camera_mm=records)
            ids = tuple(point['point_id'] for point in records)
        if not inline and old.AppNotice.question(self, '确认测厚点',
                '请确认坐标来自本轮真实图像且触碰区域安全。发送 ' + str(len(ids)) + ' 个测厚点？',
                confirm_text='发送测厚点') != old.AppNotice.Yes:
            return False
        # 对话框打开期间状态可能变化，再核对一次即将发送的照片批次。
        camera = self._camera()
        if (not self._points_match_capture(camera) or key != (self.capture_id, self.first_hash)
                or key in self.point_batches):
            return self._points_problem('机器人阶段或照片批次已更新，请核对本轮照片后再发送。', inline)
        if self.retry_capture:
            completed = {item['point_id'] for item in self.point_results.values() if item['success']}
            records = [point for point in records if point['point_id'] not in completed]
            if not records:
                return False
            ids = tuple(point['point_id'] for point in records)
            payload = dict(payload, points_xyz_camera_mm=records)
        if not self._send_payload('points', payload):
            return False
        if not self.expected_point_ids:
            self.expected_point_ids = ids
        batch = dict(source, message_id=payload['message_id'], run_id=self.capture_id,
                     root_run_id=camera.get('root_run_id'), capture_manifest_sha256=self.first_hash,
                     count=len(ids), point_ids=list(ids), points=records)
        self.point_batches[key] = batch
        self.store.result('thickness_points', batch)
        self.store.result('thickness_batches', list(self.point_batches.values()))
        return True

    def send_points_file(self):
        if self._points_capture() is None:
            return
        filename, _ = QFileDialog.getOpenFileName(self, '选择本轮真实测厚点 JSON', str(Path.home()), 'JSON (*.json)')
        if not filename:
            return
        try:
            payload = prepare_result(decode(Path(filename).read_bytes()), self.config)
            kind, points, _ = validate_result(payload)
            if kind == 'demo' or not points or payload.get('capture_manifest_sha256') != self.first_hash:
                raise ValueError('坐标必须来自本轮真实 RGB-D，且清单哈希与当前照片一致。')
        except Exception as error:
            old.AppNotice.warning(self, '结果文件无效', str(error))
            return
        self._submit_points(payload, {'file': filename})

    def toggle_manual_xyz(self):
        form = self.manual_xyz
        if not form.isHidden():
            form.hide()
            self._refresh_task_controls()
            return
        key = (self.capture_id, self.first_hash)
        if form.batch_key != key:
            remaining = None
            if self.retry_capture and self.expected_point_ids:
                completed = {item['point_id'] for item in self.point_results.values() if item['success']}
                remaining = [point for point in self.expected_point_ids if point not in completed]
            form.load_batch(key, remaining)
        form.show()
        self._refresh_task_controls()
        if form.table.rowCount():
            form.table.cellWidget(0, 1).setFocus()

    def send_manual_xyz(self):
        form = self.manual_xyz
        if form.isHidden() or not form.available or not form.confirm.isChecked():
            return
        if form.batch_key != (self.capture_id, self.first_hash):
            form.show_feedback('照片批次已更新，请重新打开手工输入。', warning=True)
            return
        try:
            payload = {
                'schema': 'paint_v54_pi_remote_result_v1', 'message_id': 'manual-' + uuid4().hex,
                'status': 'OK_3D_POINTS', 'capture_manifest_sha256': self.first_hash,
                'coordinate_frame': 'CAMERA_PINHOLE_PRELIMINARY', 'depth_source': 'MEASURED',
                'robot_motion_authorized': False, 'robot_base_coordinate_calibrated': False,
                'robot_command': None, 'point_source': 'MANUAL_XYZ_INPUT',
                'points_xyz_camera_mm': form.coordinates(),
            }
            validate_result(payload)
        except ValueError as error:
            form.show_feedback(str(error), warning=True)
            return
        if self._submit_points(payload, {'source': 'MANUAL_XYZ_INPUT'}, inline=True):
            form.confirm.setChecked(False)
            form.show_feedback('已发送，等待机器人回执。')
            self._refresh_task_controls()

    def _poll_device(self):
        if self.listener_thread is not None and not self.listener_thread.is_alive():
            self.listener = None
            self.listener_thread = None
            self._render_device_state({})
        if not self.listener:
            self.connect_device()
            return
        snapshot = self.listener.snapshot()
        self._render_device_state(snapshot)
        status = snapshot.get('robot_status') or {}
        channel = snapshot.get('channels', {}).get('control', {})
        phase = ((status.get('camera_detection') or {}).get('data') or {}).get('state')
        text = str(phase or channel.get('state') or '等待机器人')
        task = self._fresh_status(status, 'task')
        recovery = task.get('return_recovery') or {}
        if recovery.get('state') == 'running':
            text = '正在收臂' if recovery.get('retracting') else '返回充电'
        elif recovery.get('state') == 'complete':
            text = '已确认充电'
        elif task.get('failed') is True:
            text = '任务已停止'
        self.robot_phase.setText('阶段：' + text)
        if phase != self.last_phase:
            self.last_phase = phase
            if phase:
                self.log('机器人阶段：' + phase)
        if self.program_stop_reason:
            self._poll_program_stop(snapshot)
            self._refresh_task_controls(snapshot)
            return
        if self.abort_after_count is not None:
            self._complete_aborted_session(snapshot)
            self._refresh_task_controls(snapshot)
            return
        camera = status.get('camera_detection') or {}
        data = camera.get('data') or {}
        identity = data.get('run_id')
        if (camera.get('fresh') and phase == 'WAIT_RESULT' and identity
                and identity != self.capture_requested_from and identity not in self.seen_capture_ids
                and data.get('station_role', 'standard') in ('standard', 'middle_detect')):
            self._show_capture(identity, data)
        if self.point_batches and self.store.current:
            self._read_thickness(status, data if camera.get('fresh') else {})
        terminal_capture = snapshot.get('terminal_capture')
        if (terminal_capture and data.get('state') != 'WAIT_RETRY'
                and (data.get('station_role') != 'terminal_photo'
                     or terminal_capture.get('capture_set_id') == data.get('run_id'))):
            self._show_terminal_capture(terminal_capture)
        if self.store.current and self.second_face_model_pending and self.worker is None:
            self.second_face_model_pending = False
            self.start_part_detection()
        self._maybe_complete(data if camera.get('fresh') else {})
        self._refresh_task_controls(snapshot)

    def _refresh_task_controls(self, snapshot=None):
        if snapshot is None:
            snapshot = self.listener.snapshot() if self.listener else {}
        channel = (snapshot.get('channels') or {}).get('control') or {}
        connected = channel.get('state') == 'connected'
        status = snapshot.get('robot_status') or {}
        task = self._fresh_status(status, 'task')
        camera = self._fresh_status(status, 'camera_detection')
        phase = camera.get('state')
        role = camera.get('station_role', 'standard')
        active = task.get('active') is True
        session = bool(self.store.current)
        busy = self._command_busy()
        stopping = 'stop' in self.pending_commands
        inhibited = bool(task.get('safety_inhibited') or task.get('safety_checkpoint'))
        locked = bool(self.program_stop_reason)
        aborting = self.abort_after_count is not None
        can_send = connected and not busy and not inhibited and not locked and not aborting
        recovery = task.get('return_recovery') or {}
        can_retry = active and phase == 'WAIT_RETRY' and camera.get('retry_available') is True
        terminal_retry = can_retry and role == 'terminal_photo'
        at_photo = active and (phase in ('WAIT_DETECT', 'WAIT_NEXT') or can_retry)
        middle_wait = active and role == 'middle_wait' and phase == 'WAIT_NEXT'
        waiting_second = active and role == 'middle_detect' and phase == 'WAIT_SECOND_REQUEST'
        motion_issue = camera.get('motion_wait_reason')
        retry = phase == 'WAIT_RETRY' or (phase == 'WAIT_NEXT' and bool(camera.get('last_cycle_error')))
        has_model = bool(self.model_box.currentText().strip())
        supported_task = task.get('workflow') == 'robot_task_station_cycle'
        start_ready = supported_task and status.get('start_service_ready') is True
        points_sent = (self.capture_id, self.first_hash) in self.point_batches
        if task and not active:
            self.return_requested = False
        returning = (recovery.get('state') == 'running' or self.return_requested or (active and (
            camera.get('low_battery_return_pending') or camera.get('return_reason') in ('go_home', 'low_battery'))))

        link_error = channel.get('error') or self.connection_error
        link_text = '机器人已连接' if connected else '机器人重连中…' if link_error else '正在连接机器人…'
        self.connection_status.setText(link_text)
        self.connection_status.setStyleSheet('color: #07855A;' if connected else 'color: #A46B25;')
        self.chip_device.setText('● ' + link_text)
        self.btn_task_start.setEnabled(can_send and start_ready and has_model and
                                       not active and not session and self.worker is None
                                       and not self._robot_stop_pending(status, task))
        self.btn_task_start.setText('启动中…' if 'start' in self.pending_commands else
                                    '任务已停止' if session and task.get('failed') else
                                    '任务进行中' if active or session else '启动任务')
        self.btn_first_face.setEnabled(can_send and session and at_photo and not returning
                                       and (self.expected_face is None or can_retry)
                                       and role in ('standard', 'middle_detect')
                                       and (retry or self.worker is None or not self.worker.isRunning()))
        self.btn_first_face.setText('拍照中…' if (self.expected_face == 1 and phase != 'WAIT_RETRY') or 'detect' in self.pending_commands
                                    else '重拍第一面' if retry and role != 'middle_wait' else '第一面检测')
        terminal = active and role == 'terminal_photo'
        second_busy = active and session and phase != 'WAIT_RETRY' and not (locked or aborting or returning or task.get('failed')) and (
            'second_face' in self.pending_commands or (self.second_capture_requested and (
                waiting_second or terminal or camera.get('return_reason') == 'second_face_requested')))
        self.btn_second_face.setEnabled(can_send and session
                                        and (waiting_second or (terminal_retry and self.worker is None))
                                        and not motion_issue
                                        and not returning and not second_busy
                                        and self.thickness_state in ('合格', '异常', '未判定'))
        self.btn_second_face.setText('第二面进行中…' if second_busy else
                                     '重拍第二面' if terminal and phase == 'WAIT_RETRY' else '第二面检测')
        points_ready = can_send and active and not returning and not points_sent and self._points_match_capture(camera)
        self.btn_points.setEnabled(points_ready)
        self.btn_manual_xyz.setEnabled(points_ready)
        if not self.manual_xyz.isHidden():
            if not session or self.manual_xyz.batch_key != (self.capture_id, self.first_hash):
                self.manual_xyz.hide()
            else:
                self.manual_xyz.set_available(points_ready)
        self.btn_points.setText('提交中…' if 'points' in self.pending_commands
                                else '本批已提交' if points_sent and phase == 'WAIT_RESULT' else '发送测厚点 JSON')
        go_home_available = camera.get('go_home_available', at_photo or waiting_second)
        recovering = recovery.get('state') == 'waiting'
        self.btn_home.setEnabled(can_send and not returning and (
            (active and go_home_available and not motion_issue) or recovery.get('available') is True))
        self.btn_home.setToolTip((recovery.get('reason') or '') if recovering else '')
        self.btn_home.setText('返程中…' if returning or 'go_home' in self.pending_commands else '返回充电')
        self.btn_abort.setEnabled(self.listener is not None and not locked and not stopping and (active or session or busy or aborting))
        self.btn_abort.setText('中止中…' if stopping else '重试中止' if aborting else '中止任务')
        self.btn_archive.setEnabled(session and not busy and not locked and not aborting)
        can_reset, stop_status = self._program_stop_status(snapshot)
        self.btn_program_reset.setEnabled(can_reset)
        self.program_stop_status.setText(stop_status)

        if locked:
            hint = stop_status
        elif busy:
            name = 'stop' if stopping else self.command.name
            hint = '正在发送「' + COMMAND_LABELS[name] + '」，等待机器人回执。'
        elif aborting:
            hint = '正在确认中止。确认停止后自动归档，恢复「启动任务」。'
        elif not connected:
            hint = f'自动连接机器人。{link_error}' if link_error else '正在自动连接机器人，请等待。'
        elif not task:
            hint = '等待机器人更新任务状态。'
        elif recovering:
            hint = '本轮已停止。' + (recovery.get('reason') or '等待返充。')
            failure = task.get('failure_reason')
            if failure and failure != 'stopped by user':
                hint += '。' + failure
        elif recovery.get('state') == 'complete' and not active:
            hint = '已返回充电桩。可在设备状态查看充电反馈。'
        elif inhibited or (session and task.get('failed')) or (active and phase == 'FAULT'):
            reason = task.get('failure_reason') or '请在设备状态页检查机器人及安全状态。'
            hint = '机器人任务已停止或受限。' + str(reason)
        elif returning:
            hint = ('机械臂正在收回行车位，底盘保持停车。' if recovery.get('retracting')
                    else '机器人正在执行返回充电流程，可在「设备状态」查看充电状态。')
        elif active and phase == 'WAIT_RETRY':
            hint = str(camera.get('last_cycle_error') or '本次检测中断')
            if terminal_retry and self.worker is not None:
                hint += '。等待上一批第二面模型结束。'
            elif can_retry:
                hint += '。拍照位已确认，可点击重拍第二面。' if terminal else '。拍照位已确认，可点击重拍第一面。'
            elif camera.get('retry_wait_reason'):
                hint += '。' + camera['retry_wait_reason']
        elif active and motion_issue and (at_photo or waiting_second or phase == 'WAIT_TERMINAL_RETURN'):
            hint = '暂缓后续运动。' + str(motion_issue)
        elif middle_wait:
            hint = '已回到第一面拍照位。点击「返回充电」后，机械臂收回行车位，小车再回桩。'
        elif waiting_second:
            if self.btn_second_face.isEnabled():
                hint = '第一面已测厚并回到拍照位。点击「第二面检测」后，机器人会去终点自动拍照。'
            elif second_busy:
                hint = '第二面指令已发送，等待机器人开始前往终点。'
            else:
                hint = '机器人已回到第一面拍照位，等待本轮读数同步。'
        elif self.btn_first_face.isEnabled():
            hint = ('机器人已回到拍照位。点击「重拍第一面」，再用新图计算剩余测厚点。' if retry
                    else '机器人已到拍照位。点击「第一面检测」采集第一面的图像。')
        elif points_ready:
            hint = ('填写 X、Y、Z，核对本轮坐标后发送。' if not self.manual_xyz.isHidden()
                    else '本轮三图已保存。计算测厚点后，点击「发送测厚点 JSON」或「手工 XYZ 联调」。')
        elif camera.get('return_reason') in ('terminal_inspection_complete', 'terminal_photo_saved') and active:
            hint = '第二面海康图已保存，正在收臂并返回第一面拍照位。'
        elif terminal:
            capture_ack = (snapshot.get('channels') or {}).get('capture_ack') or {}
            if phase == 'WAIT_SAVED' and capture_ack.get('capture_set_id') == camera.get('run_id') and capture_ack.get('error'):
                hint = '第二面照片保存确认暂未完成。' + capture_ack['error']
            elif phase == 'WAIT_TERMINAL_RETURN':
                hint = '第二面海康图已保存，等待自动返回第一面拍照位。'
            else:
                hint = '机器人到达终点拍照位后会自动采集海康图。'
        elif camera.get('return_reason') == 'second_face_requested' and active:
            hint = '机器人正在收臂并前往终点站，到位后自动拍照。'
        elif session and not active and task.get('step_count') and task.get('step_index') == task['step_count']:
            hint = '机器人任务已结束。可查看检测结果，或点击「归档本次检测」结束本台记录。'
        elif session and (points_sent or phase in ('CLEAR_TARGETS', 'RECORD_HOME', 'WAIT_TARGETS', 'STARTING', 'RUNNING')):
            hint = '等待机器人执行测厚并逐点回传结果。'
        elif self.expected_face == 1 or (session and phase in ('CAPTURE', 'WAIT_SAVED', 'WAIT_RESULT')):
            hint = '等待第一面拍照完成并导入本轮三图。'
        elif active or session:
            hint = '等待机器人到达中间站拍照位。' if not at_photo else '等待当前模型运行完成。'
        elif task.get('mode') == 'local':
            hint = '机器人当前是本地模式。使用联机任务后可从这里启动。'
        elif not supported_task:
            hint = '请更新机器人端并启动联机完整流程，加载第一面和第二面站点。'
        elif not start_ready:
            hint = '连接已建立，等待机器人任务服务就绪。'
        elif self.worker is not None:
            hint = '当前模型仍在运行，结束后可启动下一台检测。'
        elif not has_model:
            hint = '请选择或填写当前变速箱型号。'
        else:
            hint = '点击「启动任务」。'
        self.next_action.setText('下一步　' + hint)

    def _render_device_state(self, snapshot):
        channels = snapshot.get('channels') or {}
        status = snapshot.get('robot_status') or {}
        normal = status.get('normal_status') or {}
        power = status.get('chassis_power') or {}
        for key in ('control', 'hk', 'rgbd'):
            channel = channels.get(key) or {}
            value = DEVICE_CHANNEL_STATES.get(channel.get('state'), ('等待数据', 'neutral'))
            self._set_device_status(key, *value)
            self.device_fields[key].setToolTip(channel.get('error') or '')
        agv_connected = power.get('connected')
        if agv_connected is True:
            self._set_device_status('agv', '已连接', 'good')
        elif agv_connected is False:
            self._set_device_status('agv', '未连接', 'error')
        else:
            self._set_device_status('agv', '等待数据')
        battery = power.get('battery_percent')
        self._set_device_status('battery', f'{battery}%' if battery is not None else '等待数据')
        charging = power.get('charging')
        if charging is True:
            self._set_device_status('charging', '充电中', 'good')
        else:
            self._set_device_status('charging', '未充电' if charging is False else '等待数据')

        arm_status = ((status.get('arm_status') or {}).get('data') or {})
        arm = normal.get('arm_state') or arm_status.get('state')
        arm_labels = {'IDLE': '空闲', 'DONE': '已到位', 'FAILED': '异常',
                      'WAIT_READY': '等待就绪', 'CANCELLED': '已停止', 'unknown': '等待数据'}
        if (normal.get('arm_active') or arm_status.get('active')) and str(arm or '').startswith(('PLAN_', 'EXECUTE_')):
            arm_label = '运动处理中'
        else:
            arm_label = arm_labels.get(arm, str(arm or '等待数据'))
        self._set_device_status('arm', arm_label, 'error' if arm == 'FAILED' else 'neutral')
        safety = normal.get('safety_status') or {}
        if safety.get('latched') or safety.get('inhibited'):
            self._set_device_status('safety', '有安全警告', 'error')
        elif safety.get('available'):
            self._set_device_status('safety', '无警告', 'good')
        else:
            self._set_device_status('safety', '等待数据')

        capture_ack = channels.get('capture_ack') or {}
        if capture_ack.get('error'):
            self._set_device_status('capture_ack', capture_ack['error'], 'error')
        elif capture_ack.get('state') == 'confirmed':
            self._set_device_status('capture_ack', '已确认', 'good')
        else:
            self._set_device_status('capture_ack', '等待采图')
        abnormal = status.get('abnormal_status')
        faults = (abnormal or {}).get('active_faults') or []
        if faults:
            lines = [f"{fault.get('error_code', '')} {fault.get('message', '')}".strip()
                     if isinstance(fault, dict) else str(fault) for fault in faults]
            self._set_device_status('fault', '\n'.join(lines), 'error')
        elif abnormal is None:
            self._set_device_status('fault', '等待数据')
        else:
            self._set_device_status('fault', '无活动异常', 'good')

    def _set_device_status(self, key, value, tone='neutral'):
        label = self.device_fields[key]
        label.setText(str(value))
        if label.property('deviceTone') != tone:
            color, background = DEVICE_STATUS_COLORS[tone]
            if label.property('deviceBadge'):
                label.setStyleSheet(f'color: {color}; background: {background}; border-radius: 10px; padding: 4px 10px;')
            else:
                label.setStyleSheet(f'color: {color}; background: transparent;')
            label.setProperty('deviceTone', tone)

    def _show_capture(self, identity, data):
        if not self.store.current or self.expected_face != 1:
            return
        index_path = Path(self.config['output_dir']) / '.capture_index.json'
        try:
            index = json.loads(index_path.read_text(encoding='utf-8'))
            record = index['sessions'][identity]
            if record['rgbd']['capture_manifest_sha256'] != data['capture_manifest_sha256']:
                raise ValueError('当前图片与机器人清单哈希不一致')
            root = Path(self.config['output_dir'])
            paths = {name: file_path(root, record, name) for name in ('hk.jpg', 'rgb.png', 'depth.png')}
            mapping = {'face1': paths['hk.jpg'], 'depth_rgb': paths['rgb.png'], 'depth_raw': paths['depth.png']}
            if self.retry_capture:
                self.store.image('retry_'+identity+'_hk', mapping.pop('face1'))
            for key, path in mapping.items():
                if not self.image_cards[key].canvas.set_picture(str(path), source='机器人本轮采集'):
                    raise ValueError('无法显示图像：' + str(path))
                archive_key = 'retry_'+identity+'_'+key if self.retry_capture else key
                self.store.image(archive_key, path)
            if not self.retry_capture and self.capture_id is not None:
                self.point_batches.clear()
                self.point_results.clear()
                self.expected_point_ids = ()
                self.store.result('thickness_points', None)
                self.store.result('thickness_batches', [])
                self.store.result('thickness_measurements', [])
                self.store.result('thickness_comparison', None)
                self.result_rows['thickness'].set_reading(None)
                self._reset_paint_result()
            self.thickness_state = None
            self.capture_id = identity
            self.first_hash = data['capture_manifest_sha256']
            self.store.robot({'thickness_capture_id': identity, 'thickness_capture_manifest_sha256': self.first_hash})
            if not self.retry_capture:
                self.store.robot({'first_capture_id': identity, 'first_capture_manifest_sha256': self.first_hash})
            if data.get('station_role') == 'middle_detect' and data.get('root_run_id'):
                self.first_capture_root = data['root_run_id']
                self.store.robot({'root_run_id': self.first_capture_root})
            self.seen_capture_ids.add(identity)
            self.expected_face = None
            self.result_rows['thickness'].set_result('待检测', '等待发送当前照片批次的测厚点')
            if self.retry_capture:
                self.log('测厚重拍图已保存，等待剩余点的新坐标：' + identity)
            else:
                self.log('第一面三图已保存并显示：' + identity)
                self.start_paint_detection()
        except Exception as error:
            self.log('读取本轮采集失败：' + str(error))

    def _show_terminal_capture(self, capture):
        if (not self.store.current or not self.first_capture_root or self.second_capture_id
                or not capture or capture.get('root_run_id') != self.first_capture_root):
            return
        identity = capture['capture_set_id']
        canvas = self.image_cards['face2'].canvas
        try:
            if not canvas.set_picture(capture['path'], source='机器人终点采集'):
                raise ValueError(canvas.last_error or '无法显示终点海康图')
            self.store.image('face2', capture['path'])
            self.store.robot({'second_capture_id': identity,
                              'second_capture_manifest_sha256': capture['capture_manifest_sha256']})
        except (OSError, ValueError) as error:
            self.log('第二面自动导入失败：' + str(error))
            return
        self.second_capture_id = identity
        self._reset_part_result()
        self.image_cards['part_result'].canvas.clear_picture()
        self.second_face_model_pending = True
        self.result_rows['part'].set_result('待检测', '终点海康原图已导入，等待漏装模型运行')
        self.log('第二面海康原图已自动导入：' + identity)

    def _read_thickness(self, status, camera):
        has_new_result = False
        for item in status.get('detection_results', []):
            try:
                result = validate_detection_result(item)
            except ValueError:
                continue
            key = (result['run_id'], result.get('capture_manifest_sha256'))
            batch = self.point_batches.get(key)
            identity = result['result_id']
            if (batch is None or result['point_id'] not in batch['point_ids']
                    or (result.get('root_run_id') and batch['root_run_id']
                        and result['root_run_id'] != batch['root_run_id'])
                    or identity in self.point_results):
                continue
            self.point_results[identity] = result
            has_new_result = True
            self.log('测厚回传：点=' + result['point_id'] + '，读数=' +
                     str((result.get('measurement') or {}).get('value')))
        if has_new_result:
            self.store.result('thickness_measurements', list(self.point_results.values()))
        if not self.expected_point_ids or self.thickness_state in ('合格', '异常', '未判定'):
            return
        completed = {item['point_id']: item['measurement'] for item in self.point_results.values()
                     if item['success']}
        readings = [completed[point] for point in self.expected_point_ids if point in completed]
        values_um = [float(reading['value']) * (1000 if reading['unit'] == 'mm' else 1)
                     for reading in readings]
        row = self.result_rows['thickness']
        row.set_reading(fmean(values_um) if values_um else None)
        missing = [identity for identity in self.expected_point_ids if identity not in completed]
        if missing:
            # 结束状态和逐点结果可跨轮询到达。只标记待复核，迟到的有效结果仍可补齐。
            current = (camera.get('run_id'), camera.get('capture_manifest_sha256'))
            if (self.thickness_state != '待复核' and current in self.point_batches
                    and camera.get('state') in ('WAIT_NEXT', 'WAIT_SECOND_REQUEST', 'DONE', 'FAULT')):
                self.thickness_state = '待复核'
                row.set_result('待复核', f'第一面 · {len(missing)} 个点缺少读数')
                self.store.result('thickness_comparison', {'verdict': '待复核', 'missing_point_ids': missing})
            elif values_um and self.thickness_state != '待复核':
                row.set_result('检测中', f'第一面平均 · 已收到 {len(values_um)} / {len(self.expected_point_ids)} 个点')
            return
        standard = self.store.manifest.get('thickness_standard_um')
        if not standard:
            self.thickness_state = '未判定'
        elif all(standard['minimum'] <= value <= standard['maximum'] for value in values_um):
            self.thickness_state = '合格'
        else:
            self.thickness_state = '异常'
        row.set_result(self.thickness_state, '第一面 · 平均膜厚')
        self.store.result('thickness_comparison', {'values_um': values_um, 'standard_um': standard,
                                                   'point_ids': list(self.expected_point_ids),
                                                   'verdict': self.thickness_state})
        self._maybe_complete()

    def _launch_model(self, kind, source_key):
        if self.worker is not None or self.program_stop_reason or self.abort_after_count is not None:
            return
        path = self.image_cards[source_key].canvas.file_path
        if not path:
            self.import_image(source_key)
            path = self.image_cards[source_key].canvas.file_path
        if not path:
            return
        model = self.paint_model_path if kind == 'paint' else self.part_model_path
        if not model.is_file():
            old.AppNotice.warning(self, '模型文件不存在', str(model))
            return
        result_key = kind + '_result'
        self.image_cards[result_key].canvas.clear_picture()
        self.cancel_requested = False
        self.running = True
        self.active_task = kind
        self.btn_start.setEnabled(False)
        self.btn_start_paint.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_clear.setEnabled(False)
        self.btn_import.setEnabled(False)
        worker_class = old.PaintDetectionWorker if kind == 'paint' else old.PartDetectionWorker
        model_name = self.store.manifest['gearbox_model'] if self.store.current else self.model_box.currentText().strip()
        inspection_id = self.store.manifest['session_id'] if self.store.current else None
        self.worker = worker_class(model, path, self, model_name, inspection_id)
        self.worker.progress.connect(self.log)
        self.worker.modelReady.connect(self._on_paint_model_loaded if kind == 'paint' else self._on_model_loaded)
        self.worker.detectionReady.connect(self._on_paint_ready if kind == 'paint' else self._on_part_ready)
        self.worker.failed.connect(self._on_paint_error if kind == 'paint' else self._on_part_error)
        self.worker.finished.connect(self._on_worker_finished)
        self.result_rows[kind].set_result('检测中', '正在运行模型…')
        self.log('开始' + ('漏喷' if kind == 'paint' else '漏装') + '模型推理：' + str(path))
        self.worker.start()

    def start_paint_detection(self):
        self._launch_model('paint', 'face1')

    def start_part_detection(self):
        self._launch_model('part', 'face2')

    def _on_paint_ready(self, data):
        super()._on_paint_ready(data)
        if self.store.current and not self.cancel_requested:
            self.store.image('paint_result', data['result_image_path'])
            self.store.artifact('paint_record', Path(data['result_image_path']).with_name('paint_detection_record.json'))
            self.store.result('paint', data)
        self._maybe_complete()

    def _on_part_ready(self, data):
        super()._on_part_ready(data)
        if self.store.current and not self.cancel_requested:
            self.store.image('part_result', data['result_image_path'])
            self.store.artifact('part_record', Path(data['result_image_path']).with_name('part_detection_record.json'))
            self.store.result('part', data)
        self._maybe_complete()

    def _dependency_error(self, message):
        if "No module named 'ultralytics'" in message:
            return (message + '\n\n当前程序使用的 Python：' + sys.executable +
                    '\n该 Python 环境未安装 ultralytics。请在麒麟终端激活 industrial_ai，'
                    '运行 python -c "import ultralytics; print(ultralytics.__version__)" 核对，'
                    '然后用同一环境启动本程序。')
        return message

    def _on_paint_error(self, message):
        super()._on_paint_error(self._dependency_error(message))

    def _on_part_error(self, message):
        super()._on_part_error(self._dependency_error(message))

    def _reset_results(self):
        super()._reset_results()
        self.result_rows['paint'].set_result('待检测', '第一面海康原图用于漏喷检测')
        self.result_rows['part'].set_result('待检测', '第二面海康原图用于漏装检测')
        self.result_rows['thickness'].set_result('待检测', '等待本轮测厚点和仪器读数')
        self.result_rows['thickness'].set_reading(None)
        self._set_summary('--', '等待第一面漏喷与测厚、第二面漏装全部完成')

    def _reset_part_result(self):
        super()._reset_part_result()
        self.result_rows['part'].set_result('待检测', '第二面海康原图用于漏装检测')

    def _reset_paint_result(self):
        super()._reset_paint_result()
        self.result_rows['paint'].set_result('待检测', '第一面海康原图用于漏喷检测')

    def _on_worker_finished(self):
        super()._on_worker_finished()
        if self.store.current:
            self.btn_clear.setEnabled(False)
        self._refresh_task_controls()

    def _append_history(self, _record):
        # v5 的临时内存表改为磁盘索引；归档后统一刷新。
        self._refresh_history()

    def on_image_clicked(self, key):
        if key in ('paint_result', 'part_result', 'depth_raw', 'depth_rgb', 'face1', 'face2'):
            canvas = self.image_cards[key].canvas
            if canvas.file_path:
                old.ImageViewerDialog(dict(old.IMAGE_SLOTS)[key], canvas.file_path, self,
                                      source_pixmap=canvas.image).exec_()
            elif key not in ('paint_result', 'part_result'):
                self.import_image(key)

    def import_image(self, key):
        if key not in dict(old.INPUT_SLOTS):
            return
        if (key == 'face2' and self.store.current and
                (self.first_capture_root or not self.first_hash)):
            old.AppNotice.information(self, '第二面自动收图', '终点海康图保存后会自动导入第二面。')
            return
        image_filter = ('深度数据 (*.png *.npy);;所有文件 (*)' if key == 'depth_raw'
                        else '图片 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)')
        filename, _ = QFileDialog.getOpenFileName(self, '导入' + dict(old.IMAGE_SLOTS)[key],
                                                  str(Path.home()), image_filter)
        if not filename:
            return
        canvas = self.image_cards[key].canvas
        if not canvas.set_picture(filename, source='人工导入'):
            old.AppNotice.warning(self, '图像读取失败', filename + '\n' + str(canvas.last_error or '未知错误'))
            return
        if self.store.current:
            self.store.image(key, filename)
        self.log('已人工导入' + dict(old.IMAGE_SLOTS)[key] + '：' + filename)
        if key == 'face1':
            self._reset_paint_result()
            self.image_cards['paint_result'].canvas.clear_picture()
        elif key == 'face2':
            self._reset_part_result()
            self.image_cards['part_result'].canvas.clear_picture()

    def _maybe_complete(self, camera=None):
        if not self.store.current or self.program_stop_reason or self.abort_after_count is not None:
            return
        if self.first_capture_root:
            camera = self._camera() if camera is None else camera
            if (camera.get('station_role') == 'middle_wait' and camera.get('state') == 'WAIT_NEXT'
                    and camera.get('root_run_id') == self.first_capture_root):
                self.returned_to_first_photo = True
            if not self.second_capture_id or not self.returned_to_first_photo:
                return
        if not (self.paint_data and self.part_data and self.thickness_state in ('合格', '异常')):
            return
        states = (self.paint_data['paint_state'], self.part_data['part_state'], self.thickness_state)
        verdict = '初步合格（待复核）' if all(value == '合格' for value in states) else '异常'
        self._set_summary(verdict, '漏喷、测厚、漏装三项已完成；漏喷模型仍需现场复核',
                          'waiting' if verdict.startswith('初步合格') else 'bad')
        self._finish('已完成', verdict)

    def archive_current(self):
        if not self.store.current:
            old.AppNotice.information(self, '暂无任务', '没有待归档的检测。')
            return
        if old.AppNotice.question(self, '归档检测', '当前未形成完整综合结论时将标记“未完成”。确认归档？',
                                  confirm_text='归档') != old.AppNotice.Yes:
            return
        if self.program_stop_reason or self.abort_after_count is not None:
            return
        self._finish('未完成', '未判定')

    def _finish(self, status, verdict):
        try:
            path = self.store.finish(status, verdict)
            self.second_capture_requested = False
            self.second_face_model_pending = False
            self.log('检测归档完成：' + str(path))
            self.session_label.setText('当前无检测任务 · 最近归档：' + path.stem)
            self.model_box.setEnabled(True)
            self.standard_min.setEnabled(True)
            self.standard_max.setEnabled(True)
            self.btn_save_setup.setEnabled(True)
            self.btn_clear.setEnabled(True)
            self._refresh_history()
            self._refresh_task_controls()
        except Exception as error:
            old.AppNotice.warning(self, '归档失败', str(error))

    def _refresh_history(self):
        if not hasattr(self, 'history_list'):
            return
        view = self.history_list
        selected = view.currentItem()
        identity_before = selected.data(Qt.UserRole) if selected is not None else None
        active = self.store.current.name if self.store.current is not None else None
        checked = set(self._checked_records())
        self.history_rows = self.store.history(cleaned=self.show_cleaned_records)
        view.blockSignals(True)
        selected_row = 0 if self.history_rows else -1
        try:
            self.selected_record_card = None
            self.record_checks = {}
            view.clear()
            for row, (identity, model, started, status, verdict, _) in enumerate(self.history_rows):
                card = QFrame()
                card.setObjectName('historyRecordCard')
                self._style_history_card(card)
                line = QHBoxLayout(card)
                line.setContentsMargins(13, 9, 13, 9)
                line.setSpacing(11)
                check = QCheckBox()
                check.setAccessibleName(f'勾选记录 {identity}')
                check.setEnabled(identity != active)
                check.setChecked(identity != active and identity in checked)
                check.stateChanged.connect(self._sync_record_actions)
                self.record_checks[identity] = check
                line.addWidget(check)
                info = QVBoxLayout()
                info.setSpacing(4)
                model_label = old.make_label(str(model), 12, '#17375F', True)
                model_label.setTextFormat(Qt.PlainText)
                info.addWidget(model_label)
                date = old.make_label(f'{self._record_date(started)} · {status}', 9, '#526B87')
                info.addWidget(date)
                line.addLayout(info, 1)
                label = old.make_label(str(verdict), 9, '#526B87', True)
                label.setWordWrap(True)
                label.setTextFormat(Qt.PlainText)
                self._style_record_verdict(label, verdict)
                line.addWidget(label)
                item = QListWidgetItem()
                item.setData(Qt.UserRole, identity)
                item.setSizeHint(card.sizeHint().expandedTo(QSize(0, 72)))
                view.addItem(item)
                view.setItemWidget(item, card)
                if identity == identity_before:
                    selected_row = row
            if selected_row >= 0:
                view.setCurrentRow(selected_row)
        finally:
            view.blockSignals(False)
        self.record_count.setText(f'{len(self.history_rows)} 条')
        self._sync_record_actions()
        self._open_record(selected_row)

    @staticmethod
    def _style_history_card(card, selected=False):
        background, border = ('#ECF5FE', '#89B8E7') if selected else ('#F8FBFF', '#DFEAF6')
        card.setStyleSheet(
            f'QFrame#historyRecordCard {{ background: {background}; border: 1px solid {border}; border-radius: 9px; }}')

    @staticmethod
    def _style_record_verdict(label, verdict):
        tone = {'异常': 'error', '合格': 'good', '初步合格（待复核）': 'waiting'}.get(verdict, 'neutral')
        ink, fill = DEVICE_STATUS_COLORS[tone]
        label.setStyleSheet(f'color: {ink}; background: {fill}; border-radius: 9px; padding: 4px 8px;')

    @staticmethod
    def _record_date(started):
        try:
            return datetime.fromisoformat(started).strftime('%Y-%m-%d %H:%M')
        except ValueError:
            return started

    def _checked_records(self):
        return [identity for identity, check in self.record_checks.items() if check.isChecked()]

    def _sync_record_actions(self, *_):
        cleaned = self.show_cleaned_records
        self.btn_clean_records.setText('恢复所选' if cleaned else '清理所选')
        self.btn_clean_records.setEnabled(bool(self._checked_records()))
        self.btn_export_excel.setEnabled(bool(self.history_rows) and not cleaned)

    def _change_record_filter(self, index):
        cleaned = index == 1
        if self.show_cleaned_records == cleaned:
            return
        self.show_cleaned_records = cleaned
        self.record_notice.hide()
        self._refresh_history()

    def _record_feedback(self, message, *, warning=False):
        self.record_notice.setText(message)
        self.record_notice.setStyleSheet(f"color: {'#A4373C' if warning else '#526B87'};")
        self.record_notice.show()

    def _clean_selected_records(self):
        identities = self._checked_records()
        if not identities:
            return
        cleaned = self.show_cleaned_records
        if not cleaned and old.AppNotice.question(
                self, '清理检测记录', f'将 {len(identities)} 条记录移到「已清理」？之后可从该列表恢复。',
                confirm_text='清理所选') != old.AppNotice.Yes:
            return
        try:
            count = self.store.set_cleaned(identities, cleaned=not cleaned)
        except Exception as error:
            self._record_feedback('记录更新失败。' + str(error), warning=True)
            return
        self._refresh_history()
        self._record_feedback(f'已恢复 {count} 条记录。' if cleaned else f'已清理 {count} 条记录，可在「已清理」恢复。')

    def _open_record(self, row):
        if self.selected_record_card is not None:
            self._style_history_card(self.selected_record_card)
        current = self.history_list.item(row)
        self.selected_record_card = self.history_list.itemWidget(current) if current else None
        if self.selected_record_card is not None:
            self._style_history_card(self.selected_record_card, True)
        content = QWidget()
        content.setObjectName('recordDetailContent')
        content.setStyleSheet('QWidget#recordDetailContent { background: white; }')
        layout = QVBoxLayout(content)
        layout.setContentsMargins(2, 3, 2, 6)
        layout.setSpacing(11)
        self.record_details.setWidget(content)
        if not 0 <= row < len(self.history_rows):
            layout.addWidget(old.make_label('暂无记录', 11, '#526B87'))
            layout.addStretch(1)
            return
        record = self.history_rows[row]
        identity, model, started, status, verdict, _ = record
        model_label = old.make_label(str(model), 20, '#17375F', True)
        model_label.setTextFormat(Qt.PlainText)
        model_label.setWordWrap(True)
        layout.addWidget(model_label)
        verdict_label = old.make_label(str(verdict), 11, '#17375F', True)
        verdict_label.setTextFormat(Qt.PlainText)
        verdict_label.setWordWrap(True)
        self._style_record_verdict(verdict_label, verdict)
        layout.addWidget(verdict_label, alignment=Qt.AlignLeft)
        metadata = old.make_label(f'{self._record_date(started)}   {status}\n{identity}', 10, '#526B87')
        metadata.setTextFormat(Qt.PlainText)
        metadata.setWordWrap(True)
        layout.addWidget(metadata)
        path = self.store.archive_file(record)
        if path is None:
            layout.addWidget(old.make_label('等待归档文件' if status == '进行中' else '归档文件未找到', 10, '#9B3B21'))
            layout.addStretch(1)
            return
        try:
            with zipfile.ZipFile(path) as archive:
                manifest = json.loads(archive.read('manifest.json'))
                if not isinstance(manifest, dict):
                    raise ValueError('归档记录格式无效')
                report = archive.read('report.txt').decode('utf-8') if 'report.txt' in archive.namelist() else ''
                images = manifest.get('images') or {}
                previews = {}
                for key, entry in images.items():
                    try:
                        pixmap = old.pixmap_from_bytes(archive.read(entry['path']), depth=key.endswith('depth_raw'))
                        if not pixmap.isNull():
                            previews[key] = pixmap.scaled(172, 96, Qt.KeepAspectRatio, Qt.SmoothTransformation)
                    except (OSError, ValueError, KeyError, zipfile.BadZipFile):
                        continue
        except (OSError, ValueError, KeyError, zipfile.BadZipFile) as error:
            note = old.make_label('无法读取归档。' + str(error), 10, '#9B3B21')
            note.setTextFormat(Qt.PlainText)
            note.setWordWrap(True)
            layout.addWidget(note)
            layout.addStretch(1)
            return
        results = manifest.get('results') or {}
        average = average_thickness(results)
        thickness = (results.get('thickness_comparison') or {}).get('verdict')
        value = f'{average:.6g} μm' if average is not None else '无读数'
        summary = old.card_frame()
        summary_layout = QGridLayout(summary)
        summary_layout.setContentsMargins(12, 10, 12, 10)
        summary_layout.setHorizontalSpacing(14)
        summary_layout.setVerticalSpacing(8)
        summary_layout.setColumnStretch(1, 1)
        for index, (title, text) in enumerate((
            ('漆面漏喷', (results.get('paint') or {}).get('paint_state') or '未检测'),
            ('零件漏装', (results.get('part') or {}).get('part_state') or '未检测'),
            ('漆膜厚度', value + (f' · {thickness}' if thickness else '')),
        )):
            summary_layout.addWidget(old.make_label(title, 10, '#526B87'), index, 0)
            label = old.make_label(str(text), 11, '#17375F', True)
            label.setTextFormat(Qt.PlainText)
            label.setWordWrap(True)
            summary_layout.addWidget(label, index, 1)
        layout.addWidget(summary)
        details = self._inspection_notes(manifest)
        if details:
            layout.addWidget(old.make_label('检测说明', 11, '#0C2C57', True))
            description = old.make_label('\n'.join(details), 10, '#42617E')
            description.setTextFormat(Qt.PlainText)
            description.setWordWrap(True)
            layout.addWidget(description)
        if images:
            layout.addWidget(old.make_label('归档图片', 11, '#0C2C57', True))
            gallery = QGridLayout()
            gallery.setSpacing(9)
            for index, (key, item) in enumerate(images.items()):
                title = self._archive_photo_title(key)
                depth = key.endswith('depth_raw')
                button = QToolButton()
                button.setText(title.replace(' · ', '\n', 1))
                button.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
                button.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
                button.setMinimumHeight(138)
                button.setStyleSheet(
                    'QToolButton { color: #224F80; background: #F5F9FE; border: 1px solid #D5E5F6; '
                    'border-radius: 9px; padding: 5px; } QToolButton:hover { background: #E8F2FE; }')
                if key in previews:
                    button.setIcon(QIcon(previews[key]))
                    button.setIconSize(QSize(172, 96))
                button.clicked.connect(lambda _, entry=item, name=title, raw=depth:
                                       self._open_record_image(path, entry, name, raw))
                gallery.addWidget(button, index // 2, index % 2)
            gallery.setColumnStretch(0, 1)
            gallery.setColumnStretch(1, 1)
            layout.addLayout(gallery)
        if report:
            report_view = QPlainTextEdit(report)
            report_view.setReadOnly(True)
            report_view.setMinimumHeight(220)
            report_view.hide()
            button = QPushButton('查看完整报告')
            button.setObjectName('minorButton')
            button.clicked.connect(lambda: self._toggle_record_report(button, report_view))
            layout.addWidget(button)
            layout.addWidget(report_view)
        layout.addStretch(1)

    @staticmethod
    def _toggle_record_report(button, report):
        show = report.isHidden()
        report.setVisible(show)
        button.setText('收起完整报告' if show else '查看完整报告')

    def _open_record_image(self, path, entry, title, depth):
        try:
            with zipfile.ZipFile(path) as archive:
                image = old.pixmap_from_bytes(archive.read(entry['path']), depth=depth)
            if image.isNull():
                raise ValueError('归档图片无法解码')
        except (OSError, ValueError, KeyError, zipfile.BadZipFile) as error:
            self._record_feedback(str(error), warning=True)
            return
        old.ImageViewerDialog(title, str(path), self, source_pixmap=image).exec_()

    @staticmethod
    def _archive_photo_title(key):
        names = dict(old.IMAGE_SLOTS)
        if key in names:
            return names[key]
        if key.startswith('retry_'):
            for suffix, name in (('_depth_raw', '深度图'), ('_depth_rgb', 'RGB 图'), ('_hk', '海康图')):
                if key.endswith(suffix):
                    return f'重测 · {name}'
            return '重测图像'
        return key

    @staticmethod
    def _inspection_notes(manifest):
        results = manifest.get('results') or {}
        notes = []
        for key, label in (('paint', '漆面漏喷'), ('part', '零件漏装')):
            result = results.get(key) or {}
            if result.get(key + '_detail'):
                notes.append(f"{label}：{result[key + '_detail']}")
        comparison = results.get('thickness_comparison') or {}
        values = [value for value in (comparison.get('values_um') or [])
                  if type(value) in (int, float) and isfinite(value)]
        if values:
            notes.append('测厚读数：' + '、'.join(f'{value:.6g}' for value in values) + ' μm')
        elif comparison.get('missing_point_ids'):
            notes.append(f"测厚待复核：{len(comparison['missing_point_ids'])} 个点未获得有效读数。")
        standard = manifest.get('thickness_standard_um') or {}
        if standard.get('minimum') is not None and standard.get('maximum') is not None:
            notes.append(f"膜厚标准：{standard['minimum']}–{standard['maximum']} μm")
        failure = (manifest.get('robot') or {}).get('failure_before_stop')
        if failure:
            notes.append(f'中止前异常：{failure}')
        return notes

    def export_report(self):
        if self.store.current:
            old.AppNotice.information(self, '检测进行中', '本轮归档后可在「检测记录」查看报告。')
        else:
            self.record_filters.button(0).setChecked(True)
            if self.show_cleaned_records:
                self._change_record_filter(0)
            else:
                self._refresh_history()
            if self.history_rows:
                self.history_list.setCurrentRow(0)
            self.sidebar.select_route('records')
            self._open_page('records')

    def export_excel(self):
        records = self.store.history()
        if not records:
            return
        filename, _ = QFileDialog.getSaveFileName(
            self, '导出检测记录', str(Path.home() / '变速箱检测记录.xlsx'), 'Excel 工作簿 (*.xlsx)')
        if not filename:
            return
        path = Path(filename)
        if path.suffix.lower() != '.xlsx':
            path = path.with_name(path.name + '.xlsx')
        rows = []
        details = []
        for record in records:
            identity, model, started, status, verdict, recorded_file = record
            try:
                started = datetime.fromisoformat(started)
            except ValueError:
                pass
            average = None
            notes = []
            images = []
            archive_path = self.store.archive_file(record)
            if archive_path is not None:
                try:
                    with zipfile.ZipFile(archive_path) as archive:
                        manifest = json.loads(archive.read('manifest.json'))
                        if not isinstance(manifest, dict):
                            raise ValueError('归档记录格式无效')
                        results = manifest.get('results') or {}
                        average = average_thickness(results)
                        notes = [
                            f"{label}判定：{(results.get(key) or {}).get(field) or '未检测'}"
                            for key, field, label in (
                                ('paint', 'paint_state', '漆面漏喷'),
                                ('part', 'part_state', '零件漏装'),
                                ('thickness_comparison', 'verdict', '漆膜厚度'),
                            )
                        ]
                        notes.extend(self._inspection_notes(manifest))
                        if manifest.get('finished_at'):
                            notes.append('结束时间：' + self._record_date(manifest['finished_at']))
                        for key, entry in (manifest.get('images') or {}).items():
                            title = self._archive_photo_title(key)
                            try:
                                pixmap = old.pixmap_from_bytes(archive.read(entry['path']), depth=key.endswith('depth_raw'))
                                if pixmap.isNull():
                                    raise ValueError('无法解码')
                                image = pixmap.scaled(350, 230, Qt.KeepAspectRatio, Qt.SmoothTransformation)
                                buffer = QBuffer()
                                buffer.open(QIODevice.WriteOnly)
                                if not image.save(buffer, 'JPEG', 90):
                                    raise ValueError('无法生成预览')
                                images.append((title, bytes(buffer.data()), image.width(), image.height()))
                            except (OSError, ValueError, KeyError, zipfile.BadZipFile):
                                notes.append(f'图片预览不可用：{title}')
                except (OSError, ValueError, KeyError, zipfile.BadZipFile):
                    notes.append('归档内容无法读取。')
            else:
                notes.append('本轮尚未归档。' if status == '进行中' else '未找到归档文件。')
            if archive_path is not None:
                try:
                    recorded_file = str(archive_path.relative_to(self.store.root))
                except ValueError:
                    recorded_file = str(archive_path)
            summary = (identity, model, started, status, verdict, average, recorded_file)
            rows.append(summary)
            details.append((summary, notes, images))
        try:
            export_records(path, rows, details)
        except (OSError, ValueError) as error:
            self._record_feedback('Excel 导出失败。' + str(error), warning=True)
            return
        self._record_feedback(f'已导出 {len(rows)} 条记录到 {path.name}。')
        self.log('检测记录 Excel 已导出：' + str(path))

    def closeEvent(self, event):
        if self._command_busy():
            old.AppNotice.information(self, '命令执行中', '请等机器人请求结束后再关闭。')
            event.ignore()
            return
        super().closeEvent(event)
        if event.isAccepted():
            self.device_timer.stop()
            if self.store.current:
                try:
                    self._finish('程序急停中止' if self.program_stop_reason else '未完成', '未判定')
                except Exception:
                    pass
            if self.listener:
                self.listener.stop.set()
                self.listener.server.close()
            self.store.close()


def main():
    app = QApplication([])
    app.setApplicationName(old.APP_TITLE)
    app.setStyle('Fusion')
    window = InspectionWindow()
    window.show()
    return app.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
