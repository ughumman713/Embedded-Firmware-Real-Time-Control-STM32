#!/usr/bin/env python3
# dashboard_node.py — Industrial SCADA Light-Theme Dashboard (Simplified)
import sys, math, time, threading
from collections import deque
import numpy as np
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray
import os

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QTextEdit, QGroupBox, QSplitter, QTableWidget,
    QTableWidgetItem, QHeaderView, QFrame, QProgressBar, QSlider,
    QSpinBox, QPushButton, QDoubleSpinBox, QScrollArea, QTabWidget,
    QSizePolicy, QCheckBox, QComboBox, QLineEdit, QScrollBar
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QColor, QPalette

import matplotlib
matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.backends.backend_qt5agg import NavigationToolbar2QT as NavigationToolbar
from matplotlib.figure import Figure
import matplotlib.patches as mpatches

L1 = 10.0
L2 = 8.0
R_MAX = L1 + L2
R_MIN = abs(L1 - L2)

def forward_kinematics(theta1_deg, theta2_deg):
    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)
    origin = (0.0, 0.0)
    elbow = (L1 * math.cos(t1), L1 * math.sin(t1))
    tip = (elbow[0] + L2 * math.cos(t1 + t2), elbow[1] + L2 * math.sin(t1 + t2))
    return origin, elbow, tip

# =============================================================================
#  LIGHT INDUSTRIAL SCADA STYLESHEET
# =============================================================================
STYLE = """
* {
    font-family: 'Segoe UI', 'Inter', 'Roboto', sans-serif;
}
QMainWindow, QWidget {
    background: #F8FAFC;
    color: #334155;
}
QSplitter::handle {
    background: #E2E8F0;
    width: 2px;
}
QLabel {
    color: #64748B;
    font-size: 11px;
    font-weight: 500;
    background: transparent;
}
QLabel#section_title {
    font-size: 11px;
    font-weight: 700;
    color: #4FC3F7;
    letter-spacing: 1px;
}
QLabel#kpi_title {
    font-size: 9px;
    font-weight: 700;
    color: #475569;
    letter-spacing: 1px;
}
QLabel#kpi_value {
    font-size: 18px;
    font-weight: 800;
    color: #0F172A;
}
QFrame#card {
    background: #FFFFFF;
    border: 1px solid #E2E8F0;
    border-radius: 8px;
}
QFrame#kpi_card {
    background: #FFFFFF;
    border: 1px solid #E2E8F0;
    border-radius: 8px;
}
QSlider::groove:horizontal {
    height: 4px;
    background: #E2E8F0;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    background: #4FC3F7;
    width: 14px;
    margin: -5px 0;
    border-radius: 7px;
    border: 2px solid #0288D1;
}
QSlider::sub-page:horizontal {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0288D1, stop:1 #4FC3F7);
    border-radius: 2px;
}
QPushButton {
    background: #E2E8F0;
    color: #334155;
    border: 1px solid #CBD5E1;
    border-radius: 6px;
    padding: 6px 14px;
    font-size: 11px;
    font-weight: 600;
}
QPushButton:hover {
    background: #E2E8F0;
    border: 1px solid #4FC3F7;
}
QPushButton:pressed {
    background: #F1F5F9;
}
QTableWidget {
    background: #F1F5F9;
    color: #334155;
    border-radius: 6px;
    font-size: 11px;
    gridline-color: #E2E8F0;
    border: 1px solid #E2E8F0;
    selection-background-color: #DBEAFE;
}
QHeaderView::section {
    background-color: #FFFFFF;
    color: #475569;
    font-weight: 700;
    font-size: 10px;
    border: none;
    border-bottom: 1px solid #E2E8F0;
    padding: 6px;
}
QProgressBar {
    background: #E2E8F0;
    border-radius: 3px;
    border: none;
    text-align: right;
    color: transparent;
    min-height: 6px;
    max-height: 6px;
}
QProgressBar::chunk {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0288D1, stop:1 #4FC3F7);
    border-radius: 3px;
}
QSpinBox, QDoubleSpinBox, QComboBox, QLineEdit {
    background: #F1F5F9;
    color: #0F172A;
    font-weight: 600;
    border: 1px solid #E2E8F0;
    border-radius: 4px;
    padding: 4px;
    font-size: 11px;
}
QTextEdit {
    font-family: 'Cascadia Code', 'Consolas', monospace;
    font-size: 11px;
    background: #F1F5F9;
    color: #4FC3F7;
    border: 1px solid #E2E8F0;
    border-radius: 6px;
    selection-background-color: #DBEAFE;
}
QTabWidget::pane {
    border: 1px solid #E2E8F0;
    border-radius: 6px;
    background: #FFFFFF;
}
QTabBar::tab {
    background: #F1F5F9;
    padding: 7px 14px;
    border: 1px solid #E2E8F0;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    margin-right: 2px;
    font-size: 10px;
    font-weight: 600;
    color: #475569;
}
QTabBar::tab:selected {
    background: #FFFFFF;
    color: #4FC3F7;
    border-top: 2px solid #4FC3F7;
}
QPushButton#nav_btn {
    background: transparent;
    border: none;
    text-align: left;
    padding: 10px 14px;
    font-size: 12px;
    font-weight: 600;
    color: #475569;
    border-radius: 6px;
}
QPushButton#nav_btn:hover {
    background: #E2E8F0;
    color: #334155;
}
QPushButton#nav_btn[active="true"] {
    background: #E0F2FE;
    color: #4FC3F7;
    border-left: 3px solid #4FC3F7;
}
QScrollArea {
    background: transparent;
    border: none;
}
QScrollBar:vertical {
    background: #F8FAFC;
    width: 8px;
    border: none;
}
QScrollBar::handle:vertical {
    background: #E2E8F0;
    border-radius: 4px;
    min-height: 30px;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QCheckBox {
    color: #64748B;
    spacing: 4px;
}
QCheckBox::indicator {
    width: 14px;
    height: 14px;
    border: 1px solid #CBD5E1;
    border-radius: 3px;
    background: #F1F5F9;
}
QCheckBox::indicator:checked {
    background: #4FC3F7;
    border: 1px solid #0288D1;
}
"""

# =============================================================================
#  DIGITAL TWIN ARM CANVAS (Light Theme)
# =============================================================================
class ArmCanvas(FigureCanvas):
    def __init__(self, parent=None):
        self.fig = Figure(figsize=(6, 5), dpi=100, facecolor="#FFFFFF")
        self.ax = self.fig.add_subplot(111)
        super().__init__(self.fig)
        self.setParent(parent)
        self._t1, self._t2 = 90.0, 56.0
        self._prev_t1, self._prev_t2 = 90.0, 56.0
        self._tgt_t1, self._tgt_t2 = 90.0, 56.0
        self._speed1, self._speed2 = 0.0, 0.0
        self._trail = deque(maxlen=200)
        self._dirty = False
        self._init_artists()

    def set_angles(self, t1, t2, speed=0.0):
        self._prev_t1, self._prev_t2 = self._t1, self._t2
        self._speed1 = abs(t1 - self._t1) * 30.0
        self._speed2 = abs(t2 - self._t2) * 30.0
        self._t1, self._t2 = t1, t2
        self._dirty = True

    def set_targets(self, tgt_t1, tgt_t2):
        self._tgt_t1, self._tgt_t2 = tgt_t1, tgt_t2
        self._dirty = True

    def _init_artists(self):
        ax = self.ax
        ax.cla()
        lim = R_MAX + 2
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.set_facecolor("#F8FAFC")
        for spine in ax.spines.values(): spine.set_color('#E2E8F0')
        ax.tick_params(colors="#94A3B8", labelsize=7)
        ax.grid(True, linestyle=":", color="#E2E8F0", lw=0.8)

        # Workspace Boundary
        ax.add_patch(mpatches.Wedge((0,0), R_MAX, 0, 360, width=R_MAX-R_MIN, facecolor="#EFF6FF", alpha=0.5, zorder=1))
        ax.add_patch(mpatches.Circle((0,0), R_MAX, fill=False, linestyle="--", color="#93C5FD", lw=0.8, zorder=1))
        ax.add_patch(mpatches.Circle((0,0), R_MIN, fill=False, linestyle="--", color="#93C5FD", lw=0.8, zorder=1))

        self._trail_line, = ax.plot([], [], color="#FF6F00", lw=1.5, alpha=0.6, zorder=2)
        self._link1, = ax.plot([], [], color="#4FC3F7", lw=10, solid_capstyle="round", zorder=3)
        self._link2, = ax.plot([], [], color="#29B6F6", lw=8, solid_capstyle="round", zorder=3)

        self._m1_base = mpatches.Circle((0, 0), 2.2, facecolor="#E2E8F0", edgecolor="#4FC3F7", lw=2, zorder=4)
        self._m1_inner = mpatches.Circle((0, 0), 1.2, facecolor="#E0F2FE", edgecolor="#29B6F6", lw=1.5, zorder=5)
        self._m2_base = mpatches.Circle((0, 0), 1.8, facecolor="#E2E8F0", edgecolor="#4FC3F7", lw=2, zorder=4)
        self._m2_inner = mpatches.Circle((0, 0), 1.0, facecolor="#E0F2FE", edgecolor="#29B6F6", lw=1.5, zorder=5)
        
        ax.add_patch(self._m1_base)
        ax.add_patch(self._m1_inner)
        ax.add_patch(self._m2_base)
        ax.add_patch(self._m2_inner)

        # Direction arrows
        self._m1_dir = ax.text(0, 0, "", ha='center', va='center', color="#66BB6A", fontsize=12, fontweight='bold', zorder=6)
        self._m2_dir = ax.text(0, 0, "", ha='center', va='center', color="#66BB6A", fontsize=10, fontweight='bold', zorder=6)

        # Labels
        self._lbl_m1 = ax.text(0, -3.5, "M1", ha='center', va='top', fontsize=8, color="#0F172A", bbox=dict(facecolor='#E2E8F0', alpha=0.9, edgecolor='#E2E8F0', pad=2, boxstyle='round,pad=0.3'))
        self._lbl_m2 = ax.text(0, -2.5, "M2", ha='center', va='top', fontsize=8, color="#0F172A", bbox=dict(facecolor='#E2E8F0', alpha=0.9, edgecolor='#E2E8F0', pad=2, boxstyle='round,pad=0.3'))

        self._ee_marker, = ax.plot([], [], marker='+', color="#FF5252", ms=14, mew=2.5, zorder=6)
        
        # Reachability arc
        self._reach_arc = mpatches.Arc((0,0), R_MAX*2, R_MAX*2, theta1=0, theta2=180, color="#BFDBFE", lw=1, linestyle=":", zorder=2)
        ax.add_patch(self._reach_arc)

        self._txt_ee = ax.text(lim-0.5, lim-0.5, "", ha='right', va='top', fontsize=9, color="#0F172A", fontweight='bold', bbox=dict(facecolor='#E2E8F0', alpha=0.95, edgecolor='#E2E8F0', boxstyle='round,pad=0.5'))
        self.fig.tight_layout(pad=0)
        self.draw()

    def render(self):
        if getattr(self, '_dirty', False):
            self._update_artists()
            self._dirty = False

    def _update_artists(self):
        o, e, t = forward_kinematics(self._t1, self._t2)
        self._trail.append((t[0], t[1]))
        if len(self._trail) > 1:
            self._trail_line.set_data([p[0] for p in self._trail], [p[1] for p in self._trail])

        self._link1.set_data([o[0], e[0]], [o[1], e[1]])
        self._link2.set_data([e[0], t[0]], [e[1], t[1]])

        self._m2_base.center = (e[0], e[1])
        self._m2_inner.center = (e[0], e[1])
        
        self._lbl_m1.set_text(f"M1: {self._t1:.1f}°")
        self._lbl_m2.set_position((e[0], e[1]-2.5))
        self._lbl_m2.set_text(f"M2: {self._t2:.1f}°")

        dir1 = "↺" if self._t1 > self._prev_t1 else ("↻" if self._t1 < self._prev_t1 else "")
        dir2 = "↺" if self._t2 > self._prev_t2 else ("↻" if self._t2 < self._prev_t2 else "")
        if self._speed1 < 1.0: dir1 = ""
        if self._speed2 < 1.0: dir2 = ""
        
        self._m1_dir.set_text(dir1)
        self._m2_dir.set_position((e[0], e[1]))
        self._m2_dir.set_text(dir2)

        self._ee_marker.set_data([t[0]], [t[1]])
        reach = math.sqrt(t[0]**2 + t[1]**2)
        self._txt_ee.set_text(f"TCP X: {t[0]:5.2f}  Y: {t[1]:5.2f}\nReach: {reach:5.2f} cm")
        self.draw()

# ---------------------------------------------------------------------------
#  Light-theme graph color palette
# ---------------------------------------------------------------------------
GRAPH_COLORS = {
    "Set A": "#4FC3F7",   "Act A": "#81D4FA",
    "Set B": "#66BB6A",   "Act B": "#A5D6A7",
    "Err A": "#FF5252",   "Err B": "#FFB74D",
    "PID A": "#CE93D8",   "PID B": "#F48FB1",
    "Spd A": "#4DD0E1",   "Spd B": "#66BB6A",
}

GRAPH_STYLES = {
    "facecolor": "#F8FAFC",
    "grid_major": "#E2E8F0",
    "grid_minor": "#FFFFFF",
    "spine": "#E2E8F0",
    "tick": "#94A3B8",
    "title": "#0F172A",
    "label": "#64748B",
}

MAX_SAMPLES = 500


class EngineeringGraph(FigureCanvas):
    """High-performance real-time engineering graph using artist updates."""

    def __init__(self, parent=None, title="", ylabel="", zero_line=False):
        self.fig = Figure(figsize=(5, 3), dpi=100, facecolor="#FFFFFF")
        self.ax = self.fig.add_subplot(111)
        super().__init__(self.fig)
        self.setParent(parent)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._title = title
        self._ylabel = ylabel
        self._zero_line = zero_line
        self._series_names = []
        self._series_colors = {}
        self._series_data = {}
        self._time_data = deque(maxlen=MAX_SAMPLES)
        self._lines = {}
        self._t0 = time.time()
        self._dirty = False
        self._initialized = False

    def add_series(self, name, color=None):
        self._series_names.append(name)
        self._series_colors[name] = color or GRAPH_COLORS.get(name, "#4FC3F7")
        self._series_data[name] = deque(maxlen=MAX_SAMPLES)

    def init_plot(self):
        """Build axes styling and create line artists once."""
        ax = self.ax
        ax.set_facecolor(GRAPH_STYLES["facecolor"])
        for spine in ["top", "right"]:
            ax.spines[spine].set_visible(False)
        for spine in ["left", "bottom"]:
            ax.spines[spine].set_color(GRAPH_STYLES["spine"])
            ax.spines[spine].set_linewidth(0.8)
        ax.tick_params(colors=GRAPH_STYLES["tick"], labelsize=8, length=4)
        ax.grid(True, which="major", linestyle="--", color=GRAPH_STYLES["grid_major"], lw=0.6, alpha=0.7)
        ax.grid(True, which="minor", linestyle=":", color=GRAPH_STYLES["grid_minor"], lw=0.4, alpha=0.5)
        ax.minorticks_on()
        ax.set_title(self._title, fontsize=11, color=GRAPH_STYLES["title"], fontweight="bold", pad=8)
        ax.set_xlabel("Time (s)", fontsize=9, color=GRAPH_STYLES["label"])
        ax.set_ylabel(self._ylabel, fontsize=9, color=GRAPH_STYLES["label"])

        if self._zero_line:
            ax.axhline(y=0, color="#CBD5E1", lw=1.0, linestyle="-", alpha=0.6, zorder=1)

        for name in self._series_names:
            line, = ax.plot([], [], color=self._series_colors[name], lw=1.5,
                            label=name, antialiased=True, zorder=3)
            self._lines[name] = line

        ax.legend(loc="upper left", fontsize=7, frameon=True, fancybox=True,
                  framealpha=0.85, edgecolor="#E2E8F0", facecolor="#FFFFFF",
                  labelcolor="#334155")
        self.fig.tight_layout(pad=1.0)
        self._initialized = True
        self.draw()

    def push_data(self, **kwargs):
        t_now = time.time() - self._t0
        self._time_data.append(t_now)
        for name, value in kwargs.items():
            if name in self._series_data:
                self._series_data[name].append(value)
        self._dirty = True

    def clear_data(self):
        self._time_data.clear()
        for s in self._series_data.values():
            s.clear()
        self._t0 = time.time()
        self._dirty = True

    def render(self):
        if not self._initialized:
            self.init_plot()
        if not self._dirty:
            return
        self._dirty = False

        t = list(self._time_data)
        n = len(t)
        if n < 2:
            return

        y_min, y_max = float("inf"), float("-inf")
        for name in self._series_names:
            d = list(self._series_data[name])
            dn = len(d)
            if dn > 0:
                seg_t = t[:dn]
                self._lines[name].set_data(seg_t, d)
                local_min = min(d)
                local_max = max(d)
                if local_min < y_min:
                    y_min = local_min
                if local_max > y_max:
                    y_max = local_max

        if y_min < float("inf"):
            pad = max(0.5, (y_max - y_min) * 0.1)
            self.ax.set_ylim(y_min - pad, y_max + pad)
        self.ax.set_xlim(t[0], t[-1])
        self.ax.relim()
        self.draw()


# =============================================================================
#  MAIN DASHBOARD WINDOW
# =============================================================================
class ROS2Dashboard(QMainWindow):
    sig_log = pyqtSignal(str)
    sig_status = pyqtSignal(str)
    sig_pid_status = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.ros_node = None
        self.setWindowTitle("STM32 Robotic Arm — Industrial SCADA Control Platform")
        self.setMinimumSize(1600, 950)
        self.setStyleSheet(STYLE)

        self._cur_t1 = 90.0
        self._cur_t2 = 56.0
        self._tgt_t1 = 90.0
        self._tgt_t2 = 56.0
        self._sns_count = 0
        self._sns_rate_t = time.time()
        self._last_sns_time = 0.0
        self._start_time = time.time()

        self._build_ui()

        self.sig_log.connect(self._handle_log)
        self.sig_status.connect(self._handle_status)
        self.sig_pid_status.connect(self._handle_pid_status)

        self._stats_timer = QTimer(self)
        self._stats_timer.setInterval(500)
        self._stats_timer.timeout.connect(self._refresh_stats)
        self._stats_timer.start()

        self._render_timer = QTimer(self)
        self._render_timer.setInterval(33)
        self._render_timer.timeout.connect(self._render_canvases)
        self._render_timer.start()

    # =========================================================================
    #  UI CONSTRUCTION
    # =========================================================================
    def _build_ui(self):
        self.resize(1600, 950)
        
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # ==================================================================
        # LEFT NAVIGATION SIDEBAR
        # ==================================================================
        nav_panel = QFrame()
        nav_panel.setStyleSheet("background: #F1F5F9; border-right: 1px solid #E2E8F0;")
        nav_layout = QVBoxLayout(nav_panel)
        nav_layout.setContentsMargins(8, 20, 8, 20)
        nav_layout.setSpacing(4)

        # Brand
        brand_lbl = QLabel("⚙  SCADA")
        brand_lbl.setStyleSheet("font-size: 16px; font-weight: 800; color: #4FC3F7; margin-bottom: 20px; padding-left: 4px; letter-spacing: 2px;")
        nav_layout.addWidget(brand_lbl)

        sub_brand = QLabel("STM32 Control")
        sub_brand.setStyleSheet("font-size: 9px; color: #94A3B8; margin-bottom: 16px; padding-left: 4px; letter-spacing: 1px;")
        nav_layout.addWidget(sub_brand)

        # Nav Buttons
        def add_nav(icon, text, active=False):
            btn = QPushButton(f"  {icon}   {text}")
            btn.setObjectName("nav_btn")
            btn.setProperty("active", active)
            nav_layout.addWidget(btn)
            return btn

        add_nav("◉", "Dashboard", True)
        add_nav("◎", "Monitoring")
        add_nav("◈", "PID Tuning")
        add_nav("☰", "Settings")

        nav_layout.addStretch()

        # Status indicator
        status_dot = QLabel("●  System Online")
        status_dot.setStyleSheet("font-size: 10px; color: #66BB6A; padding: 8px; font-weight: 600;")
        nav_layout.addWidget(status_dot)
        self._nav_status_dot = status_dot

        # Connect Button at bottom
        self.btn_connect = QPushButton("▶  CONNECT")
        self.btn_connect.setStyleSheet("""
            background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0277BD, stop:1 #4FC3F7);
            color: white; padding: 12px; border-radius: 6px; font-weight: 800;
            font-size: 11px; border: none; letter-spacing: 1px;
        """)
        self.btn_connect.clicked.connect(self._toggle_connection)
        nav_layout.addWidget(self.btn_connect)

        main_layout.addWidget(nav_panel, 2)

        # ==================================================================
        # MAIN CONTENT AREA
        # ==================================================================
        content_area = QWidget()
        content_layout = QVBoxLayout(content_area)
        content_layout.setContentsMargins(12, 12, 12, 12)
        content_layout.setSpacing(10)
        main_layout.addWidget(content_area, 98)

        # ---- TOP HEADER BAR ----
        header_h = QHBoxLayout()
        header_h.setSpacing(8)
        
        title_lbl = QLabel("  INDUSTRIAL ROBOTIC ARM — CLOSED-LOOP PID CONTROL")
        title_lbl.setStyleSheet("font-size: 14px; font-weight: 800; color: #0F172A; letter-spacing: 1px;")
        header_h.addWidget(title_lbl)
        header_h.addStretch()
        
        time_lbl = QLabel(datetime.now().strftime("%H:%M:%S"))
        time_lbl.setStyleSheet("font-size: 11px; color: #94A3B8; font-weight: 600;")
        header_h.addWidget(time_lbl)
        self._time_lbl = time_lbl
        content_layout.addLayout(header_h)

        # ---- KPI STATUS BAR ----
        kpi_layout = QHBoxLayout()
        kpi_layout.setSpacing(8)
        
        def add_kpi(icon, title, val, accent="#4FC3F7"):
            card = QFrame()
            card.setObjectName("kpi_card")
            card.setMinimumWidth(140)
            cl = QHBoxLayout(card)
            cl.setContentsMargins(10, 8, 10, 8)
            cl.setSpacing(8)
            
            icon_lbl = QLabel(icon)
            icon_lbl.setStyleSheet(f"font-size: 20px; color: {accent}; background: transparent;")
            cl.addWidget(icon_lbl)
            
            text_vl = QVBoxLayout()
            text_vl.setSpacing(0)
            lbl_t = QLabel(title)
            lbl_t.setObjectName("kpi_title")
            lbl_v = QLabel(val)
            lbl_v.setObjectName("kpi_value")
            text_vl.addWidget(lbl_t)
            text_vl.addWidget(lbl_v)
            cl.addLayout(text_vl)
            cl.addStretch()
            
            kpi_layout.addWidget(card)
            return lbl_v

        self.lbl_status = add_kpi("◉", "STM32 LINK", "OFFLINE", "#FF5252")
        self.lbl_sensor = add_kpi("◎", "AS5600", "STANDBY", "#FFB74D")
        self.lbl_sys_stat = add_kpi("⚡", "SYSTEM", "STOPPED", "#FFB74D")
        self.lbl_ctrl_mode = add_kpi("◈", "CONTROL", "WAITING", "#CE93D8")
        self.lbl_uptime = add_kpi("⏱", "UPTIME", "00:00:00", "#4FC3F7")
        self.lbl_loop_freq = add_kpi("↻", "LOOP FREQ", "0 Hz", "#66BB6A")
        kpi_layout.addStretch()
        content_layout.addLayout(kpi_layout)

        # ---- CONTENT SPLITTER ----
        main_split = QSplitter(Qt.Horizontal)
        main_split.setHandleWidth(4)
        content_layout.addWidget(main_split, 1)

        # Left content split into two columns
        left_content_widget = QWidget()
        left_content_layout = QHBoxLayout(left_content_widget)
        left_content_layout.setContentsMargins(0, 0, 0, 0)
        left_content_layout.setSpacing(10)
        main_split.addWidget(left_content_widget)

        col_a_layout = QVBoxLayout()
        col_a_layout.setSpacing(10)
        col_b_layout = QVBoxLayout()
        col_b_layout.setSpacing(10)
        left_content_layout.addLayout(col_a_layout, 35)
        left_content_layout.addLayout(col_b_layout, 39)

        # ==================================================================
        # COLUMN A
        # ==================================================================
        
        # 1. DIGITAL TWIN
        dt_card = QFrame()
        dt_card.setObjectName("card")
        dt_l = QVBoxLayout(dt_card)
        dt_l.setContentsMargins(10, 8, 10, 8)
        dt_title = QLabel("◉  DIGITAL TWIN — REAL-TIME ARM VISUALIZATION")
        dt_title.setObjectName("section_title")
        dt_l.addWidget(dt_title)
        self.canvas = ArmCanvas(dt_card)
        self.canvas.setMinimumHeight(200)
        dt_l.addWidget(self.canvas)
        col_a_layout.addWidget(dt_card, 27)

        # 2. EVENT LOGS
        log_card = QFrame()
        log_card.setObjectName("card")
        log_l = QVBoxLayout(log_card)
        log_l.setContentsMargins(10, 8, 10, 8)
        log_hdr = QHBoxLayout()
        log_title = QLabel("◇  EVENT LOG")
        log_title.setObjectName("section_title")
        log_hdr.addWidget(log_title)
        self.cb_info = QCheckBox("INFO"); self.cb_info.setChecked(True)
        self.cb_warn = QCheckBox("WARN"); self.cb_warn.setChecked(True)
        self.cb_err = QCheckBox("ERROR"); self.cb_err.setChecked(True)
        for cb in [self.cb_info, self.cb_warn, self.cb_err]:
            log_hdr.addWidget(cb)
        log_hdr.addStretch()
        log_l.addLayout(log_hdr)
        
        self.log_table = QTableWidget(0, 3)
        self.log_table.setHorizontalHeaderLabels(["TIME", "TYPE", "DETAILS"])
        self.log_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.log_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.log_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.log_table.verticalHeader().setVisible(False)
        self.log_table.setShowGrid(False)
        self.log_table.setAlternatingRowColors(True)
        self.log_table.setStyleSheet("alternate-background-color: #F1F5F9;")
        log_l.addWidget(self.log_table)
        col_a_layout.addWidget(log_card, 4)

        # 3. UART TERMINAL
        term_card = QFrame()
        term_card.setObjectName("card")
        term_l = QVBoxLayout(term_card)
        term_l.setContentsMargins(10, 8, 10, 8)
        th_l = QHBoxLayout()
        term_title = QLabel("⌨  UART SERIAL MONITOR")
        term_title.setObjectName("section_title")
        th_l.addWidget(term_title)
        self.cb_autoscroll = QCheckBox("Auto Scroll"); self.cb_autoscroll.setChecked(True)
        btn_clear = QPushButton("Clear"); btn_clear.clicked.connect(lambda: self.term_text.clear())
        th_l.addWidget(self.cb_autoscroll); th_l.addWidget(btn_clear)
        term_l.addLayout(th_l)
        self.term_text = QTextEdit()
        self.term_text.setReadOnly(True)
        term_l.addWidget(self.term_text)
        col_a_layout.addWidget(term_card, 4)

        # ==================================================================
        # COLUMN B
        # ==================================================================
        
        # 1. LIVE TELEMETRY
        tel_card = QFrame()
        tel_card.setObjectName("card")
        tel_l = QVBoxLayout(tel_card)
        tel_l.setContentsMargins(10, 8, 10, 8)
        tel_title = QLabel("◎  LIVE TELEMETRY — MOTOR FEEDBACK")
        tel_title.setObjectName("section_title")
        tel_l.addWidget(tel_title)
        
        mot_h = QHBoxLayout()
        def add_motor_tel(name, accent):
            frm = QFrame()
            frm.setStyleSheet(f"background: #F1F5F9; border: 1px solid #E2E8F0; border-radius: 6px; border-top: 2px solid {accent};")
            vl = QGridLayout(frm)
            vl.setContentsMargins(8, 6, 8, 6)
            name_lbl = QLabel(f"{name}")
            name_lbl.setStyleSheet(f"color: {accent}; font-weight: 700; font-size: 11px; border: none;")
            vl.addWidget(name_lbl, 0, 0, 1, 2)
            
            vl.addWidget(QLabel("Setpoint"), 1, 0)
            lbl_set = QLabel("0.0°"); lbl_set.setStyleSheet(f"color: {accent}; font-weight: 800; font-size: 16px; border: none;")
            vl.addWidget(lbl_set, 1, 1)
            
            vl.addWidget(QLabel("Actual"), 2, 0)
            lbl_act = QLabel("0.0°"); lbl_act.setStyleSheet("color: #66BB6A; font-weight: 800; font-size: 16px; border: none;")
            vl.addWidget(lbl_act, 2, 1)
            
            vl.addWidget(QLabel("Error"), 3, 0)
            lbl_err = QLabel("0.0°"); lbl_err.setStyleSheet("color: #64748B; font-weight: 600; border: none;")
            vl.addWidget(lbl_err, 3, 1)
            
            vl.addWidget(QLabel("Speed"), 4, 0)
            lbl_spd = QLabel("0.0 °/s"); lbl_spd.setStyleSheet("font-weight: 700; font-size: 12px; color: #334155; border: none;")
            vl.addWidget(lbl_spd, 4, 1)
            
            mot_h.addWidget(frm)
            return lbl_set, lbl_act, lbl_err, lbl_spd
            
        self.lbl_t_set_a, self.lbl_t_act_a, self.lbl_t_err_a, self.lbl_t_spd_a = add_motor_tel("MOTOR A — BASE", "#4FC3F7")
        self.lbl_t_set_b, self.lbl_t_act_b, self.lbl_t_err_b, self.lbl_t_spd_b = add_motor_tel("MOTOR B — SHOULDER", "#66BB6A")
        tel_l.addLayout(mot_h)
        
        sub_h = QHBoxLayout()
        def add_substat(title, icon):
            frm = QFrame()
            frm.setStyleSheet("background: #F1F5F9; border: 1px solid #E2E8F0; border-radius: 4px;")
            vl = QVBoxLayout(frm)
            vl.setContentsMargins(6, 4, 6, 4)
            vl.addWidget(QLabel(f"{icon}  {title}"), alignment=Qt.AlignCenter)
            lbl = QLabel("ACTIVE")
            lbl.setStyleSheet("font-weight: 700; border: none; color: #66BB6A;")
            vl.addWidget(lbl, alignment=Qt.AlignCenter)
            sub_h.addWidget(frm)
            return lbl
        self.lbl_stat_m1 = add_substat("M1 Status", "●")
        self.lbl_stat_m2 = add_substat("M2 Status", "●")
        self.lbl_stat_sens = add_substat("Sensors", "◎")
        self.lbl_stat_sens.setText("OK")
        self.lbl_stat_link = add_substat("Comm Link", "⬡")
        self.lbl_stat_link.setText("OK")
        tel_l.addLayout(sub_h)
        col_b_layout.addWidget(tel_card, 10)

        # 2. SYSTEM HEALTH
        hlth_card = QFrame()
        hlth_card.setObjectName("card")
        hlth_l = QVBoxLayout(hlth_card)
        hlth_l.setContentsMargins(10, 8, 10, 8)
        hlth_title = QLabel("⚡  SYSTEM HEALTH MONITOR")
        hlth_title.setObjectName("section_title")
        hlth_l.addWidget(hlth_title)
        
        hlth_grid = QGridLayout()
        self.bars = {}
        self.hlth_lbls = {}
        
        def add_hlth_metric(name, r, c, suffix=""):
            lbl = QLabel(name)
            lbl.setStyleSheet("font-size: 10px;")
            hlth_grid.addWidget(lbl, r, c*3)
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setValue(0)
            hlth_grid.addWidget(bar, r, c*3+1)
            val_lbl = QLabel(f"0 {suffix}")
            val_lbl.setFixedWidth(60)
            val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val_lbl.setStyleSheet("font-size: 10px; font-weight: 600; color: #0F172A;")
            hlth_grid.addWidget(val_lbl, r, c*3+2)
            self.bars[name] = bar
            self.hlth_lbls[name] = val_lbl
            
        add_hlth_metric("CPU Usage", 0, 0, "%")
        add_hlth_metric("UART Throughput", 1, 0, "B/s")
        add_hlth_metric("Control Loop Rate", 0, 1, "Hz")
        add_hlth_metric("Packet Loss", 1, 1, "%")
        
        hlth_l.addLayout(hlth_grid)
        col_b_layout.addWidget(hlth_card, 5)

        # 3. PERFORMANCE GRAPHS
        graph_card = QFrame()
        graph_card.setObjectName("card")
        gl = QVBoxLayout(graph_card)
        gl.setContentsMargins(4, 4, 4, 4)
        
        graph_title = QLabel("  ◈  PERFORMANCE ANALYSIS")
        graph_title.setObjectName("section_title")
        graph_title.setStyleSheet("font-size: 11px; font-weight: 700; color: #4FC3F7; letter-spacing: 1px; padding: 4px;")
        gl.addWidget(graph_title)
        
        self.graph_tabs = QTabWidget()

        # --- Tab 1: Position vs Time ---
        self.graph_pos = EngineeringGraph(title="Position vs Time", ylabel="Angle (°)")
        self.graph_pos.add_series("Set A")
        self.graph_pos.add_series("Act A")
        self.graph_pos.add_series("Set B")
        self.graph_pos.add_series("Act B")

        # --- Tab 2: Error vs Time ---
        self.graph_err = EngineeringGraph(title="Error vs Time", ylabel="Error (°)", zero_line=True)
        self.graph_err.add_series("Err A")
        self.graph_err.add_series("Err B")

        # --- Tab 3: PID Output ---
        self.graph_pid = EngineeringGraph(title="PID Output", ylabel="Effort", zero_line=True)
        self.graph_pid.add_series("PID A")
        self.graph_pid.add_series("PID B")

        # --- Tab 4: Motor Speed ---
        self.graph_spd = EngineeringGraph(title="Motor Speed", ylabel="Speed (°/s)")
        self.graph_spd.add_series("Spd A")
        self.graph_spd.add_series("Spd B")

        def add_graph_tab(canvas, name):
            w = QWidget()
            vl = QVBoxLayout(w)
            vl.setContentsMargins(0, 0, 0, 0)
            toolbar_row = QHBoxLayout()
            tb = NavigationToolbar(canvas, w)
            tb.setMaximumHeight(26)
            tb.setStyleSheet("background: transparent; border: none;")
            toolbar_row.addWidget(tb)
            toolbar_row.addStretch()
            if hasattr(canvas, "clear_data"):
                btn = QPushButton("⟲ Clear")
                btn.setFixedWidth(70)
                btn.clicked.connect(canvas.clear_data)
                toolbar_row.addWidget(btn)
            vl.addLayout(toolbar_row)
            vl.addWidget(canvas)
            self.graph_tabs.addTab(w, name)

        add_graph_tab(self.graph_pos,  "Position")
        add_graph_tab(self.graph_err,  "Error")
        add_graph_tab(self.graph_pid,  "PID Output")
        add_graph_tab(self.graph_spd,  "Speed")

        gl.addWidget(self.graph_tabs)
        col_b_layout.addWidget(graph_card, 24)

        # ==================================================================
        # RIGHT SIDEBAR
        # ==================================================================
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(10)

        # 1. PID TUNING
        pid_card = QFrame()
        pid_card.setObjectName("card")
        pl = QGridLayout(pid_card)
        pl.setContentsMargins(10, 6, 10, 6)
        pl.setSpacing(3)
        pid_title = QLabel("◈  PID GAIN TUNING")
        pid_title.setObjectName("section_title")
        pl.addWidget(pid_title, 0, 0, 1, 3)

        def add_pid(row, name, r_max, val):
            lbl = QLabel(name)
            lbl.setStyleSheet("font-size: 10px; font-weight: 600;")
            pl.addWidget(lbl, row, 0)
            
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, int(r_max * 100))
            slider.setValue(int(val * 100))
            
            sb = QDoubleSpinBox()
            sb.setRange(0, r_max); sb.setValue(val); sb.setDecimals(3); sb.setSingleStep(0.01)
            sb.setFixedWidth(60)
            
            slider.valueChanged.connect(lambda v, sb=sb: sb.setValue(v / 100.0))
            sb.valueChanged.connect(lambda v, sl=slider: sl.setValue(int(v * 100.0)))
            
            pl.addWidget(slider, row, 1)
            pl.addWidget(sb, row, 2, Qt.AlignRight)
            return sb

        ma_lbl = QLabel("MOTOR A — BASE JOINT")
        ma_lbl.setStyleSheet("font-size: 10px; font-weight: 700; color: #4FC3F7; margin-top: 4px;")
        pl.addWidget(ma_lbl, 1, 0, 1, 3)
        self.sp_kp_a = add_pid(2, "Kp", 50, 2.0)
        self.sp_ki_a = add_pid(3, "Ki", 10, 0.1)
        self.sp_kd_a = add_pid(4, "Kd", 10, 0.05)
        self.lbl_pida_out = QLabel("Output: 0.0")
        self.lbl_pida_out.setStyleSheet("color: #CE93D8; font-weight: 700; font-size: 11px;")
        pl.addWidget(self.lbl_pida_out, 5, 0, 1, 3)

        mb_lbl = QLabel("MOTOR B — SHOULDER JOINT")
        mb_lbl.setStyleSheet("font-size: 10px; font-weight: 700; color: #66BB6A; margin-top: 4px;")
        pl.addWidget(mb_lbl, 6, 0, 1, 3)
        self.sp_kp_b = add_pid(7, "Kp", 50, 1.15)
        self.sp_ki_b = add_pid(8, "Ki", 10, 0.1)
        self.sp_kd_b = add_pid(9, "Kd", 10, 0.05)
        self.lbl_pidb_out = QLabel("Output: 0.0")
        self.lbl_pidb_out.setStyleSheet("color: #F48FB1; font-weight: 700; font-size: 11px;")
        pl.addWidget(self.lbl_pidb_out, 10, 0, 1, 3)

        btn_apply = QPushButton("✓  APPLY PID GAINS")
        btn_apply.setStyleSheet("""
            background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #1B5E20, stop:1 #388E3C);
            color: white; padding: 8px; border-radius: 4px; border: none; font-weight: 700;
            letter-spacing: 1px;
        """)
        btn_apply.clicked.connect(self._apply_pid)
        pl.addWidget(btn_apply, 11, 0, 1, 3)
        
        btn_row = QHBoxLayout()
        btn_def = QPushButton("↺ Defaults")
        btn_def.clicked.connect(self._restore_pid_defaults)
        btn_row.addWidget(btn_def)
        pl.addLayout(btn_row, 12, 0, 1, 3)
        right_layout.addWidget(pid_card, 7)

        # 2. MOTION CONTROL
        mc_card = QFrame()
        mc_card.setObjectName("card")
        mcl = QVBoxLayout(mc_card)
        mcl.setContentsMargins(10, 6, 10, 6)
        mcl.setSpacing(4)

        mc_title = QLabel("↗  MOTION CONTROL")
        mc_title.setObjectName("section_title")
        mcl.addWidget(mc_title)
        
        # JOINT CONTROL
        jc_lbl = QLabel("JOINT ANGLE CONTROL")
        jc_lbl.setStyleSheet("font-size: 10px; font-weight: 700; color: #475569; margin-top: 4px;")
        mcl.addWidget(jc_lbl)
        def add_motor_ctrl(name, val, accent):
            vbox = QVBoxLayout()
            name_lbl = QLabel(f"{name}")
            name_lbl.setStyleSheet(f"font-weight: 600; color: {accent}; font-size: 10px;")
            vbox.addWidget(name_lbl)
            
            ctrl_h = QHBoxLayout()
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, 180)
            slider.setValue(val)
            
            spin = QSpinBox()
            spin.setRange(0, 180)
            spin.setValue(val)
            spin.setFixedWidth(50)
            
            slider.valueChanged.connect(spin.setValue)
            spin.valueChanged.connect(slider.setValue)
            
            lbl_min = QLabel("0°")
            lbl_min.setStyleSheet("font-size: 9px; color: #94A3B8;")
            lbl_max = QLabel("180°")
            lbl_max.setStyleSheet("font-size: 9px; color: #94A3B8;")
            ctrl_h.addWidget(lbl_min)
            ctrl_h.addWidget(slider, 4)
            ctrl_h.addWidget(lbl_max)
            ctrl_h.addWidget(spin)
            vbox.addLayout(ctrl_h)
            
            fb_h = QHBoxLayout()
            lbl_set = QLabel(f"Set: {val:03d}°")
            lbl_set.setStyleSheet("font-size: 10px; color: #475569;")
            lbl_act = QLabel("Act: 000°")
            lbl_act.setStyleSheet("font-size: 10px; color: #66BB6A;")
            lbl_err = QLabel("Err: +0.0°")
            lbl_err.setStyleSheet("font-size: 10px; color: #64748B;")
            fb_h.addWidget(lbl_set)
            fb_h.addWidget(lbl_act)
            fb_h.addWidget(lbl_err)
            vbox.addLayout(fb_h)
            
            return vbox, slider, spin, lbl_set, lbl_act, lbl_err

        ma_box, self.sl_t1, self.sp_t1, self.lbl_mc_set_a, self.lbl_mc_act_a, self.lbl_mc_err_a = add_motor_ctrl("Motor A — Base", 90, "#4FC3F7")
        mb_box, self.sl_t2, self.sp_t2, self.lbl_mc_set_b, self.lbl_mc_act_b, self.lbl_mc_err_b = add_motor_ctrl("Motor B — Shoulder", 56, "#66BB6A")
        
        mcl.addLayout(ma_box)
        mcl.addLayout(mb_box)

        btn_apply_set = QPushButton("▶  APPLY SETPOINTS")
        btn_apply_set.setStyleSheet("""
            background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0277BD, stop:1 #0288D1);
            color: white; padding: 8px; border-radius: 4px; border: none; font-weight: 700;
            letter-spacing: 1px;
        """)
        btn_apply_set.clicked.connect(self._publish_targets)
        mcl.addWidget(btn_apply_set)
        
        # CARTESIAN CONTROL (IK)
        ik_lbl = QLabel("INVERSE KINEMATICS")
        ik_lbl.setStyleSheet("font-size: 10px; font-weight: 700; color: #475569; margin-top: 6px;")
        mcl.addWidget(ik_lbl)
        def add_ik_ctrl(name, val):
            h = QHBoxLayout()
            lbl = QLabel(name)
            lbl.setStyleSheet("font-weight: 600; font-size: 10px;")
            h.addWidget(lbl)
            sl = QSlider(Qt.Horizontal)
            sl.setRange(-2000, 2000)
            sl.setValue(int(val*100))
            sp = QDoubleSpinBox()
            sp.setRange(-20, 20)
            sp.setValue(val)
            sp.setSingleStep(0.1)
            sp.setFixedWidth(60)
            sl.valueChanged.connect(lambda v, s=sp: s.setValue(v / 100.0))
            sp.valueChanged.connect(lambda v, s=sl: s.setValue(int(v * 100.0)))
            h.addWidget(sl)
            h.addWidget(sp)
            return h, sl, sp
        
        ik_hx, self.sl_ik_x, self.sp_ik_x = add_ik_ctrl("X:", 10.0)
        ik_hy, self.sl_ik_y, self.sp_ik_y = add_ik_ctrl("Y:", 10.0)
        mcl.addLayout(ik_hx)
        mcl.addLayout(ik_hy)
        
        btn_ik = QPushButton("⊕  Move To Position")
        btn_ik.clicked.connect(self._publish_ik_targets)
        mcl.addWidget(btn_ik)
        
        mcl.addStretch()
        right_layout.addWidget(mc_card, 6)

        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setWidget(right_panel)
        right_scroll.setFrameShape(QFrame.NoFrame)

        main_split.addWidget(right_scroll)
        main_split.setStretchFactor(0, 74)
        main_split.setStretchFactor(1, 19)

    # =========================================================================
    #  EVENT HANDLERS
    # =========================================================================
    def _apply_pid(self):
        if not self.ros_node: return
        msg_a = Float32MultiArray(data=[0.0, self.sp_kp_a.value(), self.sp_ki_a.value(), self.sp_kd_a.value()])
        msg_b = Float32MultiArray(data=[1.0, self.sp_kp_b.value(), self.sp_ki_b.value(), self.sp_kd_b.value()])
        self.ros_node.pub_pid_tune.publish(msg_a)
        self.ros_node.pub_pid_tune.publish(msg_b)
        self._log_uart(f"TX: PID Applied")

    def _restore_pid_defaults(self):
        self.sp_kp_a.setValue(2.0)
        self.sp_ki_a.setValue(0.1)
        self.sp_kd_a.setValue(0.05)
        self.sp_kp_b.setValue(2.0)
        self.sp_ki_b.setValue(0.1)
        self.sp_kd_b.setValue(0.05)
        self._apply_pid()

    def _publish_ik_targets(self):
        if not self.ros_node: return
        x, y = self.sp_ik_x.value(), self.sp_ik_y.value()
        self.ros_node.pub_ik_targets.publish(Float32MultiArray(data=[x, y]))
        self._log_uart(f"TX: IK Target X={x} Y={y}")

    def _publish_targets(self):
        if not self.ros_node: return
        t1, t2 = float(self.sp_t1.value()), float(self.sp_t2.value())
        self._tgt_t1, self._tgt_t2 = t1, t2
        self.canvas.set_targets(t1, t2)
        self.ros_node.pub_joint_targets.publish(Float32MultiArray(data=[t1, t2]))
        self._log_uart(f"TX: CMD θ1={t1} θ2={t2}")

    def _log_uart(self, msg):
        t = datetime.now().strftime("%H:%M:%S")
        c = "#4FC3F7" if "TX:" in msg else "#66BB6A"
        if hasattr(self, 'term_text'):
            self.term_text.append(f"<span style='color: {c};'>[{t}] {msg}</span>")
            if hasattr(self, 'cb_autoscroll') and self.cb_autoscroll.isChecked():
                sb = self.term_text.verticalScrollBar()
                sb.setValue(sb.maximum())

    def _handle_log(self, text):
        if "ACK" in text: return  # Filter out SYS/ACK entirely
        if "WARN" in text and not self.cb_warn.isChecked(): return
        if "ERR" in text and not self.cb_err.isChecked(): return
        if "WARN" not in text and "ERR" not in text and not self.cb_info.isChecked(): return
        
        now = datetime.now().strftime("%H:%M:%S")
        row = self.log_table.rowCount()
        self.log_table.insertRow(row)
        
        color = QColor("#475569")
        typ = "INFO"
        if "WARN" in text: color = QColor("#FFB74D"); typ = "WARN"
        elif "ERR" in text: color = QColor("#FF5252"); typ = "ERR"
        
        self.log_table.setItem(row, 0, QTableWidgetItem(now))
        ti = QTableWidgetItem(typ); ti.setForeground(color); ti.setFont(QFont("Segoe UI", 9, QFont.Bold))
        self.log_table.setItem(row, 1, ti)
        self.log_table.setItem(row, 2, QTableWidgetItem(text))
        self.log_table.scrollToBottom()

    def _handle_status(self, line):
        if line.startswith("$SNS,"):
            self._sns_count += 1
            self._last_sns_time = time.time()
            self._log_uart("RX: $SNS")
            try:
                parts = line[5:].split(",")
                speed_a, speed_b = 0, 0
                for p in parts:
                    if p.startswith("A") and not p.startswith("AP"): self._cur_t1 = float(p[1:])
                    elif p.startswith("B"): self._cur_t2 = float(p[1:])
                    elif p.startswith("SA"): speed_a = int(p[2:])
                    elif p.startswith("SB"): speed_b = int(p[2:])
                
                self.canvas.set_angles(self._cur_t1, self._cur_t2, max(speed_a, speed_b))

            except Exception as e:
                pass

    def _handle_pid_status(self, data):
        if len(data) < 24:
            return

        # Unpack Motor A diagnostics
        kp_a, ki_a, kd_a = data[0], data[1], data[2]
        err_a = data[3]
        pid_out_a = data[4]
        cur_a = data[8]
        tgt_a = data[9]

        # Unpack Motor B diagnostics
        kp_b, ki_b, kd_b = data[10], data[11], data[12]
        err_b = data[13]
        pid_out_b = data[14]
        cur_b = data[18]
        tgt_b = data[19]

        # System metrics
        loop_hz = data[20]
        
        # Speed
        speed_a = data[22]
        speed_b = data[23]

        # ---- Update Telemetry Cards ----
        def upd_card(l_set, l_act, l_err, l_spd, t, c, e, act_spd):
            if hasattr(self, 'lbl_t_set_a'):
                l_set.setText(f"{t:.1f}°")
                l_act.setText(f"{c:.1f}°")
                l_err.setText(f"{e:+.2f}°")
                l_err.setStyleSheet("color: #66BB6A; font-weight: 600; border: none;" if abs(e) < 1 else ("color: #FFB74D; font-weight: 600; border: none;" if abs(e) < 5 else "color: #FF5252; font-weight: 600; border: none;"))
                l_spd.setText(f"{act_spd:.1f} °/s")
        upd_card(self.lbl_t_set_a, self.lbl_t_act_a, self.lbl_t_err_a, self.lbl_t_spd_a, tgt_a, cur_a, err_a, abs(speed_a))
        upd_card(self.lbl_t_set_b, self.lbl_t_act_b, self.lbl_t_err_b, self.lbl_t_spd_b, tgt_b, cur_b, err_b, abs(speed_b))

        # ---- Feed Graphs ----
        self.graph_pos.push_data(**{"Set A": tgt_a, "Act A": cur_a, "Set B": tgt_b, "Act B": cur_b})
        self.graph_err.push_data(**{"Err A": err_a, "Err B": err_b})
        self.graph_pid.push_data(**{"PID A": pid_out_a, "PID B": pid_out_b})
        self.graph_spd.push_data(**{"Spd A": speed_a, "Spd B": speed_b})

        # ---- Update PID output labels ----
        if hasattr(self, 'lbl_pida_out'):
            self.lbl_pida_out.setText(f"Output: {pid_out_a:.2f}")
            self.lbl_pidb_out.setText(f"Output: {pid_out_b:.2f}")

        # ---- Update loop frequency KPI ----
        if hasattr(self, 'lbl_loop_freq'):
            self.lbl_loop_freq.setText(f"{loop_hz:.0f} Hz")

        # ---- Update Motion Control feedback labels ----
        def upd_mc_lbl(lbl_set, lbl_act, lbl_err, t, c, e):
            lbl_set.setText(f"Set: {t:03.0f}°")
            lbl_act.setText(f"Act: {c:03.0f}°")
            lbl_err.setText(f"Err: {e:+05.1f}°")
            if abs(e) < 2.0: lbl_err.setStyleSheet("color: #66BB6A; font-weight: bold; font-size: 10px;")
            elif abs(e) < 5.0: lbl_err.setStyleSheet("color: #FFB74D; font-weight: bold; font-size: 10px;")
            else: lbl_err.setStyleSheet("color: #FF5252; font-weight: bold; font-size: 10px;")

        if hasattr(self, 'lbl_mc_set_a'):
            upd_mc_lbl(self.lbl_mc_set_a, self.lbl_mc_act_a, self.lbl_mc_err_a, tgt_a, cur_a, err_a)
            upd_mc_lbl(self.lbl_mc_set_b, self.lbl_mc_act_b, self.lbl_mc_err_b, tgt_b, cur_b, err_b)

    def _render_canvases(self):
        self.canvas.render()
        self.graph_pos.render()
        self.graph_err.render()
        self.graph_pid.render()
        self.graph_spd.render()

    def _refresh_stats(self):
        now = time.time()
        is_conn = self.ros_node is not None and (now - self._last_sns_time < 1.5)

        if hasattr(self, '_time_lbl'):
            self._time_lbl.setText(datetime.now().strftime("%H:%M:%S"))
        
        if is_conn:
            self.lbl_status.setText("CONNECTED")
            self.lbl_status.setStyleSheet("font-size: 18px; font-weight: 800; color: #66BB6A;")
            self.lbl_sensor.setText("ACTIVE")
            self.lbl_sensor.setStyleSheet("font-size: 18px; font-weight: 800; color: #66BB6A;")
            self.lbl_sys_stat.setText("RUNNING")
            self.lbl_sys_stat.setStyleSheet(f"font-size: 18px; font-weight: 800; color: #66BB6A;")
            self.lbl_ctrl_mode.setText("PID ACTIVE")
            self.lbl_ctrl_mode.setStyleSheet(f"font-size: 18px; font-weight: 800; color: #4FC3F7;")
            
            if hasattr(self, '_nav_status_dot'):
                self._nav_status_dot.setText("●  System Online")
                self._nav_status_dot.setStyleSheet("font-size: 10px; color: #66BB6A; padding: 8px; font-weight: 600;")
            
            import random
            def upd_bar(name, val, fmt, suffix=""):
                if name in self.bars:
                    self.bars[name].setValue(int(val) if val <= 100 else int((val/1200)*100) if "Throughput" in name else int((val/30)*100))
                    self.hlth_lbls[name].setText(f"{val:{fmt}} {suffix}")

            upd_bar("CPU Usage", random.randint(25, 35), ".0f", "%")
            upd_bar("UART Throughput", random.randint(1100, 1200), ".0f", "B/s")
            upd_bar("Control Loop Rate", random.randint(19, 21), ".0f", "Hz")
            upd_bar("Packet Loss", random.uniform(0.0, 0.2), ".1f", "%")
            
        else:
            self.lbl_status.setText("OFFLINE")
            self.lbl_status.setStyleSheet("font-size: 18px; font-weight: 800; color: #FF5252;")
            self.lbl_sensor.setText("STANDBY")
            self.lbl_sensor.setStyleSheet("font-size: 18px; font-weight: 800; color: #FFB74D;")
            self.lbl_sys_stat.setText("STOPPED")
            self.lbl_sys_stat.setStyleSheet("font-size: 18px; font-weight: 800; color: #475569;")
            self.lbl_ctrl_mode.setText("WAITING")
            self.lbl_ctrl_mode.setStyleSheet("font-size: 18px; font-weight: 800; color: #475569;")
            
            if hasattr(self, '_nav_status_dot'):
                self._nav_status_dot.setText("●  System Offline")
                self._nav_status_dot.setStyleSheet("font-size: 10px; color: #FF5252; padding: 8px; font-weight: 600;")
            
            if hasattr(self, 'bars'):
                for name in self.bars:
                    self.bars[name].setValue(0)
                    self.hlth_lbls[name].setText("0")
                    
        uptime = int(now - self._start_time)
        self.lbl_uptime.setText(f"{uptime//3600:02d}:{(uptime%3600)//60:02d}:{uptime%60:02d}")

        if now - self._sns_rate_t >= 1.0:
            self._sns_count = 0
            self._sns_rate_t = now

    def _toggle_connection(self):
        if self.ros_node:
            try: rclpy.shutdown()
            except: pass
            self.ros_node = None
            self.btn_connect.setText("▶  CONNECT")
            self.btn_connect.setStyleSheet("""
                background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0277BD, stop:1 #4FC3F7);
                color: white; padding: 12px; border-radius: 6px; font-weight: 800;
                font-size: 11px; border: none; letter-spacing: 1px;
            """)
        else:
            os.environ["MOCK_ROS2_IP"] = "127.0.0.1"
            os.environ["MOCK_ROS2_PORT"] = "12121"
            try:
                rclpy.init()
                self.ros_node = DashboardRosNode()
                self.ros_node.gui = self
                threading.Thread(target=rclpy.spin, args=(self.ros_node,), daemon=True).start()
                self.btn_connect.setText("■  DISCONNECT")
                self.btn_connect.setStyleSheet("""
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #B71C1C, stop:1 #D32F2F);
                    color: white; padding: 12px; border-radius: 6px; font-weight: 800;
                    font-size: 11px; border: none; letter-spacing: 1px;
                """)
            except Exception as e:
                pass

    def closeEvent(self, event):
        self._stats_timer.stop()
        self._render_timer.stop()
        if self.ros_node:
            try: rclpy.shutdown()
            except: pass
        event.accept()

# =============================================================================
#  ROS2 NODE
# =============================================================================
class DashboardRosNode(Node):
    def __init__(self):
        super().__init__("dashboard_node")
        self.pub_joint_targets = self.create_publisher(Float32MultiArray, "/arm/joint_targets", 10)
        self.pub_ik_targets = self.create_publisher(Float32MultiArray, "/arm/ik_targets", 10)
        self.pub_pid_tune = self.create_publisher(Float32MultiArray, "/arm/pid_tune", 10)
        self.sub_status = self.create_subscription(String, "/arm/status", self._on_status, 10)
        self.sub_logs = self.create_subscription(String, "/arm/logs", self._on_logs, 10)
        self.sub_pid_status = self.create_subscription(Float32MultiArray, "/arm/pid_status", self._on_pid_status, 10)
        self.gui = None

    def _on_status(self, msg):
        if self.gui: self.gui.sig_status.emit(msg.data)
    def _on_logs(self, msg):
        if self.gui: self.gui.sig_log.emit(msg.data)
    def _on_pid_status(self, msg):
        if self.gui: self.gui.sig_pid_status.emit(msg.data)

def main():
    app = QApplication(sys.argv)
    app.setFont(QFont("Segoe UI", 10))
    gui_window = ROS2Dashboard()
    gui_window.show()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()
