"""Drona Aviation brand theme, vector Infinity logo, and page-transition overlay."""

from __future__ import annotations

import math
from typing import Optional

import tempfile
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import (
    QColor,
    QFont,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
)
from PyQt5.QtWidgets import QWidget

# Drona Aviation palette: flat neutral graphite with one blue accent.
DRONA_BLUE = "#3B7DD8"
DRONA_BLUE_LIGHT = "#9DBDE8"
DRONA_BLUE_DARK = "#2E64B0"
DRONA_CHARCOAL = "#1B1F23"   # panels
DRONA_BG_DEEP = "#14171A"    # window
DRONA_SURFACE = "#22272C"    # controls
DRONA_BORDER = "#2F363D"
DRONA_TEXT = "#E6E9EC"
DRONA_MUTED = "#8B949E"

# Semantic status colours (muted, shared by every widget).
STATUS_OK = "#5FB37C"
STATUS_WARN = "#D9A441"
STATUS_BAD = "#D9605A"
STATUS_INFO = "#6FA8DC"
BTN_GO = ("#2F6B45", "#3E8A5A")      # (background, border)
BTN_TEAL = ("#2B6A68", "#3A8A87")
BTN_WARN = ("#8A5A1C", "#A8741F")
BTN_DANGER = ("#8E3430", "#B04842")

DRONA_STYLESHEET = f"""
QMainWindow, QWidget {{
    background-color: {DRONA_BG_DEEP};
    color: {DRONA_TEXT};
    font-family: "Inter", "Noto Sans", "Ubuntu", "Segoe UI", sans-serif;
    font-size: 13px;
}}
QTabWidget::pane {{
    border: 1px solid {DRONA_BORDER};
    border-radius: 3px;
    background: {DRONA_BG_DEEP};
    top: -1px;
}}
QTabBar::tab {{
    background: transparent;
    color: {DRONA_MUTED};
    padding: 8px 18px;
    margin-right: 2px;
    border: none;
    border-bottom: 2px solid transparent;
}}
QTabBar::tab:hover {{
    color: {DRONA_TEXT};
}}
QTabBar::tab:selected {{
    color: {DRONA_TEXT};
    border-bottom: 2px solid {DRONA_BLUE};
}}
QGroupBox {{
    border: 1px solid {DRONA_BORDER};
    border-radius: 3px;
    margin-top: 12px;
    padding: 14px 10px 10px 10px;
    font-weight: 600;
    color: {DRONA_MUTED};
    background-color: {DRONA_BG_DEEP};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
    background-color: {DRONA_BG_DEEP};
}}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QPlainTextEdit, QTextEdit {{
    background-color: {DRONA_CHARCOAL};
    border: 1px solid {DRONA_BORDER};
    border-radius: 3px;
    padding: 4px 7px;
    color: {DRONA_TEXT};
    selection-background-color: {DRONA_BLUE_DARK};
}}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
    border-color: {DRONA_BLUE};
}}
QComboBox::drop-down {{
    border: none;
    width: 20px;
}}
QComboBox QAbstractItemView {{
    background-color: {DRONA_CHARCOAL};
    border: 1px solid {DRONA_BORDER};
    selection-background-color: {DRONA_BLUE_DARK};
}}
QTableWidget {{
    background-color: {DRONA_BG_DEEP};
    alternate-background-color: {DRONA_CHARCOAL};
    gridline-color: {DRONA_BORDER};
    border: 1px solid {DRONA_BORDER};
    border-radius: 3px;
    selection-background-color: #28456E;
}}
QHeaderView::section {{
    background-color: {DRONA_CHARCOAL};
    color: {DRONA_MUTED};
    padding: 5px 7px;
    border: none;
    border-right: 1px solid {DRONA_BORDER};
    border-bottom: 1px solid {DRONA_BORDER};
    font-weight: 600;
}}
QPushButton {{
    background-color: {DRONA_SURFACE};
    color: {DRONA_TEXT};
    border: 1px solid {DRONA_BORDER};
    border-radius: 3px;
    padding: 6px 14px;
}}
QPushButton:hover {{
    background-color: #2B3238;
    border-color: #444D56;
}}
QPushButton:pressed {{
    background-color: {DRONA_BLUE_DARK};
}}
QPushButton:disabled {{
    background-color: {DRONA_BG_DEEP};
    color: #556069;
    border-color: #22282D;
}}
QCheckBox::indicator {{
    width: 14px;
    height: 14px;
    border: 1px solid #556069;
    border-radius: 2px;
    background: {DRONA_CHARCOAL};
}}
QCheckBox::indicator:hover {{
    border-color: {DRONA_BLUE};
}}
QCheckBox::indicator:checked {{
    background: {DRONA_BLUE};
    border-color: {DRONA_BLUE};
}}
QToolTip {{
    background-color: {DRONA_SURFACE};
    color: {DRONA_TEXT};
    border: 1px solid {DRONA_BORDER};
    padding: 4px 6px;
}}
QScrollBar:vertical {{
    background: transparent;
    width: 10px;
}}
QScrollBar::handle:vertical {{
    background: {DRONA_BORDER};
    border-radius: 3px;
    min-height: 24px;
}}
QScrollBar::handle:vertical:hover {{
    background: #444D56;
}}
QScrollBar::add-line, QScrollBar::sub-line {{
    height: 0; width: 0;
}}
"""


def arrow_stylesheet() -> str:
    """QSS for spin-box / combo arrows. Qt drops its native arrows once buttons are styled, so draw
    small triangles to PNGs in the temp dir (needs a QGuiApplication to exist)."""
    folder = Path(tempfile.gettempdir()) / "pluto_gcs_icons"
    folder.mkdir(exist_ok=True)
    paths = {}
    for name, up in (("up", True), ("down", False)):
        pix = QPixmap(8, 8)
        pix.fill(Qt.transparent)
        painter = QPainter(pix)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(DRONA_MUTED))
        tri = QPainterPath()
        pts = [(1, 6), (7, 6), (4, 2)] if up else [(1, 2), (7, 2), (4, 6)]
        tri.moveTo(*pts[0])
        for pt in pts[1:]:
            tri.lineTo(*pt)
        tri.closeSubpath()
        painter.drawPath(tri)
        painter.end()
        target = folder / f"{name}.png"
        pix.save(str(target))
        paths[name] = target.as_posix()
    spin = "QSpinBox, QDoubleSpinBox"
    return f"""
{spin} {{ padding-right: 20px; }}
QSpinBox::up-button, QDoubleSpinBox::up-button {{
    subcontrol-origin: border; subcontrol-position: top right;
    width: 18px; border-left: 1px solid {DRONA_BORDER}; background: transparent;
}}
QSpinBox::down-button, QDoubleSpinBox::down-button {{
    subcontrol-origin: border; subcontrol-position: bottom right;
    width: 18px; border-left: 1px solid {DRONA_BORDER}; background: transparent;
}}
QSpinBox::up-button:hover, QDoubleSpinBox::up-button:hover,
QSpinBox::down-button:hover, QDoubleSpinBox::down-button:hover {{ background: {DRONA_SURFACE}; }}
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow {{ image: url({paths['up']}); width: 8px; height: 8px; }}
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {{ image: url({paths['down']}); width: 8px; height: 8px; }}
QComboBox::down-arrow {{ image: url({paths['down']}); width: 8px; height: 8px; }}
"""


def _lemniscate_point(cx: float, cy: float, radius: float, t: float) -> QPointF:
    """Return a point on a horizontal Bernoulli lemniscate (infinity symbol) at angle t in [0, 2*pi]."""
    sin_t = math.sin(t)
    cos_t = math.cos(t)
    denom = 1.0 + sin_t * sin_t
    x = cx + (radius * cos_t) / denom
    y = cy + (radius * sin_t * cos_t) / denom * 1.15
    return QPointF(x, y)


def _build_infinity_path(cx: float, cy: float, radius: float, steps: int = 120) -> QPainterPath:
    path = QPainterPath()
    for i in range(steps + 1):
        t = (2.0 * math.pi * i) / steps
        pt = _lemniscate_point(cx, cy, radius, t)
        if i == 0:
            path.moveTo(pt)
        else:
            path.lineTo(pt)
    path.closeSubpath()
    return path


def _load_pluto_logo() -> Optional[QPixmap]:
    from pathlib import Path
    candidates = [Path(__file__).resolve().parent.parent / "resource" / "pluto_logo.png"]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(0, Path(get_package_share_directory("pluto_rc_interface")) / "resource" / "pluto_logo.png")
    except Exception:
        pass
    for path in candidates:
        if path.is_file():
            pix = QPixmap(str(path))
            if not pix.isNull():
                return pix
    return None


class DronaLogoWidget(QWidget):
    """Pluto logo and Drona Aviation wordmark for the GCS header."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self._logo = _load_pluto_logo()
        self.setMinimumSize(440 if self._logo is not None else 360, 44)
        self.setMaximumHeight(48)

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setRenderHint(QPainter.SmoothPixmapTransform)

        h = self.height()
        if self._logo is not None:
            scaled = self._logo.scaledToHeight(max(24, h - 10), Qt.SmoothTransformation)
            painter.drawPixmap(0, (h - scaled.height()) // 2, scaled)
            text_x = scaled.width() + 14
        else:
            cy = h / 2.0
            cx = 30.0
            radius = 22.0
            path = _build_infinity_path(cx, cy, radius)
            painter.setPen(QPen(QColor(DRONA_BLUE), 3.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.setBrush(Qt.NoBrush)
            painter.drawPath(path)
            text_x = 64

        # Wordmark: DRONA AVIATION
        painter.setPen(QColor(DRONA_TEXT))
        painter.setFont(QFont("Noto Sans", 12, QFont.DemiBold))
        painter.drawText(QRectF(text_x, 3, 290, 22), Qt.AlignLeft | Qt.AlignVCenter, "Drona Aviation")

        # Subtitle: PLUTO 1.2 SWARM GCS
        painter.setPen(QColor(DRONA_MUTED))
        painter.setFont(QFont("Noto Sans", 8))
        painter.drawText(
            QRectF(text_x, 24, 290, 16),
            Qt.AlignLeft | Qt.AlignVCenter,
            "Pluto 1.2 Swarm GCS",
        )
