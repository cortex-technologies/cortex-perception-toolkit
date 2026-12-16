"""Visual system: one neutral ramp, one accent, shared icons. Sensor data carries the color."""
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtSvg

RESOURCES=Path(__file__).resolve().parent/'resources'
CANVAS='#0f1012';WINDOW='#1a1b1d';PANEL='#212225';RAISED='#2b2c30';HOVER='#36373c'
HAIRLINE='#323338';CONTROL_EDGE='#44464c'
TEXT='#ececed';SECONDARY='#a9aab0';MUTED='#8b8c93';DISABLED='#5f6066'
ACCENT='#3d63b3';ACCENT_HOVER='#4a73c9';ACCENT_INK='#8fb0f0'  # Cortex blue, from the logo
KEEP='#4cc38a';REJECT='#e5686c';WARNING='#e0a84a'  # Amber, above 4.5:1 on the caption background
STATE_COLORS={'keep':KEEP,'reject':REJECT,'unreviewed':'#55575f'}

def icon(name,color=SECONDARY,size=18):
    """Line icon tinted to a text role, with a dimmed disabled state."""
    result=QtGui.QIcon();renderer=QtSvg.QSvgRenderer(str(RESOURCES/f'{name}.svg'))
    for mode,tint in ((QtGui.QIcon.Normal,color),(QtGui.QIcon.Disabled,DISABLED)):
        for scale in (1,2):
            pixmap=QtGui.QPixmap(size*scale,size*scale);pixmap.fill(QtCore.Qt.transparent);painter=QtGui.QPainter(pixmap);renderer.render(painter)
            painter.setCompositionMode(QtGui.QPainter.CompositionMode_SourceIn);painter.fillRect(pixmap.rect(),QtGui.QColor(tint));painter.end()
            pixmap.setDevicePixelRatio(scale);result.addPixmap(pixmap,mode)
    return result

def mono(size=12):
    """Fixed-width figures for timestamps and frame numbers, so they do not jitter while scrubbing."""
    font=QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont);font.setPixelSize(size);return font

def stylesheet():
    image=lambda name:(RESOURCES/f'{name}.svg').as_posix()
    return f"""
    QWidget {{ background: {WINDOW}; color: {TEXT}; font-size: 13px; }}
    QLabel, QCheckBox {{ background: transparent; }}
    QToolTip {{ background: {RAISED}; color: {TEXT}; border: 1px solid {CONTROL_EDGE}; padding: 4px; }}
    QMenuBar {{ background: {PANEL}; border-bottom: 1px solid {HAIRLINE}; padding: 2px 4px; }}
    QMenuBar::item {{ background: transparent; padding: 4px 8px; border-radius: 4px; }}
    QMenuBar::item:selected {{ background: {HOVER}; }}
    QMenu {{ background: {RAISED}; border: 1px solid {CONTROL_EDGE}; padding: 4px; }}
    QMenu::item {{ padding: 6px 24px 6px 12px; border-radius: 4px; }}
    QMenu::item:selected {{ background: {ACCENT}; color: white; }}
    QMenu::item:disabled {{ color: {DISABLED}; }}
    QMenu::separator {{ height: 1px; background: {CONTROL_EDGE}; margin: 4px; }}

    QFrame#sidebar, QFrame#inspector {{ background: {PANEL}; }}
    QFrame#sidebar QWidget, QFrame#inspector QWidget {{ background: {PANEL}; }}
    QFrame#footer {{ background: {PANEL}; border-top: 1px solid {HAIRLINE}; }}
    QFrame#toolbar {{ background: {WINDOW}; border-bottom: 1px solid {HAIRLINE}; }}
    QLabel#section {{ color: {TEXT}; font-weight: 600; }}
    QLabel#heading {{ color: {TEXT}; font-weight: 600; font-size: 16px; }}
    QLabel#display {{ color: {TEXT}; font-weight: 500; font-size: 24px; }}
    QLabel#field {{ color: {SECONDARY}; }}
    QLabel#muted {{ color: {MUTED}; font-size: 12px; }}
    QLabel#secondary {{ color: {SECONDARY}; }}
    QLabel#cameraImage {{ background: {CANVAS}; color: {MUTED}; border: none; }}
    QLabel#keepState {{ color: {KEEP}; font-weight: 600; }}
    QLabel#rejectState {{ color: {REJECT}; font-weight: 600; }}

    QTreeView, QListView {{ background: {PANEL}; border: none; outline: none; }}
    QTreeView::item, QListView::item {{ padding: 5px 4px; border-radius: 4px; color: {TEXT}; }}
    QTreeView::item:hover, QListView::item:hover {{ background: {RAISED}; }}
    QTreeView::item:selected, QListView::item:selected {{ background: {ACCENT}; color: white; }}
    QTreeView::item:disabled {{ color: {DISABLED}; }}

    QComboBox, QAbstractSpinBox, QLineEdit {{ background: {RAISED}; color: {TEXT}; border: 1px solid {CONTROL_EDGE}; border-radius: 4px; padding: 0 8px; min-height: 26px; selection-background-color: {ACCENT}; }}
    QFrame#sidebar QComboBox, QFrame#inspector QComboBox, QFrame#inspector QAbstractSpinBox {{ background: {RAISED}; }}
    QComboBox:hover, QAbstractSpinBox:hover {{ border-color: {MUTED}; }}
    QComboBox:focus, QAbstractSpinBox:focus {{ border-color: {ACCENT_INK}; }}
    QComboBox:disabled, QAbstractSpinBox:disabled {{ color: {DISABLED}; border-color: {HAIRLINE}; background: {PANEL}; }}
    QComboBox::drop-down {{ border: none; width: 24px; }}
    QComboBox::down-arrow {{ image: url({image('arrow-down')}); width: 12px; height: 12px; }}
    QComboBox QAbstractItemView {{ background: {RAISED}; color: {TEXT}; border: 1px solid {CONTROL_EDGE}; selection-background-color: {ACCENT}; selection-color: white; outline: none; }}
    QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ background: transparent; border: none; width: 20px; }}
    QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover {{ background: {HOVER}; }}
    QAbstractSpinBox::up-arrow {{ image: url({image('arrow-up')}); width: 10px; height: 10px; }}
    QAbstractSpinBox::down-arrow {{ image: url({image('arrow-down')}); width: 10px; height: 10px; }}
    QCheckBox {{ spacing: 8px; }}
    QCheckBox:disabled {{ color: {DISABLED}; }}
    QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid {MUTED}; border-radius: 3px; background: {RAISED}; }}
    QCheckBox::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; image: url({image('tick')}); }}
    QCheckBox::indicator:disabled {{ border-color: {HAIRLINE}; background: {PANEL}; }}

    QPushButton, QToolButton {{ background: {RAISED}; color: {TEXT}; border: 1px solid {CONTROL_EDGE}; border-radius: 4px; padding: 0 12px; min-height: 26px; }}
    QToolButton {{ padding: 0 6px; }}
    QFrame#sidebar QPushButton, QFrame#sidebar QToolButton, QFrame#inspector QPushButton {{ background: {RAISED}; }}
    QPushButton:hover, QToolButton:hover, QFrame#sidebar QPushButton:hover, QFrame#sidebar QToolButton:hover, QFrame#inspector QPushButton:hover {{ background: {HOVER}; }}
    QPushButton:pressed, QToolButton:pressed {{ background: {CONTROL_EDGE}; }}
    QPushButton:focus, QToolButton:focus {{ border-color: {ACCENT_INK}; }}
    QPushButton:disabled, QToolButton:disabled, QFrame#inspector QPushButton:disabled {{ color: {DISABLED}; background: {PANEL}; border-color: {HAIRLINE}; }}
    QPushButton#primary, QFrame#inspector QPushButton#primary {{ background: {ACCENT}; border-color: {ACCENT}; color: white; }}
    QPushButton#primary:hover, QFrame#inspector QPushButton#primary:hover {{ background: {ACCENT_HOVER}; border-color: {ACCENT_HOVER}; }}
    QPushButton#primary:disabled, QFrame#inspector QPushButton#primary:disabled {{ background: {PANEL}; color: {DISABLED}; border-color: {HAIRLINE}; }}
    QToolButton::menu-indicator {{ image: none; }}
    QToolButton#reset, QFrame#inspector QToolButton#reset {{ background: transparent; border: none; padding: 0; min-height: 0; border-radius: 4px; }}
    QToolButton#reset:hover, QFrame#inspector QToolButton#reset:hover, QToolButton#reset:focus {{ background: {HOVER}; }}
    QLabel#hint {{ background: {PANEL}; color: {SECONDARY}; border-top: 1px solid {HAIRLINE}; padding: 8px 12px; }}
    QPushButton#tile {{ background: {PANEL}; border: 1px solid {HAIRLINE}; border-radius: 8px; padding: 0; text-align: left; }}
    QPushButton#tile:hover {{ background: {RAISED}; border-color: {CONTROL_EDGE}; }}
    QPushButton#tile:focus {{ border-color: {ACCENT_INK}; }}
    QFrame#list {{ background: {PANEL}; border: 1px solid {HAIRLINE}; border-radius: 8px; }}
    QPushButton#recent {{ background: transparent; border: none; border-radius: 4px; padding: 0; text-align: left; }}
    QPushButton#recent:hover {{ background: {RAISED}; }}
    QPushButton#recent:focus {{ background: {RAISED}; }}
    QToolButton#panelArrow {{ background: {RAISED}; color: {SECONDARY}; border: 1px solid {CONTROL_EDGE}; border-radius: 4px; padding: 0; min-height: 0; font-size: 16px; }}
    QToolButton#panelArrow:hover {{ background: {HOVER}; color: {TEXT}; }}

    QSplitter::handle {{ background: {CANVAS}; }}
    QSplitter#views::handle {{ background: {HAIRLINE}; }}
    QSplitter::handle:hover, QSplitter#views::handle:hover {{ background: {ACCENT}; }}
    QScrollArea {{ border: none; }}
    QScrollBar:vertical {{ background: transparent; width: 10px; margin: 0; }}
    QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 0; }}
    QScrollBar::handle {{ background: {CONTROL_EDGE}; border-radius: 4px; min-height: 32px; min-width: 32px; margin: 1px; }}
    QScrollBar::handle:hover {{ background: {MUTED}; }}
    QScrollBar::add-line, QScrollBar::sub-line, QScrollBar::add-page, QScrollBar::sub-page {{ background: none; border: none; width: 0; height: 0; }}
    QProgressBar {{ background: {RAISED}; border: none; border-radius: 3px; height: 6px; text-align: center; }}
    QProgressBar::chunk {{ background: {ACCENT}; border-radius: 3px; }}
    """
