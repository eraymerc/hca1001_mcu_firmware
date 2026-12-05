"""Dark theme: a Qt stylesheet plus matching pyqtgraph global colors."""

import pyqtgraph as pg

DARK_QSS = """
QWidget {
    background-color: #1e1e1e;
    color: #e0e0e0;
    font-size: 10.5pt;
}
QMainWindow, QDialog {
    background-color: #1e1e1e;
}
QGroupBox {
    border: 1px solid #3a3a3a;
    border-radius: 4px;
    margin-top: 10px;
    padding-top: 6px;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 8px;
    padding: 0 4px;
    color: #9fd3ff;
}
QPushButton {
    background-color: #2d2d2d;
    border: 1px solid #454545;
    border-radius: 4px;
    padding: 5px 12px;
}
QPushButton:hover {
    background-color: #3a3a3a;
    border-color: #5a5a5a;
}
QPushButton:pressed {
    background-color: #454545;
}
QPushButton:disabled {
    color: #6a6a6a;
    background-color: #262626;
}
QPushButton#dangerButton {
    background-color: #5a2323;
    border-color: #7a3030;
}
QPushButton#dangerButton:hover {
    background-color: #6e2b2b;
}
QPushButton#estopButton {
    background-color: #b00000;
    border: 2px solid #ff4040;
    border-radius: 6px;
    color: #ffffff;
    font-size: 15pt;
    font-weight: 800;
    padding: 8px 18px;
}
QPushButton#estopButton:hover {
    background-color: #d00000;
}
QPushButton#estopButton:pressed {
    background-color: #ff2020;
}
QPushButton#estopButton:disabled {
    background-color: #3a1a1a;
    border-color: #5a2a2a;
    color: #8a6a6a;
}
QComboBox, QLineEdit, QDoubleSpinBox {
    background-color: #2a2a2a;
    border: 1px solid #454545;
    border-radius: 4px;
    padding: 3px 6px;
}
QComboBox QAbstractItemView {
    background-color: #2a2a2a;
    selection-background-color: #3a5a7a;
}
/* Disabled containers (e.g. the FOC group on open-loop firmware) must look
   greyed, not just refuse input: the global QWidget colour above would
   otherwise keep their labels / combos at full brightness. */
QLabel:disabled, QCheckBox:disabled {
    color: #6a6a6a;
}
QComboBox:disabled, QDoubleSpinBox:disabled {
    color: #6a6a6a;
    background-color: #262626;
    border-color: #333333;
}
QGroupBox:disabled {
    border-color: #2c2c2c;
}
QGroupBox::title:disabled {
    color: #5a6a7a;
}
QCheckBox {
    spacing: 6px;
}
QLabel#statusLabel {
    color: #9fd3ff;
    font-weight: 600;
}
QLabel#statusLabelOk {
    color: #6fe08a;
    font-weight: 600;
}
QLabel#statusLabelWarn {
    color: #ffd060;
    font-weight: 600;
}
QLabel#statusLabelError {
    color: #ff8080;
    font-weight: 600;
}
QLabel#statsLabel {
    color: #9fd3ff;
    font-family: monospace;
}
QPlainTextEdit#cmdLog {
    background-color: #161616;
    border: 1px solid #3a3a3a;
    font-family: monospace;
    font-size: 9.5pt;
}
QStatusBar {
    background-color: #181818;
    border-top: 1px solid #3a3a3a;
}
"""


def apply_dark_theme(app):
    app.setStyleSheet(DARK_QSS)
    pg.setConfigOption("background", "#1e1e1e")
    pg.setConfigOption("foreground", "#c8c8c8")
    # Off: antialiasing real-time curves with thousands of points redraw
    # noticeably slower per frame, which is exactly the budget the GUI
    # update timer (main.GUI_UPDATE_INTERVAL_MS) depends on staying cheap.
    pg.setConfigOption("antialias", False)
