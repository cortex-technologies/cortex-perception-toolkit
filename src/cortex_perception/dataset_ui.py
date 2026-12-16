"""Shared non-destructive sampling confirmation."""
from PyQt5 import QtWidgets

def confirm_resample(parent, folder):
    try:has_content=folder.exists() and any(folder.iterdir())
    except OSError as exc:
        QtWidgets.QMessageBox.warning(parent,'Cannot inspect dataset folder',str(exc));return False
    if not has_content:return True
    return QtWidgets.QMessageBox.question(parent,'Existing calibration data',f'{folder}\n\nThis folder already contains data. Sample the bags again into a new dataset? Existing data and decisions will be kept.',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)==QtWidgets.QMessageBox.Yes
