"""Estación terrena del rover: ejecutar con  python main.py  [--sim]"""
import sys

import pyqtgraph as pg
from pyqtgraph.Qt import QtGui, QtWidgets

from rover_gui.main_window import MainWindow


def main():
    pg.setConfigOptions(antialias=True)
    fmt = QtGui.QSurfaceFormat()
    fmt.setSamples(8)                      # bordes suaves en la vista 3D
    QtGui.QSurfaceFormat.setDefaultFormat(fmt)

    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("Rover · Estación terrena")
    win = MainWindow()
    win.show()
    if "--sim" in sys.argv:
        win.toggle_sim()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
