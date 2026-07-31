#from kinematic.knickarm.kin_6dof import *
from mvvm.model import ArmControl_Model
from mvvm.viewModel import ArmControl_ViewModel
from mvvm.view.main import MainView
from PyQt5 import QtWidgets
from path.planning import *
from plot.matplotter import *
import sys
import pandas as pd
import math
from PyQt5.QtCore import pyqtSignal
import argparse

class MainWindow(QtWidgets.QMainWindow):

    fileStatusChanged = pyqtSignal(str)
    kinematicStatusChanged = pyqtSignal(str)
    statusChanged = pyqtSignal(str)
    startRobotCalled = pyqtSignal()
    runAlgoCalled = pyqtSignal()
    world2tcpCalled = pyqtSignal()
    tcp2worldCalled = pyqtSignal()

    def __init__(self):
        super().__init__()

    def closeEvent(self, event):
        print("Window is closing")
        event.accept()
        sys.exit()

def main():
    app = QtWidgets.QApplication(sys.argv)
    mainWindow = MainWindow()
    model = ArmControl_Model()
    viewModel = ArmControl_ViewModel(model)
    view = MainView(viewModel)
    view.setup(mainWindow)
    mainWindow.show()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()