from PyQt5 import QtWidgets, QtCore
from PyQt5.QtWidgets import QMainWindow,QToolBar

class CustomInfoBar(QtWidgets.QTableWidget):

    def __init__(self, mainWindow: QMainWindow):
        super().__init__()
        self._main_window = mainWindow
        self._fileInfo = None
        self._kinematicInfo = None

    def setup(self):
        toolbar = QToolBar("My info toolbar")
        
        self._fileInfo = QtWidgets.QLabel()
        self._fileInfo.setText("No csv file selected")

        self._kinematicInfo = QtWidgets.QLabel()
        self._kinematicInfo.setText("No kinematic selected")

        layout = QtWidgets.QVBoxLayout()
        layout.addWidget(self._fileInfo)
        layout.addWidget(self._kinematicInfo)

        container = QtWidgets.QWidget()
        container.setLayout(layout)
        toolbar.addWidget(container)

        self._main_window.addToolBarBreak()
        self._main_window.addToolBar(QtCore.Qt.TopToolBarArea, toolbar)