
from PyQt5 import QtWidgets, QtGui, QtCore

class StatusView(QtWidgets.QTabWidget):
    def __init__(self, mainWindow:QtWidgets.QMainWindow):
        super().__init__()
        self._mainWindow = mainWindow
        self._stateLabel = QtWidgets.QLabel()
        self._stateLabel.setText("OK")
        statusBar = mainWindow.statusBar()
        statusBar.addPermanentWidget(self._stateLabel)
        #statusBar.addWidget(self._stateLabel)

    def update(self, text: str):
        self._stateLabel.setText(text)


