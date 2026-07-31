
from PyQt5 import QtWidgets, QtGui
from utils.file_searcher import *

class MenuView(QtWidgets.QTabWidget):
    def __init__(self, mainWindow:QtWidgets.QMainWindow):
        super().__init__()
        self._mainWindow = mainWindow
        button_action = QtWidgets.QAction("&Your button", self._mainWindow)
        button_action.triggered.connect(self._button_clicked)
        self._menu = self._mainWindow.menuBar()

        self._fileMenu = self._menu.addMenu("&File")
        self._kinematicMenu = self._menu.addMenu("Kinematik")

        self._fileMenu.aboutToShow.connect(self._populate_file_menu)
        self._kinematicMenu.aboutToShow.connect(self._populate_kinematic_menu)

        self.selectedFile = None
        self.selectedKinematik = None

    def _button_clicked(self):
        print("click")
        print(get_files("csv"))

    def _populate_file_menu(self):
        self._fileMenu.clear()  # avoid duplicates

        files = get_files("csv")

        if not files:
            empty_action = QtWidgets.QAction("(No files found)", self)
            empty_action.setEnabled(False)
            self._fileMenu.addAction(empty_action)
            return

        for filepath in files:
            action = QtWidgets.QAction(filepath, self)
            action.triggered.connect(
                lambda checked=False, selected_path=filepath: self._file_clicked(selected_path)
            )
            self._fileMenu.addAction(action)


    def _populate_kinematic_menu(self):
        self._kinematicMenu.clear()  # avoid duplicates

        files = get_kinematic_files("custom_kinematic")

        if not files:
            empty_action = QtWidgets.QAction("(No files found)", self)
            empty_action.setEnabled(False)
            self._kinematicMenu.addAction(empty_action)
            return

        for kinematic in files:
            print(kinematic)
            action = QtWidgets.QAction(kinematic, self)
            action.triggered.connect(
                lambda checked=False, selected_path=kinematic: self._kinematic_clicked(selected_path)
            )
            self._kinematicMenu.addAction(action)

        kinematic =  "default (6DOF Knick)"
        action = QtWidgets.QAction(kinematic, self)
        action.triggered.connect(
            lambda checked=False, selected_path=kinematic: self._kinematic_clicked(selected_path)
        )
        self._kinematicMenu.addAction(action)

        # testing
        kinematic =  "test 6DOF Knick"
        action = QtWidgets.QAction(kinematic, self)
        action.triggered.connect(
            lambda checked=False, selected_path=kinematic: self._kinematic_clicked(selected_path)
        )
        self._kinematicMenu.addAction(action)

    def _file_clicked(self, filepath):
        print(f"Selected: {filepath}")
        self.selectedFile = filepath
        self._mainWindow.fileStatusChanged.emit(f"Selected file: {self.selectedFile}")

    def _kinematic_clicked(self, kinematic):
        print(f"Selected: {kinematic}")
        self.selectedKinematik = kinematic
        self._mainWindow.kinematicStatusChanged.emit(f"{self.selectedKinematik}")