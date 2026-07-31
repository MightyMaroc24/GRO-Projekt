from PyQt5.QtWidgets import QWidget, QMainWindow, QPushButton, QTableWidget


class ActionsView(QTableWidget):
    def __init__(self, mainWindow: QMainWindow):
        super().__init__()
        self._mainWindow = mainWindow
        self.central_widget = QWidget()
        
        self._startButton = QPushButton(self.central_widget)
        self._startButton.move(20, 50)
        self._startButton.setText("START")
        self._startButton.clicked.connect(self._on_start_button_clicked)

        self._runAlgoButton = QPushButton(self.central_widget)
        self._runAlgoButton.move(120, 50)
        self._runAlgoButton.setText("Generate with algo")
        self._runAlgoButton.clicked.connect(self._on_run_algo_button_clicked)

        self._world2tcp = QPushButton(self.central_widget)
        self._world2tcp.move(270, 50)
        self._world2tcp.setText("World -> TCP")
        self._world2tcp.clicked.connect(self._on_world2tcp_button_clicked)

        self._tcp2world = QPushButton(self.central_widget)
        self._tcp2world.move(370, 50)
        self._tcp2world.setText("TCP -> World")
        self._tcp2world.clicked.connect(self._on_tcp2world_button_clicked)

        self._mainWindow.setCentralWidget(self.central_widget)

    def disable_start_button(self):
        self._startButton.setDisabled(False)

    def _on_start_button_clicked(self):
        self._mainWindow.startRobotCalled.emit()

    def _on_run_algo_button_clicked(self):
        self._mainWindow.runAlgoCalled.emit()

    def _on_world2tcp_button_clicked(self):
        self._mainWindow.world2tcpCalled.emit()

    def _on_tcp2world_button_clicked(self):
        self._mainWindow.tcp2worldCalled.emit()

    