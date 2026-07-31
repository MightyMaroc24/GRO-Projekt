from PyQt5 import QtWidgets, QtCore
from PyQt5.QtWidgets import QMainWindow,QToolBar
from plot.matplotter import *
from mvvm.control_indices import *
from pandas import DataFrame
import os
from mvvm.viewModel import ArmControl_ViewModel
from mvvm.control_indices import CartesianControlIdx, JointControlIdx
from pathlib import Path
import csv
from datetime import datetime

COORDS_CSV_PATH = "csv/coords.csv"
JOINTS_CSV_PATH = "csv/joints.csv"
TEACH_CSV_COLUMNS = [
    "timestamp",
    "execution_time",
    "x",
    "y",
    "z",
    "roll",
    "pitch",
    "yaw",
]

TEACH_TIME_STEP = 1.0

class CustomToolBar(QtWidgets.QTableWidget):


    # def __init__(self, mainWindow: QMainWindow, viewModel:ArmControl_ViewModel, robotArmIcon, printIcon, saveIcon, deleteIcon, saveJointsIcon, saveCoordsIcon):
    #     super().__init__()
    #     self._main_window = mainWindow
    #     self._viewModel = viewModel
    #     self._icon = robotArmIcon
    #     self._printIcon = printIcon
    #     self._saveIcon = saveIcon
    #     self._deleteIcon = deleteIcon
    #     self._saveCoordsIcon = saveCoordsIcon
    #     self._saveJointsIcon = saveJointsIcon

    def __init__(
        self,
        mainWindow: QMainWindow,
        viewModel: ArmControl_ViewModel,
        robotArmIcon,
        printIcon,
        saveIcon,
        deleteIcon,
        saveJointsIcon,
        saveCoordsIcon,
        pose_provider=None,
    ):
        super().__init__()

        self._main_window = mainWindow
        self._viewModel = viewModel

        self._icon = robotArmIcon
        self._printIcon = printIcon
        self._saveIcon = saveIcon
        self._deleteIcon = deleteIcon
        self._saveCoordsIcon = saveCoordsIcon
        self._saveJointsIcon = saveJointsIcon

        # Callback der MainView, der die tatsächlich erreichte
        # kartesische Roboterpose über Vorwärtskinematik liefert.
        self._pose_provider = pose_provider

    def _create_toolbar_button(self, icon = None, text = "") -> QtWidgets.QPushButton:
        button  = QtWidgets.QPushButton()
        button .setText(text)
        if icon is not None:
            button .setIcon(icon)
        button .setIconSize(QtCore.QSize(16, 16))
        #button .setFlat()

        return button

    def _setupControlButtons(self):
        self.plotValuesButton = self._create_toolbar_button(self._icon)
        self._printValuesButton = self._create_toolbar_button(self._printIcon)
        self._saveJointsButton = self._create_toolbar_button(icon=self._saveJointsIcon, text=f"Save to {JOINTS_CSV_PATH}")
        self._saveCoordsButton = self._create_toolbar_button(icon=self._saveCoordsIcon, text=f"Save to {COORDS_CSV_PATH}")
        self._deleteCoordsButton = self._create_toolbar_button(icon=self._deleteIcon, text=f"Delete {COORDS_CSV_PATH}")
        self._deleteJointsButton = self._create_toolbar_button(icon = self._deleteIcon, text=f"Delete {JOINTS_CSV_PATH}")

        self._worldCoordsButton = QtWidgets.QPushButton()
        self._worldCoordsButton.setText("world\nCoords")
        self._worldCoordsButton.setIconSize(QtCore.QSize(32, 32))
        self._worldCoordsButton.setFlat(True)
        self._worldCoordsButton.setObjectName("worldCoordsButton")

        self._tcpCoordsButton = QtWidgets.QPushButton()
        self._tcpCoordsButton.setText("tcp\nCoords")
        self._tcpCoordsButton.setIconSize(QtCore.QSize(32, 32))
        self._tcpCoordsButton.setFlat(True)
        self._tcpCoordsButton.setObjectName("tcpCoordsButton")

    def _connect_actions(self):
        self._printValuesButton.clicked.connect(self._printValues)
        self._saveJointsButton.clicked.connect(self._save_joints)
        self._saveCoordsButton.clicked.connect(self._save_cartesian)
        self._deleteCoordsButton.clicked.connect(self._delete_coords)
        self._deleteJointsButton.clicked.connect(self._delete_joints)
        #self._deleteValuesButton.clicked.connect(self._delete_values)
        #self.worldCoordsButton.clicked.connect(self.changeCoordsSystem2WorldCoords)
        #self.tcpCoordsButton.clicked.connect(self.changeCoordsSystem2TCPCoords)cked.connect(self._printValues)

    def _delete_coords(self):
        if os.path.exists(COORDS_CSV_PATH):
            os.remove(COORDS_CSV_PATH)
            self._main_window.statusChanged.emit(f"Deleted file {COORDS_CSV_PATH}.")
        else:
            self._main_window.statusChanged.emit(f"{COORDS_CSV_PATH} does not exist.")

    def _delete_joints(self):
        if os.path.exists(JOINTS_CSV_PATH):
            os.remove(JOINTS_CSV_PATH)
            self._main_window.statusChanged.emit(f"Deleted file {JOINTS_CSV_PATH}.")
        else:
            self._main_window.statusChanged.emit(f"{JOINTS_CSV_PATH} does not exist.")

    # def _save_cartesian(self):
    #     data = self._viewModel.getAllCoordParams()

    #     # Execution-Time: Anzahl bereits gespeicherter Zeilen * 1s Schritt
    #     existing_rows = 0
    #     if os.path.exists(COORDS_CSV_PATH):
    #         with open(COORDS_CSV_PATH, "r") as f:
    #             existing_rows = max(0, sum(1 for _ in f) - 1)  # minus Header
    #     execution_time = float(existing_rows)

    #     row = {
    #         "x":              [data[CartesianControlIdx.x]],
    #         "y":              [data[CartesianControlIdx.y]],
    #         "z":              [data[CartesianControlIdx.z]],
    #         "roll":           [data[CartesianControlIdx.roll]],
    #         "pitch":          [data[CartesianControlIdx.pitch]],
    #         "yaw":            [data[CartesianControlIdx.yaw]],
    #         "execution_time": [execution_time],
    #     }
    #     df = DataFrame(row)
    #     df.to_csv(
    #         COORDS_CSV_PATH,
    #         mode='a',
    #         header=not os.path.exists(COORDS_CSV_PATH) or existing_rows == 0,
    #         index=False,
    #     )
    #     self._main_window.statusChanged.emit(
    #         f"Punkt {existing_rows + 1} gespeichert → {COORDS_CSV_PATH} "
    #         f"(t={execution_time:.1f}s)"
    #     )

    def _save_joints(self):
        data = self._viewModel.getAllAngleParams()

        data = {"Joint1" : [data[JointControlIdx.joint1]],
                "Joint2" : [data[JointControlIdx.joint2]],
                "Joint3" : [data[JointControlIdx.joint3]],
                "Joint4" : [data[JointControlIdx.joint4]],
                "Joint5" : [data[JointControlIdx.joint5]],
                "Joint6" : [data[JointControlIdx.joint6]]}

        df = DataFrame(data)
        df.to_csv(JOINTS_CSV_PATH, mode='a', header=not os.path.exists(JOINTS_CSV_PATH), index=False)
        self._main_window.statusChanged.emit(f"Saved current joint values to {JOINTS_CSV_PATH}")


    def _save_values(self):
        self._save_cartesian()
        self._save_joints()
        self._main_window.statusChanged.emit(f"Saved current cartesian and joint values to {COORDS_CSV_PATH} and {JOINTS_CSV_PATH}")

    def _printValues(self):
        print("Hello")
        data = []
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.x))
        data.append(f"x={str(val)}")
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.y))
        data.append(f"y={str(val)}")
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.z))
        data.append(f"z={str(val)}")
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.roll))
        data.append(f"roll={str(val)}")
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.pitch))
        data.append(f"pitch={str(val)}")
        val = float(self._viewModel.getCoordsParam(CartesianControlIdx.yaw))
        data.append(f"yaw={str(val)}")
        dataString = ', '.join(data)
        #self._window.SerialObj.sendString(dataString)
        print(dataString)
        data = []
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint1))
        data.append(f"joint1={str(val)}")
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint2))
        data.append(f"joint2={str(val)}")
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint3))
        data.append(f"joint3={str(val)}")
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint4))
        data.append(f"joint4={str(val)}")
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint5))
        data.append(f"joint5={str(val)}")
        val = float(self._viewModel.getAngleParam(JointControlIdx.joint6))
        data.append(f"joint6={str(val)}")
        dataString = ', '.join(data)
        print(dataString)
        self._main_window.statusChanged.emit("Printed current values to console.")

    def setup(self):
        toolbar = QToolBar("My main toolbar")
        self._setupControlButtons()
        self._connect_actions()
        toolbar.addWidget(self.plotValuesButton)
        toolbar.addWidget(self._printValuesButton)
        toolbar.addWidget(self._saveCoordsButton)
        toolbar.addWidget(self._deleteCoordsButton)
        toolbar.addWidget(self._saveJointsButton)
        toolbar.addWidget(self._deleteJointsButton)
        self._main_window.addToolBar(QtCore.Qt.TopToolBarArea, toolbar)

    #MEIN REICH
    def _prepare_teach_csv(self, csv_path: str) -> Path:
        """
        Stellt sicher, dass die Teach-CSV existiert und den erwarteten
        kartesischen Header besitzt.

        Eine vorhandene Datei mit einem alten oder ungültigen Format wird
        als Backup umbenannt. Anschließend wird eine neue Datei mit dem
        korrekten Header angelegt.

        Args:
            csv_path:
                Pfad zur kartesischen Teach-CSV.

        Returns:
            Aufbereiteter Path zur Teach-CSV.
        """
        path = Path(csv_path)
        path.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        if path.exists():
            try:
                with path.open(
                    mode="r",
                    encoding="utf-8-sig",
                    newline=""
                ) as csv_file:
                    reader = csv.reader(
                        csv_file,
                        delimiter=";"
                    )

                    current_header = next(
                        reader,
                        []
                    )

                normalized_header = [
                    column.strip().lower()
                    for column in current_header
                ]

                if normalized_header == TEACH_CSV_COLUMNS:
                    return path

            except (
                OSError,
                csv.Error,
            ):
                pass

            backup_timestamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S"
            )

            backup_path = path.with_name(
                f"{path.stem}_backup_{backup_timestamp}"
                f"{path.suffix}"
            )

            path.rename(
                backup_path
            )

            print(
                f"Alte oder ungültige Teach-CSV gesichert: "
                f"{backup_path}"
            )

        with path.open(
            mode="w",
            encoding="utf-8",
            newline=""
        ) as csv_file:
            writer = csv.writer(
                csv_file,
                delimiter=";"
            )

            writer.writerow(
                TEACH_CSV_COLUMNS
            )

        return path


    def _get_next_teach_execution_time(
        self,
        csv_path: Path
    ) -> float:
        """
        Bestimmt die relative Ausführungszeit des nächsten Teach-Punktes.

        Der erste Punkt erhält execution_time 0.0. Jeder weitere Punkt
        folgt mit dem in TEACH_TIME_STEP definierten Zeitabstand.

        Args:
            csv_path:
                Pfad zur gültigen Teach-CSV.

        Returns:
            Relative Ausführungszeit des nächsten Wegpunktes.
        """
        last_execution_time = None

        try:
            with csv_path.open(
                mode="r",
                encoding="utf-8-sig",
                newline=""
            ) as csv_file:
                reader = csv.DictReader(
                    csv_file,
                    delimiter=";"
                )

                for row in reader:
                    value = row.get(
                        "execution_time"
                    )

                    if (
                        value is None
                        or value.strip() == ""
                    ):
                        continue

                    last_execution_time = float(
                        value.replace(",", ".")
                    )

        except (
            OSError,
            ValueError,
            csv.Error,
        ):
            last_execution_time = None

        if last_execution_time is None:
            return 0.0

        return (
            last_execution_time
            + TEACH_TIME_STEP
        )
    
    def _save_cartesian(self) -> None:
        """
        Speichert die aktuelle kartesische Roboterpose als Teach-Punkt.

        Der Wegpunkt wird im selben CSV-Format gespeichert, das später
        von load_cartesian_commands() eingelesen wird. Neben der Pose
        werden ein absoluter Zeitstempel und eine relative
        Ausführungszeit gespeichert.
        """
        csv_path = self._prepare_teach_csv(
            COORDS_CSV_PATH
        )

        # coordinates = list(
        #     self._viewModel.getAllCoordParams()
        # )
        try:
            if self._pose_provider is not None:
                # Tatsächlich erreichte kartesische Pose verwenden.
                coordinates = list(
                    self._pose_provider()
                )
            else:
                # Fallback für ältere Verwendung der Toolbar.
                coordinates = list(
                    self._viewModel.getAllCoordParams()
                )

        except (
            ValueError,
            TypeError,
            RuntimeError,
        ) as error:
            message = (
                "Teach-Fehler: Die tatsächlich erreichte "
                f"Roboterpose konnte nicht bestimmt werden: {error}"
            )

            print(message)
            self._main_window.statusChanged.emit(message)
            return

        if len(coordinates) != 6:
            print(
                "Teach-Fehler: Es wurden "
                f"{len(coordinates)} statt 6 "
                "kartesische Werte geliefert."
            )
            return

        try:
            pose = [
                float(value)
                for value in coordinates
            ]

        except (
            TypeError,
            ValueError,
        ) as error:
            print(
                "Teach-Fehler: Die aktuelle Pose "
                f"enthält ungültige Werte: {error}"
            )
            return

        execution_time = (
            self._get_next_teach_execution_time(
                csv_path
            )
        )

        timestamp = (
            datetime.now()
            .astimezone()
            .isoformat(timespec="milliseconds")
        )

        row = [
            timestamp,
            f"{execution_time:.3f}",
            f"{pose[0]:.9f}",
            f"{pose[1]:.9f}",
            f"{pose[2]:.9f}",
            f"{pose[3]:.9f}",
            f"{pose[4]:.9f}",
            f"{pose[5]:.9f}",
        ]

        try:
            with csv_path.open(
                mode="a",
                encoding="utf-8",
                newline=""
            ) as csv_file:
                writer = csv.writer(
                    csv_file,
                    delimiter=";"
                )

                writer.writerow(
                    row
                )

        except OSError as error:
            print(
                f"Teach-Fehler beim Schreiben der CSV: "
                f"{error}"
            )
            return

        print(
            "Teach-Punkt gespeichert | "
            f"t={execution_time:.3f}s | "
            f"Pose={pose} | "
            f"Datei={csv_path}"
        )