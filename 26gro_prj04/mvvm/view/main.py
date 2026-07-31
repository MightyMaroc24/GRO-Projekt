from plot.matplotter import *
from PyQt5 import QtWidgets, QtGui, QtCore
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QDockWidget
from mvvm.viewModel import ArmControl_ViewModel
from mvvm.control_indices import *
from resources.resources_rc import *
from enum import Enum
from mvvm.view.toolbar import *
from mvvm.view.arm_control import *
from mvvm.view.settings import *
from mvvm.view.status import *
from mvvm.view.menu import *
from mvvm.view.infobar import *
from mvvm.view.control_settings import ControlSettingsView
from mvvm.view.splines_settings import SplinesSettingsView
from utils.c_integration import *
import pandas as pd
import math

from kinematic.IKinematic import IKinematic
import kinematic.kin_3dof_c_wrapper as c_kin_3dof
import kinematic.kin_6dof_c_wrapper as c_kin_6dofforward

from robot_control.robot_control_system import RobotControlSystem

from robot_control.csv_command_loader import (
    load_cartesian_commands
)

from robot_control.kinematic_command_transformer import (
    transform_cartesian_commands
)
from robot_control.robot_control_system import RobotControlSystem   #Part Ibo
#from robot_control.csv_command_loader import load_joint_commands    #Part Ibo

from control.inner_control_loop import InnerControlLoop
#from kinematic.knickarm.kin_6dof import SixDOFKnick
#from kinematic.knickarm.new_kin_6dof import NewSixDOFKnick

class Coords(Enum):
    WORLD = 1
    TCP = 2

class MainView(QtWidgets.QWidget):
    def __init__(self, viewModel: ArmControl_ViewModel):
        """
        Initialisiert die MainView, die zeitgesteuerte Befehlsqueue
        und den unterlagerten Gelenkregelkreis.

        Kartesische CSV-Befehle werden vor dem Start durch die inverse
        Kinematik in Gelenkwinkel umgerechnet. Sobald ein Queue-Befehl
        fällig ist, wird der ursprüngliche kartesische Sollpunkt gespeichert
        und der Gelenkbefehl an den unterlagerten Regelkreis übergeben.

        Args:
            viewModel:
                ViewModel zur Verwaltung der Gelenkwinkel und
                kartesischen Roboterkoordinaten.
        """
        super().__init__()

        self._viewModel = viewModel

        self._viewModel.coordsParamChanged.connect(
            self.updateCoordsParam
        )

        self._viewModel.angleParamChanged.connect(
            self.updateAngleParam
        )

        self._fig, self._ax = create_plot()

        self.curCoordsSystem = Coords.WORLD

        self._kinematic: IKinematic = (
            c_kin_3dof.ThreeDOF_C_Wrapper()
        )

        self._curPath = (
            "../../../kinematic/scara/"
            "kin_3dof_scara.so"
        )

        # Zeitgesteuerte Befehlsqueue.
        self._robot_control_system = RobotControlSystem(
            check_interval_ms=10
        )

        self._robot_control_system.processing_finished.connect(
            self._robot_control_finished
        )

        self._robot_control_system.error_occurred.connect(
            self._robot_control_error
        )

        # Unterlagerter PID-Regelkreis.
        self._inner_control_loop = InnerControlLoop(
            kp=0.3,
            ki=0.05,
            kd=0.0,
            outer_sample_time=1.0,
            joint_count=6,
        )

        # TCP-Punkte für die Soll-/Ist-Visualisierung.
        self._soll_tcp_points: list = []
        self._ist_tcp_points: list = []

        # Verhindert, dass geregelte Updates die Trajektorie löschen.
        self._controlled_mode: bool = False

        # Zuerst ursprünglichen kartesischen Sollpunkt speichern.
        self._robot_control_system.command_executed.connect(
            self._record_soll_tcp
        )
        
        # Danach Gelenkbefehl an den unterlagerten Regler übergeben.
        self._robot_control_system.command_executed.connect(
            self._inner_control_loop.process_command
        )

        # Berechnete Istwinkel übernehmen.
        self._inner_control_loop.setpoint_processed.connect(
            self._apply_controlled_angles       # Aufruf der Regelung
        )

        # Ende der Queue-Verarbeitung behandeln.
        self._robot_control_system.processing_finished.connect(
            self._robot_control_finished
        )

        # Fehler des Queue-Systems behandeln.
        self._robot_control_system.error_occurred.connect(
            self._robot_control_error
        )


    def _get_actual_cartesian_pose(self) -> list:
        """
        Berechnet die tatsächlich erreichte kartesische Roboterpose.

        Grundlage sind die aktuellen Gelenkwinkel des ViewModels.
        Diese werden durch die Vorwärtskinematik in die reale TCP-Pose
        im Weltkoordinatensystem umgerechnet.

        Die Methode wird von der Teach-Funktion verwendet, damit keine
        unerreichbaren Sollwerte aus den Eingabefeldern gespeichert werden.

        Returns:
            Kartesische Pose in der Reihenfolge
            [x, y, z, roll, pitch, yaw].

        Raises:
            ValueError:
                Falls keine gültige Vorwärtskinematik berechnet werden kann.
        """
        joints = [
            float(value)
            for value in self._viewModel.getAllAngleParams()
        ]

        X, Y, Z, orientation, valid = (
            self._kinematic.forward_kinematic(
                joints
            )
        )

        if not valid:
            raise ValueError(
                "Vorwärtskinematik der aktuellen Gelenkwinkel "
                "ist ungültig."
            )

        roll, pitch, yaw = [
            float(value)
            for value in orientation
        ]

        pose = [
            float(X[0][-1]),
            float(Y[0][-1]),
            float(Z[0][-1]),
            roll,
            pitch,
            yaw,
        ]

        # Die Koordinatenfelder und das ViewModel auf die tatsächlich
        # erreichte Pose synchronisieren. Dabei werden die Signale
        # blockiert, damit keine erneute IK-Berechnung ausgelöst wird.
        previous_signal_state = self._viewModel.blockSignals(
            True
        )

        try:
            for index, value in enumerate(pose):
                self._viewModel.setCoordsParam(
                    index,
                    value
                )
        finally:
            self._viewModel.blockSignals(
                previous_signal_state
            )

        if hasattr(self, "_armControlView"):
            for index, value in enumerate(pose):
                self._armControlView.coordsVal[index].setText(
                    f"{value:.3f}"
                )

        print(
            "Aktuelle Teach-Pose über Vorwärtskinematik: "
            f"{pose}"
        )

        return pose
    
 
    def _open_plot_if_not_exist(self) -> None:
        """
        Öffnet das vorhandene Plotfenster oder erzeugt es erneut,
        falls es zuvor geschlossen wurde.

        Es wird keine neue Qt-Ereignisschleife gestartet, da die
        Anwendung bereits eine aktive Ereignisschleife besitzt.
        """
        if self._fig.number not in plt.get_fignums():
            self._fig, self._ax = create_plot()
            self.plot_angles(1)

        manager = self._fig.canvas.manager

        if manager is not None:
            manager.show()

        self._fig.canvas.draw_idle()


    def _start_robot(self) -> None:
        """
        Lädt eine kartesische CSV-Datei, transformiert die enthaltenen
        Koordinaten mittels inverser Kinematik in Gelenkwinkel und
        startet anschließend die zeitgesteuerte Queue.

        Der unterlagerte PID-Regelkreis wird vor dem neuen Durchlauf
        zurückgesetzt. Die eigentliche Übergabe der Gelenkbefehle an den
        PID-Regler erfolgt über die Signalverbindungen im Konstruktor.
        """
        if self._robot_control_system.is_running:
            print("Robot-Control-System läuft bereits.")
            return

        csv_path = self._menu.selectedFile

        if not csv_path:
            self._robot_control_error(
                "Bitte zuerst eine kartesische CSV-Datei auswählen."
            )
            return

        try:
            # Kartesische Koordinaten und Zeitangaben laden.
            cartesian_commands = load_cartesian_commands(
                csv_path
            )

            # Kartesische Posen mittels inverser Kinematik
            # in Gelenkwinkel transformieren.
            joint_commands = transform_cartesian_commands(
                cartesian_commands=cartesian_commands,
                kinematic=self._kinematic,
                log_path="kinematic_transform.log",
                max_position_error=0.01,
            )

        except (
            FileNotFoundError,
            ValueError,
            TypeError,
            RuntimeError,
            OSError,
        ) as error:
            self._robot_control_error(str(error))
            return

        # Zustand des vorherigen Durchlaufs zurücksetzen.
        self._clear_trajectory_markers()

        if hasattr(self, "_inner_control_loop"):
            self._inner_control_loop.reset()

        self._robot_control_system.clear()

        # Spline-Queue: kartesisch interpoliert → IK → viele Punkte.
        if self._splines_settings_view.is_splines_enabled() and len(cartesian_commands) > 2:    #min 3 punkte
            from path.planning import compute_spline_commands
            stride = self._splines_settings_view.get_stride()
            spline_commands = compute_spline_commands(
                cartesian_commands,
                kinematic=self._kinematic,
                factor=10,
                stride=stride,
            )
            self._robot_control_system.add_commands(spline_commands, is_spline=True)
            print(f"Splines: {len(spline_commands)} Punkte in Spline-Queue (stride={stride}).")
        else:
            # Normale Queue: direkte IK-transformierte Commands (10 Punkte).
            self._robot_control_system.add_commands(joint_commands)

        # Commands für Plot merken: joint_commands für Gelenk-Plot, cartesian für 3D-Plot.
        self._splines_settings_view.set_commands(joint_commands, cartesian_commands)

        print(
            f"{len(joint_commands)} kartesische Befehle aus "
            f"'{csv_path}' geladen und mittels inverser "
            f"Kinematik transformiert."
        )

        # Zeitgesteuerte Queue-Abarbeitung starten.
        self._robot_control_system.start()



    def update_status_bar(self, text: str):
        self._statusBar.update(text)

    def update_file_status_bar(self, text: str):
        self._infobar._fileInfo.setText(text)

    def update_kinematic(self, path: str):
        if self._curPath == path:
            return
        else:
            self._curPath = path

        if "kin_3dof" in path and path.endswith(".so"):
            print(f"text: {path}")
            self._kinematic = c_kin_3dof.ThreeDOF_C_Wrapper(path)
            self._viewModel.reset_joints()

        self._infobar._kinematicInfo.setText(f"Selected kinematic: {path}")



    def _robot_control_finished(self):
        print("Queue vollständig abgearbeitet.")

        if hasattr(self, "_statusBar"):
            self.update_status_bar(
                "Robot-Control-System: Queue vollständig abgearbeitet."
            )


    def _robot_control_error(self, message):
        print(f"Robot-Control-Fehler: {message}")

        if hasattr(self, "_statusBar"):
            self.update_status_bar(
                f"Robot-Control-Fehler: {message}"
            )

    def _clear_trajectory_markers(self) -> None:
        """Löscht alle gespeicherten Soll- und Ist-TCP-Punkte."""
        self._soll_tcp_points.clear()
        self._ist_tcp_points.clear()

    def _execute_joint_command(self, command) -> None:
        """
        Übernimmt die Gelenkwinkel eines Queue-Befehls direkt.

        Der PID-Regelkreis wird dabei umgangen. Dadurch können
        CSV-Loader, inverse Kinematik, Queue und Visualisierung
        unabhängig vom Regler getestet werden.

        Args:
            command:
                JointCommand mit den durch die inverse Kinematik
                berechneten Gelenkwinkeln.
        """
        angles = command.joint_angles

        if len(angles) != 6:
            self._robot_control_error(
                f"Es wurden {len(angles)} statt "
                f"6 Gelenkwinkel übergeben."
            )
            return

        print(
            f"Direkte Befehlsausführung | "
            f"t={command.execution_time:.3f}s | "
            f"Koordinaten="
            f"{getattr(command, 'cartesian_pose', None)} | "
            f"Gelenkwinkel={angles}"
        )

        previous_signal_state = self._viewModel.blockSignals(
            True
        )

        try:
            for index, angle in enumerate(angles):
                self._viewModel.setAngleParam(
                    index,
                    angle
                )
        finally:
            self._viewModel.blockSignals(
                previous_signal_state
            )

        if hasattr(self, "_armControlView"):
            joint_fields = self._armControlView.jointsVal

            for index, angle in enumerate(angles):
                if index >= len(joint_fields):
                    break

                joint_fields[index].setText(
                    f"{angle:.3f}"
                )

        # Nach dem Setzen aller Winkel einmal neu zeichnen.
        self.plot_angles(0)
        
    def _record_soll_tcp(self, command) -> None:
        """
        Speichert den ursprünglichen kartesischen Sollpunkt.

        Wenn der JointCommand aus einer kartesischen CSV-Datei erzeugt
        wurde, wird die darin gespeicherte kartesische Pose direkt
        übernommen.

        Falls keine kartesische Pose vorhanden ist, wird der Soll-TCP
        ersatzweise über die Vorwärtskinematik aus den Gelenkwinkeln
        berechnet.

        Args:
            command:
                Auszuführender JointCommand.
        """
        cartesian_pose = getattr(
            command,
            "cartesian_pose",
            None
        )

        if cartesian_pose is not None:
            self._soll_tcp_points.append(
                (
                    float(cartesian_pose[0]),
                    float(cartesian_pose[1]),
                    float(cartesian_pose[2]),
                )
            )
            return

        X, Y, Z, _, valid = (
            self._kinematic.forward_kinematic(
                command.joint_angles
            )
        )

        if valid:
            self._soll_tcp_points.append(
                (
                    float(X[0, -1]),
                    float(Y[0, -1]),
                    float(Z[0, -1]),
                )
            )

    def _apply_controlled_angles(self, ist_angles: list):
        """Apply computed Istwerte from InnerControlLoop to the view."""
        if len(ist_angles) != 6:
            return
        self._controlled_mode = True
        try:
            previous_signal_state = self._viewModel.blockSignals(True)
            try:
                for i, angle in enumerate(ist_angles):
                    self._viewModel.setAngleParam(i, angle)
            finally:
                self._viewModel.blockSignals(previous_signal_state)

            if hasattr(self, "_armControlView"):
                for i, angle in enumerate(ist_angles):
                    self._armControlView.jointsVal[i].setText(f"{angle:.3f}")

            X, Y, Z, orientation, valid = self._kinematic.forward_kinematic(ist_angles)
            if valid:
                self._ist_tcp_points.append(
                    (float(X[0, -1]), float(Y[0, -1]), float(Z[0, -1]))
                )
                update_plot(X, Y, Z, self._fig, self._ax, orientation,
                            soll_points=self._soll_tcp_points,
                            ist_points=self._ist_tcp_points)
                self.updateCoords(X, Y, Z, orientation)
        finally:
            self._controlled_mode = False

    #Richtige Setup
    def setup(self, mainWindow:QMainWindow):
        robotArmIcon, printIcon, saveIcon, deleteIcon, saveJointsIcon, saveCoordsIcon = self._retrieve_icons()
        self.setupArmControlWindow(mainWindow, robotArmIcon)
        self.setupTitleLabels(mainWindow)
        self._menu = MenuView(mainWindow)
        #self._toolbar = CustomToolBar(mainWindow, self._viewModel, robotArmIcon, printIcon, saveIcon, deleteIcon, saveJointsIcon, saveCoordsIcon)
        self._toolbar = CustomToolBar(
            mainWindow,
            self._viewModel,
            robotArmIcon,
            printIcon,
            saveIcon,
            deleteIcon,
            saveJointsIcon,
            saveCoordsIcon,
            pose_provider=self._get_actual_cartesian_pose,
        )
        self._toolbar.setup()
        self._toolbar.plotValuesButton.clicked.connect(self._open_plot_if_not_exist)
        self._infobar = CustomInfoBar(mainWindow)
        self._infobar.setup()
        self._settingsView = ActionsView(mainWindow)
        mainWindow.statusChanged.connect(self.update_status_bar)
        mainWindow.fileStatusChanged.connect(self.update_file_status_bar)
        mainWindow.kinematicStatusChanged.connect(self.update_kinematic)
        mainWindow.startRobotCalled.connect(self._start_robot)
        mainWindow.world2tcpCalled.connect(self.changeCoordsSystem2TCPCoords)
        mainWindow.tcp2worldCalled.connect(self.changeCoordsSystem2WorldCoords)
        self._armControlView = ArmControlView(mainWindow, self._viewModel)
        self._armControlView.setup()
        self._statusBar = StatusView(mainWindow)
        self.setupParameterLabels(mainWindow)

        # PID-Einstellungs-Dock
        self._control_settings_view = ControlSettingsView()
        ctrl_dock = QDockWidget("Regler-Einstellungen", mainWindow)
        ctrl_dock.setWidget(self._control_settings_view)
        ctrl_dock.setAllowedAreas(Qt.RightDockWidgetArea | Qt.LeftDockWidgetArea)
        mainWindow.addDockWidget(Qt.RightDockWidgetArea, ctrl_dock)

        self._control_settings_view.pid_changed.connect(
            self._inner_control_loop.set_pid_params
        )
        self._control_settings_view.noise_changed.connect(
            self._inner_control_loop.set_noise_enabled
        )
        self._control_settings_view.noise_amplitude_changed.connect(
            self._inner_control_loop.set_noise_amplitude
        )

        # Splines-Einstellungs-Dock
        self._splines_settings_view = SplinesSettingsView()
        sp_dock = QDockWidget("Splines-Einstellungen", mainWindow)
        sp_dock.setWidget(self._splines_settings_view)
        sp_dock.setAllowedAreas(Qt.RightDockWidgetArea | Qt.LeftDockWidgetArea)
        mainWindow.addDockWidget(Qt.RightDockWidgetArea, sp_dock)

        self._splines_settings_view.splines_changed.connect(
            self._inner_control_loop.set_splines_enabled
        )

        # CSV-Log beim Beenden sauber schließen
        app = QtWidgets.QApplication.instance()
        if app:
            app.aboutToQuit.connect(self._inner_control_loop.close)

        self.retranslateUi(mainWindow)
        QtCore.QMetaObject.connectSlotsByName(mainWindow)
        self.plot_angles(0)

    def _retrieve_icons(self):
        robotArmIcon = QtGui.QIcon()
        robotArmIcon.addPixmap(QtGui.QPixmap(":/images/roboticArm.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        printIcon = QtGui.QIcon()
        printIcon.addPixmap(QtGui.QPixmap(":/images/print.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        saveIcon = QtGui.QIcon()
        saveIcon.addPixmap(QtGui.QPixmap(":/images/save.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        deleteIcon = QtGui.QIcon()
        deleteIcon.addPixmap(QtGui.QPixmap(":/images/delete.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        saveAngleIcon = QtGui.QIcon()
        saveAngleIcon.addPixmap(QtGui.QPixmap(":/images/angle.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        saveCoordsIcon = QtGui.QIcon()
        saveCoordsIcon.addPixmap(QtGui.QPixmap(":/images/coord.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)

        return robotArmIcon, printIcon, saveIcon, deleteIcon, saveAngleIcon, saveCoordsIcon

    def setupArmControlWindow(self, mainWindow, robotArmIcon):
        mainWindow.setObjectName("ArmControl")
        mainWindow.setWindowModality(QtCore.Qt.NonModal)
        mainWindow.resize(1200, 600)
        mainWindow.setMaximumSize(QtCore.QSize(16777215, 16777215))
        mainWindow.setWindowIcon(robotArmIcon)
        mainWindow.setWindowOpacity(1.0)
        mainWindow.setAutoFillBackground(False)

    def setupTitleLabels(self, ArmControl):
        font_20 = QtGui.QFont()
        font_20.setFamily("Roboto Slab")
        font_20.setPointSize(20)
        font_20.setBold(False)
        font_20.setWeight(50)

        self.titleLabel = QtWidgets.QLabel(ArmControl)
        self.titleLabel.setGeometry(QtCore.QRect(30, 40, 161, 41))
        self.titleLabel.setFont(font_20)
        self.titleLabel.setObjectName("titleLabel")

        font_10 = QtGui.QFont()
        font_10.setFamily("Roboto Slab")
        font_10.setPointSize(10)
        font_10.setBold(False)
        font_10.setWeight(50)

        self.subtitleLabel = QtWidgets.QLabel(ArmControl)
        self.subtitleLabel.setGeometry(QtCore.QRect(190, 10, 131, 21))
        self.subtitleLabel.setFont(font_10)
        self.subtitleLabel.setObjectName("subtitleLabel")

    
    def setupParameterLabels(self, window):
        font_12 = QtGui.QFont()
        font_12.setFamily("Roboto Slab")
        font_12.setPointSize(12)
        self._armControlView.setupParameterLabels(window, font_12)
 
    def retranslateUi(self, mainWindow):
        translate = QtCore.QCoreApplication.translate
        mainWindow.setWindowTitle(translate("ArmControl", "Arm Control"))
        self.subtitleLabel.setText(translate("ArmControl", "GRO Simulation"))
        self._armControlView.retranslate(translate)

    def plot_coords(self, idx_changed):
        print(f"----------------")

        px,py,pz,rx,ry,rz = self._viewModel.getAllCoordParams()
        px_prev,py_prev,pz_prev,rx_prev,ry_prev,rz_prev = self._viewModel.getAllPrevCoordParams()
        
        coords_new = [px,py,pz,rx,ry,rz]
        coords_old = [px_prev,py_prev,pz_prev,rx_prev,ry_prev,rz_prev]
        deltas = [a - b for a, b in zip(coords_new, coords_old)]

        joints = self._viewModel.getAllAngleParams()

        testCoordinatSystem = False
        if testCoordinatSystem:
            T_target = None
            if self.curCoordsSystem != Coords.WORLD:
                T_target = self._kinematic.getTargetFromTCP(deltas, joints)
            else:
                T_target = self._kinematic.getTargetFromWorld(deltas, joints, True)

            new_coords = self._kinematic.extractCoordsFromT(T_target)
        else:
            new_coords = coords_new

        joint_angles = self._kinematic.inverse_kinematic(new_coords)
        
        print(f"new joints: {joint_angles}")
        X,Y,Z,orientation,valid = self._kinematic.forward_kinematic(joint_angles)
        if valid:
            update_plot(X, Y, Z, self._fig, self._ax, orientation,
                        soll_points=self._soll_tcp_points,
                        ist_points=self._ist_tcp_points)
            self.updateAngles(joint_angles)
        else:
            self._viewModel.undoCoords(idx_changed)
            print(F"TOOD: Error (Coords nicht erreichbar)")
            return False
        return True

    # Update der Winkel im Plot
    def plot_angles(self, idx_changed):
        joints = self._viewModel.getAllAngleParams()
        print(f"thetas: {joints}")
        start_time = time.time()
        X,Y,Z, orientation, valid = self._kinematic.forward_kinematic(joints)

        end_fk_time = time.time()
        print(f"Time fk: {end_fk_time - start_time:.7f}")
        if valid:
            update_plot(X, Y, Z, self._fig, self._ax, orientation,
                        soll_points=self._soll_tcp_points,
                        ist_points=self._ist_tcp_points)
            self.updateCoords(X, Y, Z, orientation)
        else:
            self._viewModel.undoAngles(idx_changed)
            print(F"TOOD: Error (Angles nicht erreichbar)")
            return False
        return True

    def updateAngleParam(self, idx):
        if (idx+1) > nDOF:
            return
        if not self._controlled_mode:
            self._clear_trajectory_markers()
        valid = self.plot_angles(idx)
        if valid:
            value = self._viewModel.getAngleParam(idx)
            self._armControlView.jointsVal[idx].setText(f"{value:.3f}")

    def updateCoordsParam(self, idx):
        if (idx+1) > nDOF:
            return
        if not self._controlled_mode:
            self._clear_trajectory_markers()
        valid = self.plot_coords(idx)
        if valid:
            value = self._viewModel.getCoordsParam(idx)
            self._armControlView.coordsVal[idx].setText(f"{value:.3f}")

    def updateAngles(self, angles: list):
        for i in range(6):
            self._viewModel.setAngleParam(i, angles[i])
            self._armControlView.jointsVal[i].setText(f"{angles[i]:.3f}")

    def updateCoords(self,X,Y,Z,orientation=[0.0, 0.0, 0.0]):
        px = X[0][-1]
        py = Y[0][-1]
        pz = Z[0][-1]
        roll, pitch, yaw = orientation
        coords = [px,py,pz,roll,pitch,yaw]

        if self.curCoordsSystem != Coords.WORLD:
            joints = self._viewModel.getAllAngleParams()
            world_coords = coords
            tcp_coords = self._kinematic.world2tcp(world_coords, joints)
            coords = tcp_coords

        for i in range(6):
            self._viewModel.setCoordsParam(i, coords[i])
            self._armControlView.coordsVal[i].setText(f"{coords[i]:.3f}")

    def changeCoordsSystem2TCPCoords(self):
        if self.curCoordsSystem == Coords.TCP:
            self.update_status_bar("Already TCP-Coords")
            return
        self.curCoordsSystem = Coords.TCP
        self.update_status_bar("Changed Coords: World -> TCP")

        px = self._viewModel.getCoordsParam(CartesianControlIdx.x)
        py = self._viewModel.getCoordsParam(CartesianControlIdx.y)
        pz = self._viewModel.getCoordsParam(CartesianControlIdx.z)
        roll = self._viewModel.getCoordsParam(CartesianControlIdx.roll)
        pitch = self._viewModel.getCoordsParam(CartesianControlIdx.pitch)
        yaw = self._viewModel.getCoordsParam(CartesianControlIdx.yaw)
        coords = [px,py,pz,roll,pitch,yaw]

        d1 = self._viewModel.getAngleParam(JointControlIdx.joint1)
        d2 = self._viewModel.getAngleParam(JointControlIdx.joint2)
        d3 = self._viewModel.getAngleParam(JointControlIdx.joint3)
        d4 = self._viewModel.getAngleParam(JointControlIdx.joint4)
        d5 = self._viewModel.getAngleParam(JointControlIdx.joint5)
        d6 = self._viewModel.getAngleParam(JointControlIdx.joint6)
        angles = [d1,d2,d3,d4,d5,d6]

        coords = self._kinematic.world2tcp(coords, angles)

        for i in range(6):
            self._armControlView.coordsVal[i].setText(f"{coords[i]:.3f}")

    def changeCoordsSystem2WorldCoords(self):
        if self.curCoordsSystem == Coords.WORLD:
            self.update_status_bar("Already World-Coords")
            return
        self.curCoordsSystem = Coords.WORLD
        self.update_status_bar("Changed Coords: TCP -> World")

        px = self._viewModel.getCoordsParam(CartesianControlIdx.x)
        py = self._viewModel.getCoordsParam(CartesianControlIdx.y)
        pz = self._viewModel.getCoordsParam(CartesianControlIdx.z)
        roll = self._viewModel.getCoordsParam(CartesianControlIdx.roll)
        pitch = self._viewModel.getCoordsParam(CartesianControlIdx.pitch)
        yaw = self._viewModel.getCoordsParam(CartesianControlIdx.yaw)
        coords = [px,py,pz,roll,pitch,yaw]

        d1 = self._viewModel.getAngleParam(JointControlIdx.joint1)
        d2 = self._viewModel.getAngleParam(JointControlIdx.joint2)
        d3 = self._viewModel.getAngleParam(JointControlIdx.joint3)
        d4 = self._viewModel.getAngleParam(JointControlIdx.joint4)
        d5 = self._viewModel.getAngleParam(JointControlIdx.joint5)
        d6 = self._viewModel.getAngleParam(JointControlIdx.joint6)
        angles = [d1,d2,d3,d4,d5,d6]

        coords = self._kinematic.tcp2world(coords, angles)

        for i in range(6):
            self._armControlView.coordsVal[i].setText(f"{coords[i]:.3f}")
