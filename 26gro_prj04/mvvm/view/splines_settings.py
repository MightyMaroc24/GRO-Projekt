import numpy as np
from scipy.interpolate import CubicSpline

from PyQt5.QtWidgets import (
    QWidget, QCheckBox, QVBoxLayout, QHBoxLayout,
    QPushButton, QGroupBox, QComboBox, QLabel,
    QSpinBox,
)
from PyQt5.QtCore import pyqtSignal
import matplotlib
matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure


class SplinePlotWindow(QWidget):
    """Separates Fenster: zeigt Theta/Velocity/Acceleration eines Gelenks."""

    def __init__(self, times, angles_matrix, parent=None):
        """
        times          : 1-D array, Original-Zeitstempel aus CSV
        angles_matrix  : (N, 6) array, Gelenkwinkel aus CSV
        """
        super().__init__(parent)
        self.setWindowTitle("Spline-Analyse")
        self.resize(700, 550)

        self._times = times
        self._angles = angles_matrix          # (N, 6)
        self._splines = [
            CubicSpline(times, angles_matrix[:, i]) for i in range(6)
        ]

        layout = QVBoxLayout(self)

        # Joint-Auswahl
        top = QHBoxLayout()
        top.addWidget(QLabel("Gelenk:"))
        self._combo = QComboBox()
        for i in range(6):
            self._combo.addItem(f"Joint {i+1}")
        self._combo.currentIndexChanged.connect(self._update_plot)
        top.addWidget(self._combo)
        top.addStretch()
        layout.addLayout(top)

        # Matplotlib-Canvas
        self._fig = Figure(tight_layout=True)
        self._canvas = FigureCanvas(self._fig)
        layout.addWidget(self._canvas)

        self._update_plot(0)

    def _update_plot(self, joint_idx: int) -> None:
        t_fine = np.linspace(self._times[0], self._times[-1], 500)
        cs = self._splines[joint_idx]

        theta = cs(t_fine)
        vel   = cs(t_fine, 1)
        acc   = cs(t_fine, 2)

        self._fig.clear()
        ax1, ax2, ax3 = self._fig.subplots(3, 1, sharex=True)

        ax1.plot(t_fine, theta)
        ax1.set_ylabel("Theta")
        ax1.set_title(f"DOF {joint_idx+1} (Scipy)")

        ax2.plot(t_fine, vel)
        ax2.set_ylabel("Velocity")

        ax3.plot(t_fine, acc)
        ax3.set_ylabel("Acceleration")
        ax3.set_xlabel("Time")

        self._canvas.draw()


class Spline3DPlotWindow(QWidget):
    """3D-Ansicht der kartesischen Splinebahn mit Stride-Filter."""

    def __init__(self, cartesian_commands, stride: int = 1, parent=None):
        super().__init__(parent)
        self.setWindowTitle("3D Splinebahn")
        self.resize(750, 600)

        self._commands = cartesian_commands
        self._stride = stride

        layout = QVBoxLayout(self)

        # Stride-Steuerung
        top = QHBoxLayout()
        top.addWidget(QLabel("Nur jeden n-ten Punkt fahren/zeichnen:"))
        self._stride_spin = QSpinBox()
        self._stride_spin.setMinimum(1)
        self._stride_spin.setMaximum(50)
        self._stride_spin.setValue(stride)
        self._stride_spin.setSuffix("-ten Punkt")
        top.addWidget(self._stride_spin)
        btn_refresh = QPushButton("Aktualisieren")
        btn_refresh.clicked.connect(self._update_plot)
        top.addWidget(btn_refresh)
        top.addStretch()
        layout.addLayout(top)

        # Matplotlib 3D-Canvas
        self._fig = Figure(tight_layout=True)
        self._canvas = FigureCanvas(self._fig)
        layout.addWidget(self._canvas)

        self._update_plot()

    def get_stride(self) -> int:
        return self._stride_spin.value()

    def _update_plot(self) -> None:
        if not self._commands or len(self._commands) < 2:
            return

        stride = self._stride_spin.value()
        self._stride = stride

        # Alle Stützstellen aus den CartesianCommands
        all_times = np.array([c.execution_time for c in self._commands])
        all_xyz = np.array([c.pose[:3] for c in self._commands])

        # Vollständiger Spline über alle Stützstellen
        cs = CubicSpline(all_times, all_xyz, axis=0)
        t_fine = np.linspace(all_times[0], all_times[-1], 500)
        path_full = cs(t_fine)

        # Stride-gefilterte Stützstellen
        strided_cmds = self._commands[::stride]
        strided_times = np.array([c.execution_time for c in strided_cmds])
        strided_xyz = np.array([c.pose[:3] for c in strided_cmds])

        # Spline nur durch gefilterte Punkte
        path_strided = None
        if len(strided_cmds) >= 2:
            cs_strided = CubicSpline(strided_times, strided_xyz, axis=0)
            t_strided = np.linspace(strided_times[0], strided_times[-1], 300)
            path_strided = cs_strided(t_strided)

        self._fig.clear()
        ax = self._fig.add_subplot(111, projection="3d")

        # Vollständige Bahn (grau, dünn)
        ax.plot(
            path_full[:, 0], path_full[:, 1], path_full[:, 2],
            color="lightgray", linewidth=1.2, label="Alle Stützstellen"
        )

        # Alle Stützstellen (klein, grau)
        ax.scatter(
            all_xyz[:, 0], all_xyz[:, 1], all_xyz[:, 2],
            color="gray", s=20, alpha=0.5
        )

        # Stride-Bahn
        if path_strided is not None:
            ax.plot(
                path_strided[:, 0], path_strided[:, 1], path_strided[:, 2],
                color="blue", linewidth=2.2,
                label=f"Stride={stride} (gefahrene Bahn)"
            )
            ax.scatter(
                strided_xyz[:, 0], strided_xyz[:, 1], strided_xyz[:, 2],
                color="red", s=60, zorder=5, label="Gefahrene Stützstellen"
            )

        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        ax.set_title(
            f"3D Splinebahn — {len(strided_cmds)} von {len(self._commands)} "
            f"Punkten (Stride={stride})"
        )
        ax.legend(fontsize=9)
        self._canvas.draw()


class SplinesSettingsView(QWidget):
    splines_changed = pyqtSignal(bool)
    # Signal: stride hat sich geändert → (stride: int)
    stride_changed = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._plot_window = None
        self._plot_3d_window = None
        self._last_commands = None       # JointCommands (für Gelenk-Plot)
        self._cartesian_commands = None  # CartesianCommands (für 3D-Plot)
        self._splines_active = False  # erst nach "Übernehmen" aktiv
        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        group = QGroupBox("Splines")
        layout = QVBoxLayout()
        layout.setSpacing(6)

        self._splines_cb = QCheckBox("Splines aktivieren")
        layout.addWidget(self._splines_cb)
        layout.addSpacing(4)

        # Stride-Auswahl
        stride_row = QHBoxLayout()
        stride_row.addWidget(QLabel("Jeden n-ten Punkt fahren:"))
        self._stride_combo = QComboBox()
        for val in [1, 3, 5, 8, 11, 15, 20]:
            self._stride_combo.addItem(f"Jeden {val}. Punkt" if val > 1 else "Jeden Punkt (alle)", val)
        stride_row.addWidget(self._stride_combo)
        layout.addLayout(stride_row)
        layout.addSpacing(4)

        btn = QPushButton("Übernehmen")
        btn.clicked.connect(self._apply)
        layout.addWidget(btn)

        self._plot_btn = QPushButton("Spline-Plot anzeigen (Gelenke)")
        self._plot_btn.clicked.connect(self._show_plot)
        self._plot_btn.setEnabled(False)
        layout.addWidget(self._plot_btn)

        self._plot_3d_btn = QPushButton("3D Splinebahn anzeigen")
        self._plot_3d_btn.clicked.connect(self._show_3d_plot)
        self._plot_3d_btn.setEnabled(False)
        layout.addWidget(self._plot_3d_btn)

        group.setLayout(layout)
        root.addWidget(group)
        root.addStretch()

    def _apply(self) -> None:
        self._splines_active = self._splines_cb.isChecked()
        self.splines_changed.emit(self._splines_active)
        has = self._last_commands is not None and len(self._last_commands) >= 2
        self._plot_btn.setEnabled(self._splines_active and has)
        self._plot_3d_btn.setEnabled(has)
        stride = self._stride_combo.currentData()
        self.stride_changed.emit(stride)

    def get_stride(self) -> int:
        """Gibt den aktuell gewählten Stride-Wert zurück."""
        return self._stride_combo.currentData() or 1

    def set_commands(self, commands, cartesian_commands=None) -> None:
        """commands: JointCommands für Gelenk-Plot. cartesian_commands: für 3D-Plot."""
        self._last_commands = commands
        self._cartesian_commands = cartesian_commands if cartesian_commands is not None else commands
        has = commands is not None and len(commands) >= 2
        self._plot_btn.setEnabled(self._splines_active and has)
        self._plot_3d_btn.setEnabled(has)

    def _show_plot(self) -> None:
        if not self._last_commands or len(self._last_commands) < 2:
            return
        times  = np.array([c.execution_time for c in self._last_commands])
        angles = np.array([c.joint_angles   for c in self._last_commands])
        self._plot_window = SplinePlotWindow(times, angles)
        self._plot_window.show()

    def _show_3d_plot(self) -> None:
        if not self._cartesian_commands or len(self._cartesian_commands) < 2:
            return
        stride = self.get_stride()
        self._plot_3d_window = Spline3DPlotWindow(
            self._cartesian_commands, stride=stride
        )
        self._plot_3d_window.show()

    def is_splines_enabled(self) -> bool:
        return self._splines_active
