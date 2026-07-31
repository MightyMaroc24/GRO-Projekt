from PyQt5.QtWidgets import (
    QWidget,
    QLabel,
    QDoubleSpinBox,
    QSlider,
    QCheckBox,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QGroupBox,
    QMessageBox,
)
from PyQt5.QtCore import pyqtSignal, Qt

from control.ziegler_nichols import ziegler_nichols_tuning
from mvvm.view.bode_diagram import BodeDiagramWindow


class ControlSettingsView(QWidget):
    """Settings panel for tuning the inner PID control loop at runtime."""

    # Emitted when the user clicks "Übernehmen"
    pid_changed = pyqtSignal(float, float, float)   # kp, ki, kd
    noise_changed = pyqtSignal(bool)
    noise_amplitude_changed = pyqtSignal(float)

    def __init__(self, inner_ta: float = 0.125, parent=None):
        super().__init__(parent)
        self._inner_ta = inner_ta
        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)

        group = QGroupBox("PID Regelparameter")
        layout = QVBoxLayout()
        layout.setSpacing(6)

        params = [
            ("Kp:", "_kp_spin", 0.3,  0.001, 0.001),
            ("Ki:", "_ki_spin", 0.05, 0.001, 0.001),
            ("Kd:", "_kd_spin", 0.0,  0.001, 0.001),
        ]

        for label_text, attr, default, step, decimals_step in params:
            row = QHBoxLayout()
            lbl = QLabel(label_text)
            lbl.setFixedWidth(24)
            row.addWidget(lbl)

            spin = QDoubleSpinBox()
            spin.setRange(0.0, 200.0)
            spin.setDecimals(4)
            spin.setSingleStep(step)
            spin.setValue(default)
            spin.setFixedWidth(100)
            row.addWidget(spin)
            row.addStretch()
            setattr(self, attr, spin)
            layout.addLayout(row)

        layout.addSpacing(4)

        self._noise_cb = QCheckBox("Rauschen aktivieren")
        layout.addWidget(self._noise_cb)

        layout.addSpacing(4)

        noise_amp_row = QHBoxLayout()
        noise_amp_lbl = QLabel("Stärke:")
        noise_amp_lbl.setFixedWidth(48)
        noise_amp_row.addWidget(noise_amp_lbl)

        self._noise_slider = QSlider(Qt.Horizontal)
        #Rauschen slider und max werte
        self._noise_slider.setRange(0, 100)   # 0.00 … 0.10 (Schritt 0.001)
        self._noise_slider.setValue(10)        # default 0.01
        self._noise_slider.setToolTip("Rauschstärke (Standardabweichung)")
        noise_amp_row.addWidget(self._noise_slider)

        self._noise_amp_val_lbl = QLabel("0.010")
        self._noise_amp_val_lbl.setFixedWidth(40)
        noise_amp_row.addWidget(self._noise_amp_val_lbl)

        self._noise_slider.valueChanged.connect(self._on_noise_slider_changed)
        layout.addLayout(noise_amp_row)

        layout.addSpacing(8)

        zn_btn = QPushButton("ZN-Autotuning")
        zn_btn.setToolTip(
            "Ziegler-Nichols-Bisektion ausführen und K_crit / T_crit berechnen.\n"
            "Die ermittelten Kp, Ki, Kd werden automatisch eingetragen."
        )
        zn_btn.clicked.connect(self._run_zn_tuning)
        layout.addWidget(zn_btn)

        layout.addSpacing(4)

        btn = QPushButton("Übernehmen")
        btn.setToolTip("PID-Parameter und Rauschen auf den Regelkreis anwenden")
        btn.clicked.connect(self._apply)
        layout.addWidget(btn)

        layout.addSpacing(4)

        bode_btn = QPushButton("Bode-Diagramm anzeigen")
        bode_btn.setToolTip("Frequenzgang von Regler, Strecke und offenem Kreis anzeigen")
        bode_btn.clicked.connect(self._open_bode)
        layout.addWidget(bode_btn)

        group.setLayout(layout)
        root.addWidget(group)
        root.addStretch()

        self._bode_window = None

    def _on_noise_slider_changed(self, value: int) -> None:
        amp = value / 1000.0
        self._noise_amp_val_lbl.setText(f"{amp:.3f}")

    def _run_zn_tuning(self) -> None:
        """Run ZN bisection, fill spinboxes, and immediately apply the result."""
        try:
            params = ziegler_nichols_tuning(ta=self._inner_ta)
        except Exception as exc:
            QMessageBox.warning(self, "ZN-Autotuning fehlgeschlagen", str(exc))
            return

        self._kp_spin.setValue(round(params.kp, 4))
        self._ki_spin.setValue(round(params.ki, 4))
        self._kd_spin.setValue(round(params.kd, 4))
        self._apply()

    def _open_bode(self) -> None:
        if self._bode_window is None or not self._bode_window.isVisible():
            self._bode_window = BodeDiagramWindow(
                kp=self._kp_spin.value(),
                ki=self._ki_spin.value(),
                kd=self._kd_spin.value(),
                ta=self._inner_ta,
                parent=self,
            )
        self._bode_window.show()
        self._bode_window.raise_()

    def _apply(self) -> None:
        self.pid_changed.emit(
            self._kp_spin.value(),
            self._ki_spin.value(),
            self._kd_spin.value(),
        )
        self.noise_changed.emit(self._noise_cb.isChecked())
        self.noise_amplitude_changed.emit(self._noise_slider.value() / 1000.0)

    # ------------------------------------------------------------------
    # Read-back helpers
    # ------------------------------------------------------------------

    def kp(self) -> float:
        return self._kp_spin.value()

    def ki(self) -> float:
        return self._ki_spin.value()

    def kd(self) -> float:
        return self._kd_spin.value()

    def is_noise_enabled(self) -> bool:
        return self._noise_cb.isChecked()

    def noise_amplitude(self) -> float:
        return self._noise_slider.value() / 1000.0
