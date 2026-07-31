import csv
from PyQt5.QtCore import QObject, pyqtSignal

from control.pid_controller import PIDController
from control.servo import ServoMotor

class InnerControlLoop(QObject):
    """Unterlagerter, PID-geregelter Regelkreis für alle Gelenkachsen."""

    TIME_FACTOR = 8

    # sim_time [s], Achsindex, Sollwert, Istwert, Stellgröße
    step_computed = pyqtSignal(float, int, float, float, float)

    # Liste der Istwerte aller Achsen nach Abschluss eines äußeren Schritts
    setpoint_processed = pyqtSignal(list)

    def __init__(
        self,
        kp: float = 0.3,        #Startwerte PID
        ki: float = 0.05,
        kd: float = 0.0,
        outer_sample_time: float = 1.0,
        joint_count: int = 6,
    ):
        super().__init__()

        self._joint_count = joint_count
        self._outer_sample_time = outer_sample_time
        self._inner_ta = outer_sample_time / self.TIME_FACTOR
        self._step_counter: int = 0

        # Eine Regelstrecke und ein PID-Regler je Achse
        self._plants: list[ServoMotor] = [
            ServoMotor(idx=i, noise_enabled=False, use_thread=False)
            for i in range(joint_count)
        ]

        self._pids: list[PIDController] = [
            PIDController(
                kp=kp,
                ki=ki,
                kd=kd,
                ta=self._inner_ta,
                output_limits=(-5.0, 5.0),
            )
            for _ in range(joint_count)
        ]
        self._splines_enabled: bool = False

        # Gleitender quadratischer Fehler: 100 Werte pro Achse (50 vor + aktuell + 49 nach)
        # _sq_err_buf: Ringpuffer der letzten 100 quadratischen Fehler je Achse
        # _pending_rows: Log-Zeilen, die noch 49 Zukunftswerte abwarten
        self._sq_err_buf: list[list[float]] = [[] for _ in range(joint_count)]
        self._pending_rows: list[list[tuple]] = [[] for _ in range(joint_count)]


        self._csv_file = None
        self._csv_writer = None
        self._open_csv()

    # ------------------------------------------------------------------
    # CSV-Logging
    # ------------------------------------------------------------------

    def _open_csv(self) -> None:
        filename = f"control_log.csv"
        self._csv_file = open(filename, "w", newline="", encoding="utf-8")
        self._csv_writer = csv.writer(self._csv_file, delimiter=";")
        self._csv_writer.writerow(["step_k", "axis", "soll", "ist", "stellgr", "fehler", "akkquadfehler"])

    # ------------------------------------------------------------------
    # Hauptschnittstelle — wird an RobotControlSystem.command_executed
    # angeschlossen
    # ------------------------------------------------------------------

    def process_command(self, command) -> None:
        """
        Verarbeitet einen Gelenkbefehl mit TIME_FACTOR inneren PID-Schritten.

        Args:
            command: JointCommand mit ``joint_angles`` (Liste von 6 Sollwinkeln).
        """
        soll_angles = command.joint_angles

        # Istwerte vor dem ersten inneren Schritt lesen
        ist_angles = [p.read_angle() for p in self._plants]

        for inner_k in range(self.TIME_FACTOR):
            sim_t = (
                self._step_counter * self._outer_sample_time
                + inner_k * self._inner_ta
            )
            next_ist: list[float] = []

            for ax in range(self._joint_count):
                soll = soll_angles[ax]
                ist = ist_angles[ax]

                # PID-Schritt
                u = self._pids[ax].step(soll, ist)
                fehler = soll - ist

                # Regelstrecken-Schritt
                ist_new = self._plants[ax].step(u)  #_plants[] sind die Strecken pro DOF
                next_ist.append(ist_new)

                self.step_computed.emit(sim_t, ax, soll, ist_new, u)

                # Akkumulierter Quadratischer Fehler - Ringpuffer: neuen quadratischen Fehler eintragen, ältesten herausnehmen
                buf = self._sq_err_buf[ax]
                buf.append(fehler * fehler)
                if len(buf) > 100:
                    buf.pop(0)

                # Log-Zeile einreihen – wird erst nach 49 weiteren Werten geschrieben
                self._pending_rows[ax].append((sim_t, ax, soll, ist_new, u, fehler))

                # Sobald 49 Zukunftswerte vorliegen, älteste Zeile mit fertigem MSE schreiben
                if len(self._pending_rows[ax]) > 49:
                    p_t, p_ax, p_soll, p_ist, p_u, p_fehler = self._pending_rows[ax].pop(0)
                    akk = sum(buf) / len(buf)   #aktuellen buffer nehmen als grundlage
                    if self._csv_writer:
                        self._csv_writer.writerow([
                            f"{p_t:.4f}",
                            p_ax,
                            f"{p_soll:.6f}",
                            f"{p_ist:.6f}",
                            f"{p_u:.6f}",
                            f"{p_fehler:.6f}",
                            f"{akk:.6f}",
                        ])

            ist_angles = next_ist

        self._step_counter += 1

        if self._csv_file:
            self._csv_file.flush()

        self.setpoint_processed.emit(ist_angles) # einmal, mit dem letzten ist_angles visualisieren

    # ------------------------------------------------------------------
    # Laufzeit-Konfiguration
    # ------------------------------------------------------------------

    def set_pid_params(self, kp: float, ki: float, kd: float) -> None:
        """Aktualisiert PID-Parameter aller Achsen und setzt Integratoren zurück."""
        for pid in self._pids:
            pid.kp = kp
            pid.ki = ki
            pid.kd = kd
            pid.reset()

    def set_noise_enabled(self, enabled: bool) -> None:
        """Aktiviert oder deaktiviert Rauschen der Regelstrecken aller Achsen."""
        for plant in self._plants:
            plant.noise_enabled = enabled

    def set_noise_amplitude(self, amplitude: float) -> None:
        """Setzt die Rauschstärke (Standardabweichung) aller Regelstrecken."""
        for plant in self._plants:
            plant.noise_amplitude = amplitude

    def set_splines_enabled(self, enabled: bool) -> None:
        """Aktiviert oder deaktiviert Spline-Interpolation der CSV-Pfadpunkte."""
        self._splines_enabled = enabled

    def is_splines_enabled(self) -> bool:
        """Gibt zurück ob Spline-Interpolation aktiv ist."""
        return self._splines_enabled

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def reset(self) -> None:
        """Setzt Regler und Strecken aller Achsen sowie den Schrittzähler zurück."""
        for plant in self._plants:
            plant.reset()
        for pid in self._pids:
            pid.reset()
        self._step_counter = 0
        for ax in range(self._joint_count):
            self._sq_err_buf[ax].clear()
            self._pending_rows[ax].clear()

    def close(self) -> None:
        """Schreibt verbleibende Pufferzeilen und schließt die CSV-Logdatei."""
        if self._csv_writer:
            for ax in range(self._joint_count):
                buf = self._sq_err_buf[ax]
                akk = sum(buf) / len(buf) if buf else 0.0
                for p_t, p_ax, p_soll, p_ist, p_u, p_fehler in self._pending_rows[ax]:
                    self._csv_writer.writerow([
                        f"{p_t:.4f}",
                        p_ax,
                        f"{p_soll:.6f}",
                        f"{p_ist:.6f}",
                        f"{p_u:.6f}",
                        f"{p_fehler:.6f}",
                        f"{akk:.6f}",
                    ])
                self._pending_rows[ax].clear()
        if self._csv_file:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None
