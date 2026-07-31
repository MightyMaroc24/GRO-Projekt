"""
Diskreter PID-Regler für den unterlagerten Regelkreis.

Stellgröße:

    u[k] = Kp * e[k] + Ki * Ta * sum(e[0..k]) + Kd / Ta * (e[k] - e[k-1])

mit e[k] = Sollwert - Istwert. Eine einfache Anti-Windup-Begrenzung
(Clamping der Stellgröße + Rücknahme des I-Anteils) kann optional über
``output_limits`` aktiviert werden.
"""

from typing import Optional, Tuple


class PIDController:
    """Diskreter PID-Regler mit fester Abtastzeit ``ta``."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        ta: float,
        output_limits: Optional[Tuple[float, float]] = None,
    ):
        if ta <= 0:
            raise ValueError("ta (Abtastzeit) muss größer als 0 sein.")

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.ta = ta
        self.output_limits = output_limits

        self._integral = 0.0
        self._prev_error = 0.0
        self._first_step = True

    def reset(self) -> None:
        """Setzt den internen Reglerzustand (I-Anteil, letzter Fehler) zurück."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._first_step = True

    def step(self, soll: float, ist: float) -> float:
        """
        Berechnet die Stellgröße für einen Abtastschritt.

        Args:
            soll: Sollwert (Führungsgröße) der Achse.
            ist:  Aktuell gemessener/simulierter Istwert der Achse.

        Returns:
            Die neue Stellgröße ``u[k]``.
        """
        error = soll - ist

        # I-Anteil (Rechteck-Integration)
        self._integral += error * self.ta

        # D-Anteil: im ersten Schritt noch kein Vorgängerfehler vorhanden
        derivative = 0.0 if self._first_step else (error - self._prev_error) / self.ta
        self._first_step = False

        output = self.kp * error + self.ki * self._integral + self.kd * derivative

        if self.output_limits is not None:
            lower, upper = self.output_limits
            if output > upper:
                output = upper
                self._integral -= error * self.ta  # Anti-Windup
            elif output < lower:
                output = lower
                self._integral -= error * self.ta  # Anti-Windup

        self._prev_error = error    #Katie TODO log
        return output
