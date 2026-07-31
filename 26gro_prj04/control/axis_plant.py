from dataclasses import dataclass


@dataclass
class AxisPlant:
    """Diskretes Streckenmodell einer einzelnen Roboter-Achse.
        Kopie der Servo.py Strecke für das ZN Autotuning (ohne Rauschen)
    """

    position: float = 0.0
    _prev_stellgr: float = 0.0
    _prev_prev_stellgr: float = 0.0

    def step(self, stellgr: float) -> float:
        """
        Berechnet den neuen Istwert für eine Abtastperiode.

        Args:
            stellgr: Aktuelle Stellgröße (Reglerausgang) für diesen Schritt.

        Returns:
            Der neue Istwert der Achse.
        """
        ist_position = (
            stellgr
            + 0.5 * self._prev_stellgr
            + 0.25 * self._prev_prev_stellgr
        )

        self._prev_prev_stellgr = self._prev_stellgr
        self._prev_stellgr = stellgr
        self.position = ist_position

        return ist_position

    def reset(self, position: float = 0.0) -> None:
        """Setzt die Strecke (Istwert + Stellgrößen-Historie) zurück."""
        self.position = position
        self._prev_stellgr = 0.0
        self._prev_prev_stellgr = 0.0
