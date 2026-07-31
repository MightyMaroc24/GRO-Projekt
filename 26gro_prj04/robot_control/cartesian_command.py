import math
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class CartesianCommand:
    """
    Repräsentiert einen zeitgesteuerten kartesischen Zielpunkt.

    Die Pose wird in der Reihenfolge

        [x, y, z, roll, pitch, yaw]

    gespeichert. Vor dem Einfügen in die Roboterqueue wird diese Pose
    mithilfe der inversen Kinematik in Gelenkwinkel transformiert.

    Attributes:
        execution_time:
            Relative Ausführungszeit in Sekunden seit dem Start der
            Trajektorie.

        pose:
            Kartesische Zielpose in der Reihenfolge
            [x, y, z, roll, pitch, yaw].

        timestamp:
            Optionaler ursprünglicher Zeitstempel aus der CSV-Datei.
            Dieser wird für Logging und Nachvollziehbarkeit gespeichert.

        source_line:
            Zeilennummer des Datensatzes in der CSV-Datei.
    """

    execution_time: float
    pose: List[float]
    timestamp: Optional[str] = None
    source_line: Optional[int] = None

    def __post_init__(self) -> None:
        """
        Validiert Ausführungszeit und kartesische Pose.

        Raises:
            ValueError:
                Falls die Ausführungszeit negativ ist, die Pose nicht
                genau sechs Werte enthält oder ein Wert nicht endlich ist.
        """
        if self.execution_time < 0:
            raise ValueError(
                "execution_time darf nicht negativ sein."
            )

        if len(self.pose) != 6:
            raise ValueError(
                "Eine kartesische Pose muss genau 6 Werte enthalten: "
                "[x, y, z, roll, pitch, yaw]."
            )

        if not all(math.isfinite(value) for value in self.pose):
            raise ValueError(
                "Die kartesische Pose enthält NaN oder unendliche Werte."
            )


