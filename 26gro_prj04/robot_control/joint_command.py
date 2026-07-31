import math
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class JointCommand:
    """
    Repräsentiert einen zeitgesteuerten Gelenkbefehl.

    Das Objekt wird nach der inversen Kinematik erzeugt und anschließend
    in das RobotControlSystem eingefügt.

    Attributes:
        execution_time:
            Relative Ausführungszeit in Sekunden seit dem Start.

        joint_angles:
            Gelenkwinkel in der Reihenfolge
            [q1, q2, q3, q4, q5, q6].

        outer_sample_time:
            Zeitintervall bis zum nächsten äußeren Sollwert. Der
            unterlagerte Regelkreis teilt dieses Intervall durch den
            Zeitfaktor 8.

        cartesian_pose:
            Ursprüngliche kartesische Zielpose. Sie wird für Logging und
            die Solltrajektorie gespeichert.

        source_timestamp:
            Optionaler ursprünglicher Zeitstempel aus der CSV-Datei.

        source_line:
            Zeilennummer des ursprünglichen CSV-Datensatzes.
    """

    execution_time: float
    joint_angles: List[float]
    outer_sample_time: Optional[float] = None
    cartesian_pose: Optional[List[float]] = None
    source_timestamp: Optional[str] = None
    source_line: Optional[int] = None

    def __post_init__(self) -> None:
        """
        Validiert den Gelenkbefehl nach seiner Erzeugung.

        Raises:
            ValueError:
                Falls Ausführungszeit, Winkel, Abtastzeit oder
                kartesische Pose ungültig sind.
        """
        if self.execution_time < 0:
            raise ValueError(
                "execution_time darf nicht negativ sein."
            )

        if len(self.joint_angles) != 6:
            raise ValueError(
                "Ein Gelenkbefehl muss genau 6 Winkel enthalten."
            )

        if not all(
            math.isfinite(value)
            for value in self.joint_angles
        ):
            raise ValueError(
                "Der Gelenkbefehl enthält NaN oder unendliche Werte."
            )

        if (
            self.outer_sample_time is not None
            and self.outer_sample_time <= 0
        ):
            raise ValueError(
                "outer_sample_time muss größer als 0 sein."
            )

        if (
            self.cartesian_pose is not None
            and len(self.cartesian_pose) != 6
        ):
            raise ValueError(
                "cartesian_pose muss genau 6 Werte enthalten."
            )
