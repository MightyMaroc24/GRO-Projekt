"""
Kontinuierliche inverse Kinematik für einen 3-DOF-SCARA.

Die kompilierte .so-Datei bleibt unverändert. Dieses Modul berechnet
außerhalb der .so beide analytischen IK-Lösungen und wählt für jeden
Trajektorienpunkt die zum vorherigen Gelenkzustand passendste Lösung.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence


LEFTY = "LEFTY"
RIGHTY = "RIGHTY"


@dataclass(frozen=True)
class IKSolution:
    """Eine mögliche Gelenkwinkellösung der inversen Kinematik."""

    branch: str
    joint_angles: List[float]


@dataclass(frozen=True)
class IKSelection:
    """Ergebnis der stetigen Auswahl zwischen beiden IK-Lösungen."""

    selected: IKSolution
    lefty: IKSolution
    righty: IKSolution
    distances: Dict[str, float]


def _wrap_to_pi(angle: float) -> float:
    """Normalisiert einen Winkel auf den Bereich [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _nearest_equivalent_angle(
    angle: float,
    reference: float,
) -> float:
    """
    Liefert die zu ``angle`` äquivalente Darstellung, die dem
    Referenzwinkel am nächsten liegt.
    """
    return reference + _wrap_to_pi(angle - reference)


def _joint_distance(
    candidate: Sequence[float],
    previous: Sequence[float],
) -> float:
    """
    Berechnet den Abstand zweier Gelenkzustände.

    q1 ist beim verwendeten 3-DOF-SCARA die translatorische Z-Achse.
    q2 und q3 sind Rotationsachsen und werden deshalb zyklisch bewertet.
    """
    if len(candidate) < 3 or len(previous) < 3:
        raise ValueError(
            "Für die Abstandsmessung werden mindestens drei Gelenke benötigt."
        )

    delta_q1 = candidate[0] - previous[0]
    delta_q2 = _wrap_to_pi(candidate[1] - previous[1])
    delta_q3 = _wrap_to_pi(candidate[2] - previous[2])

    return math.sqrt(
        delta_q1 * delta_q1
        + delta_q2 * delta_q2
        + delta_q3 * delta_q3
    )


def calculate_scara_solutions(
    pose: Sequence[float],
    link_1: float = 0.7,
    link_2: float = 0.7,
    tolerance: float = 1e-6,
) -> tuple[IKSolution, IKSolution]:
    """
    Berechnet beide analytischen IK-Lösungen eines 3-DOF-SCARA.

    Erwartete Pose:
        [x, y, z, roll, pitch, yaw]

    Gelenkreihenfolge:
        [q1, q2, q3, q4, q5, q6]

    Dabei ist:
        q1 = translatorische Z-Achse
        q2 = Schulterwinkel
        q3 = Ellbogenwinkel
        q4 bis q6 = 0, da die 3-DOF-Kinematik keine Orientierung regelt

    Args:
        pose:
            Kartesische Zielpose.

        link_1:
            Länge des ersten planaren Arms.

        link_2:
            Länge des zweiten planaren Arms.

        tolerance:
            Numerische Toleranz bei der Erreichbarkeitsprüfung.

    Returns:
        Tupel aus LEFTY- und RIGHTY-Lösung.

    Raises:
        ValueError:
            Falls die Pose ungültig oder der Punkt nicht erreichbar ist.
    """
    if len(pose) != 6:
        raise ValueError(
            "Die kartesische Pose muss genau 6 Werte enthalten: "
            "[x, y, z, roll, pitch, yaw]."
        )

    x, y, z, roll, pitch, yaw = [
        float(value)
        for value in pose
    ]

    if not all(
        math.isfinite(value)
        for value in (x, y, z, roll, pitch, yaw)
    ):
        raise ValueError(
            "Die kartesische Pose enthält NaN oder unendliche Werte."
        )

    if link_1 <= 0.0 or link_2 <= 0.0:
        raise ValueError(
            "Die Armlängen müssen größer als 0 sein."
        )

    if any(
        abs(value) > tolerance
        for value in (roll, pitch, yaw)
    ):
        raise ValueError(
            "Die 3-DOF-SCARA-Kinematik verarbeitet nur Positionen. "
            "Roll, Pitch und Yaw müssen 0 sein."
        )

    max_reach = link_1 + link_2
    min_reach = abs(link_1 - link_2)

    radius_squared = x * x + y * y
    radius = math.sqrt(radius_squared)

    # Überschwinger der Spline-Interpolation radial auf den Arbeitsraumrand
    # klemmen, statt die gesamte Trajektorienberechnung abzubrechen.
    if radius > max_reach:
        scale = max_reach / radius
        x *= scale
        y *= scale
        radius_squared = x * x + y * y
    elif radius < min_reach and radius > tolerance:
        scale = min_reach / radius
        x *= scale
        y *= scale
        radius_squared = x * x + y * y

    cos_q3 = (
        radius_squared
        - link_1 * link_1
        - link_2 * link_2
    ) / (2.0 * link_1 * link_2)

    # Rundungsfehler direkt an der Arbeitsraumgrenze abfangen.
    cos_q3 = max(-1.0, min(1.0, cos_q3))

    q3_lefty = -math.acos(cos_q3)
    q3_righty = math.acos(cos_q3)

    def calculate_q2(q3: float) -> float:
        return math.atan2(y, x) - math.atan2(
            link_2 * math.sin(q3),
            link_1 + link_2 * math.cos(q3),
        )

    q2_lefty = calculate_q2(q3_lefty)
    q2_righty = calculate_q2(q3_righty)

    lefty = IKSolution(
        branch=LEFTY,
        joint_angles=[
            z,
            q2_lefty,
            q3_lefty,
            0.0,
            0.0,
            0.0,
        ],
    )

    righty = IKSolution(
        branch=RIGHTY,
        joint_angles=[
            z,
            q2_righty,
            q3_righty,
            0.0,
            0.0,
            0.0,
        ],
    )

    return lefty, righty


class ContinuousScaraIK:
    """
    Zustandsbehaftete Auswahl einer stetigen SCARA-IK-Lösung.

    Beim ersten Punkt wird der bevorzugte Lösungszweig verwendet.
    Ab dem zweiten Punkt wird diejenige Lösung gewählt, deren
    Gelenkzustand dem zuletzt gewählten Zustand am nächsten liegt.
    """

    def __init__(
        self,
        link_1: float = 0.7,
        link_2: float = 0.7,
        preferred_branch: str = LEFTY,
    ) -> None:
        if preferred_branch not in (LEFTY, RIGHTY):
            raise ValueError(
                "preferred_branch muss 'LEFTY' oder 'RIGHTY' sein."
            )

        self._link_1 = float(link_1)
        self._link_2 = float(link_2)
        self._preferred_branch = preferred_branch
        self._previous_angles: Optional[List[float]] = None

    def reset(
        self,
        initial_joint_angles: Optional[Sequence[float]] = None,
    ) -> None:
        """
        Setzt den gespeicherten Gelenkzustand zurück.

        Optional kann ein aktueller Roboterzustand als Startreferenz
        übergeben werden.
        """
        if initial_joint_angles is None:
            self._previous_angles = None
            return

        if len(initial_joint_angles) != 6:
            raise ValueError(
                "initial_joint_angles muss genau 6 Werte enthalten."
            )

        self._previous_angles = [
            float(value)
            for value in initial_joint_angles
        ]

    def solve(
        self,
        pose: Sequence[float],
    ) -> IKSelection:
        """
        Berechnet beide IK-Lösungen und wählt eine stetige Lösung aus.
        """
        lefty, righty = calculate_scara_solutions(
            pose=pose,
            link_1=self._link_1,
            link_2=self._link_2,
        )

        if self._previous_angles is None:
            selected = (
                lefty
                if self._preferred_branch == LEFTY
                else righty
            )

            distances = {
                LEFTY: 0.0 if selected.branch == LEFTY else math.inf,
                RIGHTY: 0.0 if selected.branch == RIGHTY else math.inf,
            }

        else:
            lefty_distance = _joint_distance(
                lefty.joint_angles,
                self._previous_angles,
            )

            righty_distance = _joint_distance(
                righty.joint_angles,
                self._previous_angles,
            )

            distances = {
                LEFTY: lefty_distance,
                RIGHTY: righty_distance,
            }

            selected = (
                lefty
                if lefty_distance <= righty_distance
                else righty
            )

        selected_angles = list(selected.joint_angles)

        # q2 und q3 auf die zum vorherigen Zustand nächstgelegene
        # 2*pi-äquivalente Darstellung bringen.
        if self._previous_angles is not None:
            selected_angles[1] = _nearest_equivalent_angle(
                selected_angles[1],
                self._previous_angles[1],
            )

            selected_angles[2] = _nearest_equivalent_angle(
                selected_angles[2],
                self._previous_angles[2],
            )

        selected = IKSolution(
            branch=selected.branch,
            joint_angles=selected_angles,
        )

        self._previous_angles = list(selected_angles)

        return IKSelection(
            selected=selected,
            lefty=lefty,
            righty=righty,
            distances=distances,
        )
