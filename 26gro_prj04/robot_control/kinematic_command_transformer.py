"""
Transformation kartesischer CSV-Befehle in stetige Gelenkbefehle.

Die inverse Kinematik wird außerhalb der kompilierten .so-Datei
berechnet. Die vorhandene .so wird ausschließlich für die
Vorwärtskinematik und die Rückprüfung verwendet.
"""

from __future__ import annotations

import logging
import math
from pathlib import Path
from typing import Iterable, List, Optional

from robot_control.cartesian_command import CartesianCommand
from robot_control.joint_command import JointCommand
from robot_control.scara_continuous_ik import ContinuousScaraIK


def _create_transform_logger(
    log_path: str,
) -> logging.Logger:
    """Erstellt den Logger für die Kinematiktransformation."""
    absolute_path = str(Path(log_path).resolve())
    logger_name = f"kinematic_transform:{absolute_path}"

    logger = logging.getLogger(logger_name)
    logger.setLevel(logging.INFO)
    logger.propagate = False

    if not logger.handlers:
        handler = logging.FileHandler(
            absolute_path,
            mode="a",
            encoding="utf-8",
        )

        handler.setFormatter(
            logging.Formatter(
                "%(asctime)s | %(levelname)s | %(message)s"
            )
        )

        logger.addHandler(handler)

    return logger


def transform_cartesian_commands(
    cartesian_commands: Iterable[CartesianCommand],
    kinematic,
    log_path: str = "kinematic_transform.log",
    max_position_error: Optional[float] = 0.01,
    default_outer_sample_time: float = 1.0,
    link_1: float = 0.7,
    link_2: float = 0.7,
    preferred_branch: str = "LEFTY",
) -> List[JointCommand]:
    """
    Transformiert kartesische Sollpunkte in stetige Gelenkbefehle.

    Für jeden Punkt werden außerhalb der .so beide analytischen
    SCARA-IK-Lösungen berechnet. Ausgewählt wird diejenige Lösung,
    die am besten zum vorherigen Gelenkzustand passt.

    Die vorhandene Kinematikbibliothek wird danach nur zur
    Vorwärtskinematik und Rückprüfung verwendet.
    """
    commands = sorted(
        list(cartesian_commands),
        key=lambda command: command.execution_time,
    )

    if not commands:
        raise ValueError(
            "Es wurden keine kartesischen Befehle übergeben."
        )

    if default_outer_sample_time <= 0.0:
        raise ValueError(
            "default_outer_sample_time muss größer als 0 sein."
        )

    logger = _create_transform_logger(log_path)

    logger.info(
        "Transformation gestartet | Befehle=%d | "
        "FK-Kinematik=%s | link_1=%.6f | link_2=%.6f | "
        "Startzweig=%s",
        len(commands),
        type(kinematic).__name__,
        link_1,
        link_2,
        preferred_branch,
    )

    outer_sample_times: List[float] = []

    if len(commands) == 1:
        outer_sample_times.append(
            default_outer_sample_time
        )
    else:
        for previous, current in zip(
            commands,
            commands[1:],
        ):
            delta_t = (
                current.execution_time
                - previous.execution_time
            )

            if delta_t <= 0.0:
                raise ValueError(
                    "Die Ausführungszeiten müssen streng "
                    "aufsteigend sein."
                )

            outer_sample_times.append(delta_t)

        # Für den letzten Punkt das vorherige Intervall übernehmen.
        outer_sample_times.append(
            outer_sample_times[-1]
        )

    ik_selector = ContinuousScaraIK(
        link_1=link_1,
        link_2=link_2,
        preferred_branch=preferred_branch,
    )

    joint_commands: List[JointCommand] = []

    for command, outer_sample_time in zip(
        commands,
        outer_sample_times,
    ):
        pose = list(command.pose)

        try:
            selection = ik_selector.solve(pose)
        except Exception as exc:
            logger.exception(
                "Inverse Kinematik fehlgeschlagen | "
                "Zeile=%s | Pose=%s",
                command.source_line,
                pose,
            )

            raise ValueError(
                "Inverse Kinematik fehlgeschlagen für "
                f"CSV-Zeile {command.source_line}: {pose}. "
                f"Ursache: {exc}"
            ) from exc

        joint_angles = list(
            selection.selected.joint_angles
        )

        if len(joint_angles) != 6:
            raise ValueError(
                "Die IK-Auswahl lieferte "
                f"{len(joint_angles)} statt 6 Gelenkwinkel."
            )

        if not all(
            math.isfinite(value)
            for value in joint_angles
        ):
            raise ValueError(
                "Die IK-Auswahl lieferte NaN oder "
                "unendliche Gelenkwinkel."
            )

        # Rückprüfung durch die vorhandene .so-Vorwärtskinematik.
        X, Y, Z, _, valid = (
            kinematic.forward_kinematic(
                joint_angles
            )
        )

        if not valid:
            raise ValueError(
                "Die Vorwärtskinematik konnte die gewählte "
                f"IK-Lösung nicht prüfen: {joint_angles}"
            )

        reached_tcp = [
            float(X[0, -1]),
            float(Y[0, -1]),
            float(Z[0, -1]),
        ]

        position_error = math.sqrt(
            (pose[0] - reached_tcp[0]) ** 2
            + (pose[1] - reached_tcp[1]) ** 2
            + (pose[2] - reached_tcp[2]) ** 2
        )

        logger.info(
            "Zeile=%s | Timestamp=%s | "
            "execution_time=%.6f s | dt=%.6f s | "
            "Pose=%s | "
            "LEFTY=%s | RIGHTY=%s | "
            "Distanz_LEFTY=%.9f | Distanz_RIGHTY=%.9f | "
            "Gewählt=%s | Gelenkwinkel=%s | "
            "FK_TCP=%s | Positionsfehler=%.9f",
            command.source_line,
            command.timestamp,
            command.execution_time,
            outer_sample_time,
            pose,
            selection.lefty.joint_angles,
            selection.righty.joint_angles,
            selection.distances["LEFTY"],
            selection.distances["RIGHTY"],
            selection.selected.branch,
            joint_angles,
            reached_tcp,
            position_error,
        )

        if (
            max_position_error is not None
            and position_error > max_position_error
        ):
            raise ValueError(
                "Kinematik-Rückprüfung fehlgeschlagen bei "
                f"CSV-Zeile {command.source_line}: "
                f"Positionsfehler={position_error:.6f}, "
                f"erlaubt={max_position_error:.6f}."
            )

        joint_commands.append(
            JointCommand(
                execution_time=command.execution_time,
                joint_angles=joint_angles,
                outer_sample_time=outer_sample_time,
                cartesian_pose=pose,
                source_timestamp=command.timestamp,
                source_line=command.source_line,
            )
        )

    logger.info(
        "Transformation abgeschlossen | JointCommands=%d",
        len(joint_commands),
    )

    return joint_commands
