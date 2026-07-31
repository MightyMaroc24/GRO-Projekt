"""
Lädt zeitgesteuerte kartesische Roboterposen aus einer CSV-Datei.

Erwartete Pose-Spalten:

    x; y; z; roll; pitch; yaw

Zusätzlich muss mindestens eine Zeitangabe vorhanden sein:

    execution_time

oder:

    timestamp

Falls nur absolute Zeitstempel vorhanden sind, wird der erste Zeitstempel
als Startzeit verwendet und alle weiteren Zeiten werden relativ dazu
berechnet.
"""

import csv
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional

from robot_control.cartesian_command import CartesianCommand


POSE_COLUMN_ALIASES = {
    "x": ("x",),
    "y": ("y",),
    "z": ("z",),
    "roll": ("roll",),
    "pitch": ("pitch",),
    "yaw": ("yaw",),
}

# Spalten die optional sind (default=0 wenn nicht vorhanden)
OPTIONAL_POSE_COLUMNS = {"roll", "pitch", "yaw"}

EXECUTION_TIME_ALIASES = (
    "execution_time",
    "time",
    "t",
)

TIMESTAMP_ALIASES = (
    "timestamp",
    "datetime",
    "date_time",
)


def _parse_number(
    value: str,
    column: str,
    line_number: int
) -> float:
    """
    Konvertiert einen CSV-Zellenwert in eine Fließkommazahl.

    Args:
        value:
            Eingelesener CSV-Wert.

        column:
            Name der betreffenden Spalte.

        line_number:
            Zeilennummer für die Fehlermeldung.

    Returns:
        Konvertierter float-Wert.

    Raises:
        ValueError:
            Falls der Wert fehlt, leer oder nicht numerisch ist.
    """
    if value is None:
        raise ValueError(
            f"Zeile {line_number}: Wert für '{column}' fehlt."
        )

    normalized = value.strip().replace(",", ".")

    if normalized == "":
        raise ValueError(
            f"Zeile {line_number}: Wert für '{column}' ist leer."
        )

    try:
        return float(normalized)
    except ValueError as exc:
        raise ValueError(
            f"Zeile {line_number}: '{value}' ist kein gültiger "
            f"Zahlenwert für '{column}'."
        ) from exc


def _parse_timestamp(
    value: str,
    line_number: int
) -> float:
    """
    Konvertiert einen Zeitstempel in Sekunden.

    Unterstützte Formate sind beispielsweise:

        2026-06-24T18:30:00.100
        2026-06-24T18:30:00.100+02:00
        2026-06-24T16:30:00.100Z
        1782325800.100

    Args:
        value:
            Zeitstempel aus der CSV-Datei.

        line_number:
            Zeilennummer für Fehlermeldungen.

    Returns:
        Zeitstempel als Sekundenwert.

    Raises:
        ValueError:
            Falls der Zeitstempel nicht gelesen werden kann.
    """
    if value is None or value.strip() == "":
        raise ValueError(
            f"Zeile {line_number}: Zeitstempel fehlt."
        )

    normalized = value.strip()

    # Numerischer Unix-Zeitstempel
    try:
        return float(normalized.replace(",", "."))
    except ValueError:
        pass

    # ISO-8601-Zeitstempel
    try:
        iso_value = normalized.replace("Z", "+00:00")
        parsed = datetime.fromisoformat(iso_value)

        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=timezone.utc)

        return parsed.timestamp()

    except ValueError as exc:
        raise ValueError(
            f"Zeile {line_number}: Ungültiger Zeitstempel "
            f"'{value}'."
        ) from exc


def _normalize_row(
    row: Dict[str, str]
) -> Dict[str, str]:
    """
    Vereinheitlicht die CSV-Spaltennamen.

    Groß- und Kleinschreibung sowie Leerzeichen in den Überschriften
    werden dadurch ignoriert.
    """
    return {
        key.strip().lower(): value
        for key, value in row.items()
        if key is not None
    }


def _get_optional_value(
    row: Dict[str, str],
    aliases: tuple
) -> Optional[str]:
    """
    Sucht den ersten vorhandenen, nicht leeren Wert einer Aliasliste.
    """
    for alias in aliases:
        value = row.get(alias)

        if value is not None and value.strip() != "":
            return value

    return None


def load_cartesian_commands(
    csv_path: str
) -> List[CartesianCommand]:
    """
    Liest eine kartesische Trajektorie aus einer CSV-Datei.

    Die Funktion liest X, Y, Z, Roll, Pitch und Yaw ein. Die Daten werden
    noch nicht in Gelenkwinkel transformiert. Stattdessen entstehen
    ``CartesianCommand``-Objekte, die anschließend an die inverse
    Kinematik übergeben werden.

    Args:
        csv_path:
            Pfad zur kartesischen CSV-Datei.

    Returns:
        Chronologisch sortierte Liste aus CartesianCommand-Objekten.

    Raises:
        FileNotFoundError:
            Falls die CSV-Datei nicht existiert.

        ValueError:
            Falls Pflichtspalten, Zeitangaben oder Werte ungültig sind.
    """
    if not csv_path:
        raise ValueError(
            "Es wurde keine CSV-Datei ausgewählt."
        )

    path = Path(csv_path)

    if not path.exists():
        raise FileNotFoundError(
            f"CSV-Datei wurde nicht gefunden: {path}"
        )

    if not path.is_file():
        raise ValueError(
            f"Der angegebene Pfad ist keine Datei: {path}"
        )

    temporary_rows = []

    with path.open(
        mode="r",
        encoding="utf-8-sig",
        newline=""
    ) as csv_file:

        sample = csv_file.read(2048)
        csv_file.seek(0)

        try:
            dialect = csv.Sniffer().sniff(
                sample,
                delimiters=";,"
            )
        except csv.Error:
            dialect = csv.excel
            dialect.delimiter = ";"

        reader = csv.DictReader(
            csv_file,
            dialect=dialect
        )

        if reader.fieldnames is None:
            raise ValueError(
                "Die CSV-Datei enthält keine Kopfzeile."
            )

        normalized_headers = {
            header.strip().lower()
            for header in reader.fieldnames
            if header is not None
        }

        missing_pose_columns = []

        for column, aliases in POSE_COLUMN_ALIASES.items():
            if not any(
                alias in normalized_headers
                for alias in aliases
            ):
                if column not in OPTIONAL_POSE_COLUMNS:
                    missing_pose_columns.append(column)

        if missing_pose_columns:
            raise ValueError(
                "In der CSV-Datei fehlen kartesische Spalten: "
                + ", ".join(missing_pose_columns)
            )

        has_execution_time = any(
            alias in normalized_headers
            for alias in EXECUTION_TIME_ALIASES
        )

        has_timestamp = any(
            alias in normalized_headers
            for alias in TIMESTAMP_ALIASES
        )

        if not has_execution_time and not has_timestamp:
            raise ValueError(
                "Die CSV-Datei benötigt entweder eine Spalte "
                "'execution_time' oder 'timestamp'."
            )

        for line_number, original_row in enumerate(
            reader,
            start=2
        ):
            row = _normalize_row(original_row)

            if not row:
                continue

            if all(
                value is None or value.strip() == ""
                for value in row.values()
            ):
                continue

            def _get_pose_value(col, row, line_number):
                raw = _get_optional_value(row, POSE_COLUMN_ALIASES[col])
                if raw is None and col in OPTIONAL_POSE_COLUMNS:
                    return 0.0
                return _parse_number(raw, col, line_number)

            pose = [
                _get_pose_value(column, row, line_number)
                for column in (
                    "x",
                    "y",
                    "z",
                    "roll",
                    "pitch",
                    "yaw",
                )
            ]

            execution_time_text = _get_optional_value(
                row,
                EXECUTION_TIME_ALIASES
            )

            timestamp_text = _get_optional_value(
                row,
                TIMESTAMP_ALIASES
            )

            explicit_execution_time = None
            absolute_timestamp = None

            if execution_time_text is not None:
                explicit_execution_time = _parse_number(
                    execution_time_text,
                    "execution_time",
                    line_number
                )

            if timestamp_text is not None:
                absolute_timestamp = _parse_timestamp(
                    timestamp_text,
                    line_number
                )

            temporary_rows.append({
                "line_number": line_number,
                "pose": pose,
                "execution_time": explicit_execution_time,
                "timestamp_seconds": absolute_timestamp,
                "timestamp_text": timestamp_text,
            })

    if not temporary_rows:
        raise ValueError(
            "Die CSV-Datei enthält keine kartesischen Befehle."
        )

    all_have_execution_time = all(
        row["execution_time"] is not None
        for row in temporary_rows
    )

    all_have_timestamp = all(
        row["timestamp_seconds"] is not None
        for row in temporary_rows
    )

    commands = []

    if all_have_execution_time:
        for row in temporary_rows:
            commands.append(
                CartesianCommand(
                    execution_time=row["execution_time"],
                    pose=row["pose"],
                    timestamp=row["timestamp_text"],
                    source_line=row["line_number"],
                )
            )

    elif all_have_timestamp:
        first_timestamp = temporary_rows[0][
            "timestamp_seconds"
        ]

        for row in temporary_rows:
            relative_time = (
                row["timestamp_seconds"] - first_timestamp
            )

            commands.append(
                CartesianCommand(
                    execution_time=relative_time,
                    pose=row["pose"],
                    timestamp=row["timestamp_text"],
                    source_line=row["line_number"],
                )
            )

    else:
        raise ValueError(
            "Die Zeitangaben sind unvollständig. Verwende entweder "
            "für jede Zeile execution_time oder für jede Zeile timestamp."
        )

    commands.sort(
        key=lambda command: command.execution_time
    )

    # Für eine saubere Trajektorie müssen die Zeiten streng steigen.
    for previous, current in zip(
        commands,
        commands[1:]
    ):
        if current.execution_time <= previous.execution_time:
            raise ValueError(
                "Die Ausführungszeiten müssen streng aufsteigend sein. "
                f"Problem bei CSV-Zeile {current.source_line}."
            )

    return commands
