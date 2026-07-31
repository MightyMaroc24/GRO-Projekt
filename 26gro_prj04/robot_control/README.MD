# robt_control

Enthält den Steuerungs- und Transformationskern für die Roboterbewegung. Es verbindet kinetische Koordinatenbewegungen aus CSV-Files mit inverser Kinematik (IK), überprüft Befehle auf Gültigkeit und eine QT-Queue.

Workflow:
1. CSV/Teach points/Spline points
2. CartesianCommand
3. kontinuierliche Scara-IK
4. JointCommand
5. RobotControlSystem Queue
6. PID-Regler/GUI/Plot

Inhalt des Pakets:
__init__.py
cartesian_command.py
joint_command.py
kinematic_command_transformer.py
robot_control_system.py
scara_continuous_ik.py

Zentrale Idee:
Input beschreibt den TCP kartesisch:
x, y, z, roll, pitch, yaw

Regler benötigt aber Gelenkwinkelwerte:
q1, q2, q3, q4, q5, q6

Bewegung wird in mehreren Schritten verarbeitet:

1. csv_command_loader.py liest kart. CSV-Zeilen ein.
2. CartesianCommand speichert den timestamp + Sollpunkt.
3. kinematic_command_transformer.py ruft kontinuierliche inverse Kinematik auf.
4. scara_continuous_ik.py berechnet LEFTY und Righty und wählt die stätige Bewegung.
5. Der Transformer überprüft die Lösung über die vorhandene FK.
6. Als Resultentsteht ein JointCommand.
7. RobotControlSystem fährt die Befehle dann ab.

1. cartesian_command.py
Klasse repräsentiert kart. Zielpunkt mit Ausführungszeit.

CartesianCommand(
    execution_time=3.0,
    pose=[1.0, 2.0, 3.0, 0, 0, 0],
    timestamp="yyyy.MM.ddThh:mm:SS.xxxx",
    source_line=5,
)

Übersetzt:
- execution_time: relative Zeit seit Bewegungsstart in Sekunden
- pose: kartesische Pose
- timestamp: optionaler Originalzeitstempel aus CSV
- source_line: urspr. CSV Zeile für Fehlermeldung

Klasse validiert automatisch execution_time, pose und nur zulässige Werte (kein NaN)

2. csv_command_loader.py
Liest CSV ein und erstellt CartesianCommand-Objekte

execution_time|x|y|z

Vollständiges Teach-Format csv:
timestamp|execution_time|x|y|z|roll|pitch|yaw|

Pflicht P und optionale O Spalten (in Kooperation mit Colin)
P»» x, y, z
O»» roll, pitch, yaw -> werden ohne Angabe als 0 behandelt

Zeitspalten:
P»» min. eine Zeitinformation muss vorhanden sein

execution_time oder timestamp

Zulässige Alias der Spalte für rel. Zeit sind execution_time, time, t

Zulässige Alias für Spalte abs. Zeit sind timestamp, datetime, date_time

wenn timestamp da ist,wird der direkt verwendet. Wenn nur timestamp da ist, wird der relativ zum ersten Zeitstempel berechnet.

Weitere Eigenschaften:
Loader
erkennt ; und , als Trennzeichen. Arbeitet mit Dezimalkommata und Punkten. 
Ignoriert Groß- und Kleinschreibung bei Headern. Sortiert Befehle nach execution_time.
Verlangt streng aufsteigende Zeilen. Liefert Fehlermeldung mit CSV Zeilennumer

3. scara_continuous_ik.py:
Diese File enthält die kont. IK für den 3-DOF-Scara
Gelenkreihenfolge: [q1, q2, q3, q4, q5,q6]
q1=Z-Achse
q2= Schulterwinkel
q3= Ellenbogenwinkel
q4, q5, q6 = 0

Für diese Kinematik müssen roll, pitch, yaw = 0 sein.

Bedeutung link_1/link_2:
ik_selector = ContinuouScaraIK(
    link_1 = 0.7,
    link_2 = 0.7,
    preferred_branch="LEFTY",
)

link_1 = Länge von Schultergelenk bis Ellenbogengelenk
link_2 = Ellenbogengelenk bis TCP

Maximale Reichweite ist dann 1,4 Längeneinheiten.
Minimale Reichweite ist abs(link_1 - link_2) = 0

IK-Mathematik 
Für den planaren Anteil wird zuerst der Ellenbogenwinkel über cos-Satz berechnet:
cos_q3 = (x*x + y*y - link_1*link_1 - link_2*link_2)/(2.0 * link_1 * link_2)

2 Lösungen Möglich => q3_lefty = -math.acos(cos_q3) || q3_righty = math.acos(cos_q3)

Schulterwinkel errechnet mittels:
q2 = math.atan(y, x) - math.atan2(y, x) - math.atan2(link_2 * math.sin(q3), link_1 + link_2 * math.cos(q3))

Die beiden Lösungen sind:
LEFTY = [z, q2_lefty, q3_lefty, 0, 0, 0]
RIGHTY = [z, q2_righty, q3_righty, 0, 0, 0]

LEFTY und RIGHTY; weil ein TCP Punkt mehrere Lösungen haben kann zum Ansteuern. Ohne Auswahlstrategie könnte IK zwischen LEFTY und RIGHTY springen und dem Roboter den Ellenbogen auskugeln. Im Plot, als würde der Ellenbogen sich teleportieren.
ContinuousScaraIK merkt sich deshalb den vorigen Gelenkzustand und wählt für kommenden Punkt die Lösung mit kleineren Gelenkänderungen.

selection = ik_selector.solve(pose)
joint_angles = selection.selected.joint_angles

4. kinematic_command_transformer.py
Zentrale Übersetzungsschicht zw. Kart. Bahnplanung und Gelenksteuerung.
Input: Liste von CartesianCommand
Output: Liste von JointCommand

joint_command = transform_cartesian_commands(
    cartesian_commands=cartesian_commands,
    kinematic=self._kinematik,
    log_path="dein Log Path",
    max_position_error=0.01,
    link_1=0.7,
    link_2=0.7,
    preferred_branch="LEFTY",
)

Ablauf:
1. Pose aus CartesianCommand laden
2. ContinuousScaraIK.solve(pose) aufrufen
3. LEFTY- und RIGHTY-Lösung erhalten
4. Stätige Lösung wählen
6. Joint-Winkel auf 6 Werte prüfen
7. Zurückgerechneten TCP mit Sollpose verglichen
8. Positionsfehler prüfen
9. JointCommand erzeugen
10. Transformation in eine Logdatei schreiben

.so wird noch genutzt, da IK im Code berechnet wird und mittels der .so dann über die FK auf Korrektheit geprüft werden kann. Wenn Positionsfehler > max_position_error, wird ein Fehler ausgelöst. 

5. JointCommand
Format, das Queue und Regler verstehen.

JointCommand(
    execution_time=3.0,                         #Wann soll Befehl ausgeführt weren
    joint_angles=[q1, q2, q3, q4, q5, q6],      #Zielwerte Gelenke
    outer_sample_time=0.1,                      #zeitabstand zum äußeren Sollwert
    cartesian_pose=[x, y, z, roll, pitch, yaw], #urspr. Sollpose für Logging
    source_timestamp="yyy-MM-ddThh:mm:ss.xxxx", #Originalzeitstempel der CSVZeile
    source_line=5,                              #CSVZeile
)

6. robot_control_system.py in Kooperation mit Colin
Zeitgesteuerte Queue-Verarbeitung.
2 getrennte Queues:
self.queue = deque()            #normale direkte Gelenkbefehle
self._spline_queue = deque()    #interpolierte Spline-Gelenkbefehle

robot_control_system.add_commands(
    spline_commands,
    is_spline=True,
)

Zeitsteuerung
Zum Start wird Startzeit gesetzt
self._start_time = time.monotonic()

Ein QTimer ruft periodisch _process_queue() auf:

self._timer.setInterval(check_interval_ms)
self._timer.timeout.connect(self._process_queue)

Standardmäßig wird mit Intervall = 10 ms gearbeitet, ob ein Befehl fällig ist.

Verarbeitung
_process_queue() berechnet:
elapsed_time = time.monotonic() - self._start_time

elapsed_time >= command.execution_time #check, ob Befehl fällig

wenn Befehl fällig wird, wird aus der Queue entnommen und mittels Qt-Signal ausgegeben:
self.command_executed.emit(command)

Es wird immer ein Befehl ausgeführt, dadurch bleibt GUI reaktionsfähig.

Reihenfolge beider Queues:
Überprüft zuerst spline_queue, dann normale queue
for active_queue in (self._spline_queue, self._queue):
    ...

Wenn Splines vorhanden UND fällig sind, werden diese bevorzugt.

Wichtige Signale:
command_executed = pyqtSignal(JointCommand)
queue_changed = pyqtSignal(int)
processing_finished = pyqtSignal()
error_occurred = pyqtSignal(str)

Das Queuesystem muss nicht wissen, was mit dem Befehl passiert, es meldet nur, dass ein Befehl fällig ist.

7. Logging
Erzeugt mehrere Logfiles im Arbeitsverzeichnis (wo app.py gestartet wird).

robot_control.log von RobotControlSystem geschrieben
kinematic_transform.log vom Transformer geschrieben
spline_kinematic_transform.log für Splines, Pfad wird beim Aufruf des Transformers gesetzt


BSP in main.py:
ohne splines:
cartesian_commands = load_cartesian_commands(csv_path)

cartesian_commands=transform_cartesian_commands(
    cartesian_commands=cartesian_commands,
    kinematic=self._kinematik,
    log_path="kinematic_transform.log",
    max_position_error=0.01,
)

self._robot_control_system.clear()
self._robot_control_system.add_commands(joint_commands)
self._robot_control_system.start()

Mit Splines:

cartesian_commands = load_cartesian_commands(csv_path)
spline_commands=compute_spline_commands(
    cartesian_commands=cartesian_commands,
    kinematic=self._kinematic,
    factor=10,
    stride=stride,
    link_1=0.7,
    link_2=0.7,
)

self._robot_control_system.add_commands(
    spline_commands,
    is_spline=True,
)
self._robot_control_system.start()

