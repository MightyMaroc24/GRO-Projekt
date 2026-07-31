# Gruppe 1 
Dieses Tool ist ein simulierter Scara 3 DOF Roboterarm.
Es können koordinaten manuell angefahren und in eine .csv geteached werden. Diese geteachten Punkte können dann mit und ohne Splines PID geregelt automatisch abgefahren werden.


## Anleitung Programmstart
Erzeugen und starten eines virtual Environments mit:
```
python3 -m venv .venv 
source .venv/bin/activate
```
Installieren der Requirements mit:
```
pip install -r requirements.txt
```
Ausführen des Skripts "create_resources.sh":
```
./create_resources.sh
```
Geben Sie im Rootverzeichnis des Projekts im Terminal ein: 
```
python3 app.py
```

## Anleitung Durchführung der Demo
Öffnen Sie im Reiter .csv eine Datei zum Abfahren. Wählen Sie Reglerparameter und setzen Sie sie mit "Übernehmen" fest. Wählen Sie ob Splines aktiviert werden sollen mit der Checkbox. Starten Sie den Roboterarm mit "Start" und begutachten Sie live das Ergebnis im Plot durch das aktivieren des Plots mit dem Roboterarmsymbol. Setzen Sie verschiedene Regelparameter im Dock-Fenster und aktivieren Sie das Rauschen mit der Checkbox um live die Auswirkungen von Rauschen zu sehen. Zudem können Sie die Stärke des Rauschens per Slider einstellen. Die eingestellten Regelparameter können mit dem Bodediagramm (wird durch drücken des Buttons angezeigt) visualisiert und die qualität interpretiert werden. Das heißt welches Verhalten der PID Regler bei hochfrequenten und niederfrequenten Störungen auftritt. 

\pagebreak
  
## Dokumentation der implementierten Features 

### Ann-Katrin Hörner
- Simulierte Regelstrecke (Servo/Achse) mit optionalem Rauschen
- PID-Regler mit live einstellbaren Parametern (Kp, Ki, Kd)
- Einstellbares Rauschen über die GUI
- Automatisches Ziegler-Nichols-Tuning
- Visualisierung als Bodediagramm mit Stabilitätsreserven
  

#### Reglereinstellung GUI (```mvvm/view/control_settings.py```)

Kleines Dock im main Window mit allen Buttons und Slidern. Die Klasse ControlSettingsView wird im main Window während des setups instanziiert. 
Bodediagramm (```mvvm/view/bode_diagram.py```). Sie bietet 3 Value Felder für Kp, Ki und Kd, eine Checkbox zum aktivieren des Rauschens sowie einen Slider für die Stärke, des Weiteren einen Button zum Starten des Ziegler Nichols Verfahrens und einen Button zum Übernehmen der Änderungen. Zuletzt einen Button zum Anzeigen des Bode-Diagramms der aktuellen Parametrierung. Wird ein Wert geändert und auf "Übernehmen" geklickt, sendet das Objekt ein pyqtSignal mithilfe der ```connect()``` methode die Werte. Die Signale kommen in der ```mvvm/view/main.py``` an und werden dort weitergegeben an den ```control/inner_control_loop```.

#### Regelkreis (```control/inner_control_loop.py```)

Der Regelkreis ist eine Klasse, dessen Objekt in ```mvvm/view/main.py``` instanziiert wird, er arbeitet die Gelenkwinkel aus der Queue ab. Die Funktion ```process_command()``` ist die Schnittstelle zum ```RobotControlSystem.command_executed()```. Nach der Abarbeitung der Regelstrecke, des PID Reglers und eventuell des Rauschens wird der Istwinkel am ende von ```process_command()``` durch ```setpoint_processed()``` an die ```main.py``` zu ```_apply_controlled_angles()``` zurückgeschickt. Für jede Achse wird ein Ringpuffer ```_sq_err_buf mit``` den letzten 100 quadratischen Fehlern (fehler * fehler) geführt. Bei jedem inneren Schritt wird der neue quadratische Fehler angehängt und, sobald der Puffer 100 Einträge überschreitet, der älteste Wert entfernt.
Gleichzeitig wird jede Log-Zeile (Zeit, Achse, Soll, Ist, Stellgröße, Fehler) in ```_pending_rows``` zwischengespeichert statt sofort geschrieben. Erst wenn 49 neuere Werte nachgekommen sind, wird die älteste wartende Zeile aus ```_pending_rows``` entnommen und mit dem aktuellen Pufferinhalt geloggt. Der akkumulierte quadratische Fehler akk ist dabei einfach der Mittelwert (MSE) über den Puffer (```sum(buf) / len(buf)```).
Dadurch entspricht der geloggte akk-Wert für eine Zeile nicht dem Fehler nur bis zu diesem Zeitpunkt, sondern einem gleitenden Fenster aus 50 vergangenen und 49 zukünftigen Werten (zentriert um den jeweiligen Zeitpunkt) – daher die künstliche Verzögerung von 49 Schritten beim Schreiben.

#### Regelstrecke (```control/axis_plant.py & control/servo.py```)
Die Axis Plant Regelstrecke ist ein vereinfachtes Modell ohne Rauschen, welches für den Ziegler Nichols algorithmus verwendet wird, während der Servo für die Simulation verwendet wird.

#### PID Regeler (```control/pid_controller.py```)
Klasse die den PID Regler simuliert, berechnet den Output mit der Formel Kp * (soll-ist) + Ki * It + Kd * d/dt. Mit der Funktion ```step()``` wird ein Berechnungsschritt ausgeführt und zurückgegeben.

#### Ziegler Nichols Algorithmus (```control/ziegler_nichols.py```)
```find_critical_gain()``` sucht per Bisektion die kritische Verstärkung ```K_crit```: Ein reiner P-Regler mit steigendem Kp wird an ```AxisPlant``` simuliert (```_simulate_p_step```), bis die Simulation divergiert. Durch Bisektion zwischen letztem stabilen und erstem instabilen Kp wird ```K_crit``` auf 1e-5 genau eingegrenzt.
```measure_critical_period()``` simuliert mit Kp knapp unter ```K_crit``` (0.999·K_crit) die Dauerschwingung und bestimmt aus den Nulldurchgängen des Regelfehlers (mit linearer Interpolation) die kritische Periodendauer ```T_crit```.
```tune_pid()``` — berechnet daraus über die klassischen ZN-Formeln (```Kp=0.6·K_crit, Ti=0.5·T_crit, Td=0.125·T_crit```) die PID-Parameter, mit einer digitalen Korrektur, die Ti nach unten auf 10·Ta begrenzt (sonst würde der Integrator bei der gegebenen Abtastzeit instabil).

#### Bodediagramm (```mvvm/view/bode_diagram.py```)

Die verwendete Regelstrecke ist durch die Aufgabenstellung fix und deshalb hard gecoded. Ein Klick auf den Button "Bode-Diagramm anzeigen" ruft ```_open_bode()``` auf, das ein Objekt der Klasse ```BodeDiagramWindow``` mit den aktuellen Parametern erzeugt und direkt anzeigt. Im Konstruktor des Objekts wird die Funktion ```build_bode_figure()``` aufgerufen. Zuerst wird ein Frequenzvektor omega zwischen ~0 und der maximalfrequenz erzeugt (ab einer gewissen Frequenz wiederholen sich die Werte), dann werden für jeden Kreisfrequenzwert der Frequenzgang der Regelstrecke und des PID-Reglers ausgewertet. Daraus werden der offene Kreis L=C·G und der geschlossene Kreis T=L/(1+L) berechnet. Anschließend bestimmt ```_compute_margins``` Phasen- und Amplitudenreserve aus den Nulldurchgängen von |L| bzw. Phase(L). Zum Schluss werden Betrag und Phase aller vier Übertragungsfunktionen in zwei übereinanderliegenden Subplots geplottet, die Stabilitätsreserven eingezeichnet und angezeigt.


### Colin Beyer
- 3D-Spline-Bahnplanung über geteachte kartesische Stützstellen
- Umrechnung der Spline-Punkte per Inverser Kinematik in Gelenkbefehle
- GUI-Anbindung mit Aktivierung per Checkbox und Live-Plots
- Eigene Spline-Queue parallel zur normalen Befehls-Queue

#### Splinebahnplanung (```path/planning.py```)

```compute_spline_commands()``` plant eine 3D-Spline-Bahn auf den kartesischen Stützstellen der geteachten Punkte: aus den CartesianCommands werden Zeiten und Posen extrahiert und pro Achse (X/Y/Z/Roll/Pitch/Yaw) mit ```CubicSpline``` interpoliert. Der Parameter ```factor``` bestimmt die Anzahl der Zwischenpunkte pro Stützstellenintervall, ```stride``` reduziert die tatsächlich abgefahrenen Punkte, ohne die Berechnung selbst zu verändern. Die interpolierten kartesischen Punkte werden anschließend über ```transform_cartesian_commands()``` per Inverser Kinematik in JointCommands umgewandelt. Fehlt eine gültige IK-Lösung für einen Zwischenpunkt, wird dieser übersprungen, damit die Bahn nicht wegen eines einzelnen unerreichbaren Punkts abbricht.

#### Einbindung in GUI (```mvvm/view/splines_settings.py```)

Die Aktivierung der Splines erfolgt über eine eigene Checkbox, entkoppelt von der eigentlichen Queue-Auswahl, sodass zwischen direkter Punkt-zu-Punkt-Abfahrt und geglätteter Spline-Bahn umgeschaltet werden kann, ohne die Rohdaten neu zu laden. ```SplinePlotWindow``` visualisiert für ein ausgewähltes Gelenk Winkel, Geschwindigkeit und Beschleunigung über der Zeit (erste und zweite Ableitung des Splines), ```Spline3DPlotWindow``` zeigt zusätzlich die kartesische 3D-Bahn inklusive Stride-Filter, um die Dichte der geplotteten Punkte an die Achsenauflösung anzupassen.

#### Splinequeue (```robot_control/robot_control_system.py``` & ```mvvm/view/main.py```)

```RobotControlSystem``` führt zwei getrennte Deques: ```_queue``` für die ungeglätteten Gelenkbefehle und ```_spline_queue``` für die aus ```compute_spline_commands()``` erzeugten, deutlich dichteren Punktfolgen. ```add_command()``` bzw. ```add_commands()``` nehmen dafür das Flag ```is_spline``` entgegen und sortieren den Befehl nach Ausführungszeit in die passende Queue ein. Im Verarbeitungs-Timer wird pro Zyklus zuerst die Spline-Queue geprüft und erst danach die normale Queue, sodass bei aktivierten Splines die interpolierten Punkte Vorrang haben. In ```mvvm/view/main.py``` wird beim Losfahren geprüft, ob die Checkbox aktiv ist und mindestens 3 Stützpunkte vorliegen; nur dann wird ```compute_spline_commands()``` mit dem in der GUI eingestellten ```stride``` aufgerufen und das Ergebnis über ```add_commands(..., is_spline=True)``` in die Spline-Queue eingereiht. Ist die Checkbox deaktiviert, bleibt die Spline-Queue leer und der Roboter fährt die geteachten Punkte direkt an.

### Ibrahim Goudar

- Robustes Einlesen kartesischer CSV- und Teach-Punkte
- Datenklassen für kartesische Sollpunkte und Gelenkbefehle
- Kontinuierliche inverse Kinematik für den 3-DOF-SCARA
- LEFTY-/RIGHTY-Auswahl zur Vermeidung von Konfigurationssprüngen
- Validierung der IK über die vorhandene Vorwärtskinematik
- Zentrale Transformation von kartesischen Punkten in JointCommands
- Logging der Kinematik-Transformation

#### CSV-Parser und Command-Struktur (```robot_control/csv_command_loader.py```, ```cartesian_command.py```, ```joint_command.py```)

Der CSV-Parser liest kartesische Bewegungsdaten ein und erzeugt daraus ```CartesianCommand```-Objekte. Diese enthalten eine relative Ausführungszeit und eine Pose in der Form ```[x, y, z, roll, pitch, yaw]```. Pflichtspalten sind ```x```, ```y```, ```z``` und entweder ```execution_time``` oder ```timestamp```. Fehlen ```roll```, ```pitch``` oder ```yaw```, werden diese Werte automatisch mit ```0``` belegt.

Der Loader akzeptiert Semikolon oder Komma als Trennzeichen, Dezimalpunkt und Dezimalkomma sowie Aliasnamen wie ```time```/```t``` für ```execution_time``` oder ```datetime``` für ```timestamp```. Nach dem Einlesen werden die Befehle nach Zeit sortiert und auf streng aufsteigende Ausführungszeiten geprüft. Dadurch können sowohl manuell erstellte CSV-Dateien als auch geteachte Punkte einheitlich verarbeitet werden.

Aus den kartesischen Befehlen entstehen später ```JointCommand```-Objekte. Diese enthalten die Ausführungszeit, sechs Gelenkwinkel, die ursprüngliche kartesische Pose und optionale Metadaten wie Timestamp und CSV-Zeile. Dieses Format ist die Schnittstelle zur weiteren Verarbeitung im Roboterablauf.

#### Kontinuierliche inverse Kinematik (```robot_control/scara_continuous_ik.py```) in Kooperation mit Colin

Die Datei ```scara_continuous_ik.py``` berechnet die inverse Kinematik des 3-DOF-SCARA. Die Gelenkreihenfolge ist ```[q1, q2, q3, q4, q5, q6]```, wobei ```q1``` die Z-Achse, ```q2``` den Schulterwinkel und ```q3``` den Ellenbogenwinkel beschreibt. ```q4``` bis ```q6``` werden bei dieser Kinematik mit ```0``` belegt.

Die Parameter ```link_1``` und ```link_2``` beschreiben die beiden horizontalen Armsegmente. Im Projekt sind beide ```0.7```, wodurch sich eine maximale Reichweite von ```1.4``` ergibt. Für jeden kartesischen Punkt werden zwei mögliche Lösungen berechnet: ```LEFTY``` und ```RIGHTY```. Da beide Lösungen denselben TCP-Punkt erreichen können, merkt sich ```ContinuousScaraIK``` den vorherigen Gelenkzustand und wählt jeweils die Lösung mit der kleineren Gelenkänderung. Dadurch werden sichtbare Sprünge zwischen verschiedenen Armkonfigurationen vermieden.

#### Kinematik-Transformation (```robot_control/kinematic_command_transformer.py```)

Der ```kinematic_command_transformer.py``` ist die zentrale Übersetzungsschicht zwischen kartesischer Bahn und Gelenkwinkelsteuerung. Er erhält eine Liste von ```CartesianCommand```-Objekten, ruft für jeden Punkt die kontinuierliche SCARA-IK auf und erzeugt daraus ```JointCommand```-Objekte.

Nach der inversen Kinematik wird die berechnete Gelenklösung über die vorhandene ```.so```-Vorwärtskinematik zurückgerechnet. Dadurch wird geprüft, ob die Gelenkwinkel wirklich wieder zur gewünschten TCP-Position führen:

```text
kartesischer Sollpunkt
→ inverse Kinematik
→ Gelenkwinkel
→ Vorwärtskinematik
→ zurückgerechneter TCP
```

Der Positionsfehler zwischen Sollpose und zurückgerechnetem TCP wird mit ```max_position_error``` verglichen. Ist die Abweichung zu groß, wird ein Fehler ausgelöst. Dadurch werden unerreichbare Punkte, falsche Kinematikparameter oder numerische Probleme früh erkannt, bevor die Bewegung ausgeführt wird.

#### Teaching-Erweiterung (```mvvm/view/toolbar.py```)

Beim Speichern geteachter Punkte wird nicht blind der angeforderte Wert aus den Eingabefeldern übernommen. Stattdessen wird über einen Pose-Provider aus ```main.py``` die tatsächlich erreichte TCP-Position per Vorwärtskinematik bestimmt und anschließend in ```csv/coords.csv``` gespeichert. Dadurch werden keine Punkte gespeichert, die außerhalb des erreichbaren Arbeitsraums liegen.

Das gespeicherte Format lautet:

```text
timestamp;execution_time;x;y;z;roll;pitch;yaw
```

Alte oder ungültige Teach-Dateien werden automatisch gesichert und durch eine neue Datei mit passendem Header ersetzt.

#### Logging und Fehlersuche

Für die Nachvollziehbarkeit schreibt der Transformer eigene Logdateien. ```kinematic_transform.log``` dokumentiert die Umrechnung normaler CSV- oder Teach-Punkte. ```spline_kinematic_transform.log``` enthält dieselben Informationen für interpolierte Spline-Punkte. Darin stehen unter anderem die Ausführungszeit, die gewählte LEFTY-/RIGHTY-Konfiguration, die berechneten Gelenkwinkel und der Positionsfehler der FK-Rückprüfung.

#### Bezug zur Aufgabenstellung

Dieser Teil stellt sicher, dass kartesische Teach- oder CSV-Punkte zuverlässig in ausführbare Gelenkbefehle umgewandelt werden. Die kontinuierliche IK verhindert Konfigurationssprünge, die FK-Rückprüfung validiert die berechneten Gelenkwinkel und das Logging macht Fehler nachvollziehbar. Dadurch können direkte Punktfahrten und interpolierte Bahnen denselben geprüften Transformationsablauf verwenden.