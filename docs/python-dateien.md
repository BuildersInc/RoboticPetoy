# Python-Dateien im Projekt

Diese Doku beschreibt, was die Python-Dateien unter `src/` machen. Die Pakete `build/` und `install/` enthalten nur Kopien bzw. generierte Dateien und sind hier nicht beschrieben.

Das System besteht aus zwei ROS-2-Paketen:

- **`petoi_bridge`**: übersetzt ROS-Geschwindigkeitsbefehle (`Twist`) in Befehle für den Petoi-Roboter über WebSocket.
- **`petoi_nav`**: Kamera-basierte Lokalisierung, Wegplanung und Navigation auf einem Spielfeld. Die Nachrichten, Services und Actions dafür liegen im Paket `petoi_nav_interfaces` (`.msg`, `.srv`, `.action`, keine Python-Dateien).

## Datenfluss

```
camera_node ──camera/image_raw──┬─> calibration_node ──field/calibration──┐
                                ├─> localization_node ──robot/pose──┬─> grid_manager_node ──grid/state──> planner_node
                                │                                   ├─> navigator_node  <──navigation/goal── (visualization, auto)
                                ├─> auto_node (Objekterkennung)     ├─> motion_controller_node
                                └─> visualization_node (Anzeige)    │        │ Twist (motion/move_to_waypoint, driver)
                                                                    │        v
                                                                    │   petoi_subscriber ──WebSocket──> Petoi-Roboter
```

Kurz: Die Kamera liefert Bilder. Die Kalibrierung legt fest, wie Bildpixel auf Feldkoordinaten (Meter) abgebildet werden. Die Lokalisierung findet den ArUco-Marker am Roboter und berechnet Position und Richtung. Der Grid-Manager verwaltet Hindernisse und Linien. Der Planer berechnet einen Weg, der Navigator führt ihn aus, und der Motion-Controller setzt die einzelnen Schritte um. Die Bridge schickt die Befehle an den Roboter.

---

## Paket `petoi_bridge`

### `petoi_bridge/petoi_subscriber.py`

**Executable:** `petoi_subscriber`, gestartet durch `navigation.launch.py` (Argument `use_bridge`).

Die Datei ist eine ROS-2-Node (`PetoiSubscriber`), die Twist-Nachrichten in Petoi-Skill-Befehle übersetzt und über WebSocket an den Roboter schickt.

- **Eingang:** Topic `/bittle_01/cmd_vel` (`geometry_msgs/Twist`). Es wird nur der letzte Wert gespeichert.
- **Ausgang:** WebSocket `ws://<ROBOT_IP>:81/`. Jeder Befehl wird als JSON mit `taskId` gesendet und gilt erst als erledigt, wenn der Roboter `status: completed` zurückmeldet.
- **`motion_command(x, yaw)`:** Bildet Geschwindigkeit und Drehung auf Petoi-Skills ab, z. B. `kwkF` (vorwärts laufen), `kwkL`/`kwkR` (im Bogen drehen), `kvtL`/`kvtR` (auf der Stelle drehen), `kcrF` (langsam kriechen bei kleiner Geschwindigkeit), `kbk` (rückwärts), `kup` (stehen).
- **`PetoiSubscriber`:** Läuft alle 50 ms (`tick`). Hat keine Eingabe länger als `COMMAND_TIMEOUT` (1 s) empfangen, stoppt der Roboter (`kup`). Die Node verbindet sich bei Bedarf neu (alle 2 s bei Fehlern) und sendet alle 10 s einen Heartbeat. Nach jedem (Wieder-)Verbinden wird kein alter Befehl wiederholt.
- **`close()`:** Sendet beim Beenden `kup`, damit der Roboter steht.
- **`DRY_RUN = True`:** Befehle werden nur im Log angezeigt, es gibt keine Verbindung zum Roboter.

**Einstellungen oben in der Datei:** `ROBOT_IP`, `PORT`, `TOPIC`, `COMMAND_TIMEOUT`, `DRY_RUN`, Skill-Namen und `SLOW_LINEAR_MAX`.

---

## Paket `petoi_nav`

### Start und Konfiguration

#### `launch/navigation.launch.py`

Startet das ganze System: alle Nodes aus `petoi_nav` und optional die Bridge.

- Lädt die Parameter aus `config/navigation.yaml` (Argument `params_file`).
- Argumente: `camera_device` (Standard `/dev/video48`), `marker_id` (Standard `50`), `use_bridge` (Standard `true`), `visualization` (Standard `true`).
- Die Argumente `camera_device` und `marker_id` werden in die Parameter `camera.device` bzw. `localization.aruco.marker_id` übernommen.

#### `setup.py` (beide Pakete)

Build-Skript für ament/setuptools. Es legt die Entry Points fest, mit denen aus den Modulen die ausführbaren Nodes werden.

- `petoi_nav`: für jede Node `<name>_node = petoi_nav.<name>_node:main`, also `camera_node`, `calibration_node`, `localization_node`, `grid_manager_node`, `planner_node`, `motion_controller_node`, `navigator_node`, `visualization_node`, `auto_node`.
- `petoi_bridge`: `petoi_subscriber` und `petoi_camera`. Für `petoi_camera` existiert in `src/` keine Datei (siehe Hinweise unten).

#### `petoi_nav/__init__.py`, `petoi_bridge/__init__.py`

Leer. Sie machen die Ordner zu Python-Paketen.

### Gemeinsame Hilfsmodule (keine Nodes)

#### `petoi_nav/common.py`

Gemeinsame Funktionen für alle Nodes:

- `LATCHED`: QoS-Profil mit `TRANSIENT_LOCAL`. Neue Subscriber bekommen den letzten Wert, z. B. Kalibrierung oder Grid.
- `declare_field_parameters(node)`: deklariert Feldgröße (`field.width_m`, `field.height_m`) und Gitter (`grid.rows`, `grid.cols`). Wenn `grid.cell_size_m > 0` ist, werden Zeilen und Spalten daraus berechnet.
- `declare_grid_parameters(node)`: liefert `grid.targets` (`corners` oder `centers`) und `grid.cell_size_m`.
- `declare_lattice(node)`: baut daraus das `Lattice` (Navigationsknoten) aus `field.py`.
- `run(node_class, multithreaded)`: Standard-Startroutine für alle Nodes (init, spin, aufräumen, shutdown).

#### `petoi_nav/image_conv.py`

Umwandlung zwischen OpenCV-Bildern (NumPy) und ROS-`sensor_msgs/Image`.

- `to_msg(frame, stamp, frame_id)`: Bild → ROS-Nachricht (Kodierung `bgr8`).
- `from_msg(msg)`: ROS-Nachricht → Bild. Unterstützt `bgr8`, `rgb8` und `mono8`.

#### `petoi_nav/drivers.py`

Schnittstelle zum Roboter (Motion-Controller nutzt sie, damit die Art der Ansteuerung austauschbar bleibt).

- `RobotDriver`: Basisklasse mit `move(command, slow)` und `stop()`.
- `TwistDriver`: veröffentlicht `Twist` auf `/bittle_01/cmd_vel` (Standard). Befehle: `forward`, `backward`, `left`, `right`, `stop`. Es gibt eine langsame Geschwindigkeit für die Annäherung.
- `create_driver(kind, node)`: erzeugt den Treiber aus dem Parameter `driver`. Aktuell nur `twist`.

#### `petoi_nav/field.py`

Geometrie des Spielfelds: Bildkoordinaten ↔ Feldkoordinaten (Meter) ↔ Zellen.

- `order_corners(corners)`: sortiert vier Eckpunkte in die Reihenfolge unten links, unten rechts, oben rechts, oben links.
- `select_corners_manually(get_frame, ...)`: OpenCV-Fenster, in dem man die vier Feldecken per Mausklick setzt (Enter = ok, Backspace = zurück, Esc = abbrechen). Ohne Bildschirm wird nichts angezeigt.
- `FieldModel` (Dataclass): speichert die vier Eckpunkte im Bild und berechnet die Homographie (Bild ↔ Feld). Hat Methoden wie `pixel_to_world`, `world_to_pixel`, `world_to_cell`, `inside`, `cell_to_world`. `save()` und `load()` schreiben und lesen JSON.
- `Lattice`: die Navigationsknoten des Feldes. Entweder Eckpunkte der Zellen (`corners`, es gibt `(rows+1) x (cols+1)` Knoten, Knoten (0,0) ist der Feldursprung) oder Zellmittelpunkte (`centers`). Ziele, Hindernisse, Planung und die Position des Roboters beziehen sich alle auf diese `(row, col)`-Indizes.
- `model_from_msg(msg)`: baut das `FieldModel` aus einer `FieldCalibration`-Nachricht.
- `cells_for_size(length, cell_size)`, `wrap_angle(angle)`: kleine Rechenhilfen.

#### `petoi_nav/grid.py`

Wegplanung auf dem Gitter und Geometrie der Linien (Wände).

- Zustände der Zellen: `FREE = 0`, `OBSTACLE = 1`, `ROBOT = 2`, `GOAL = 3`.
- `plan(blocked, start, start_theta, goal, ...)`: A* über das Gitter. Der Zustand umfasst auch die Richtung des Roboters, deshalb kostet eine Drehung (`turn_cost`) etwas. Diagonalen sind erlaubt, wenn sie nicht an Hindernissen vorbeiführen. Gibt eine Liste von Knoten zurück oder eine Fehlermeldung.
- `inflate(blocked, cells)`: vergrößert Hindernisse um einige Zellen (Sicherheitsabstand).
- `corner_cells(path)`: reduziert den Weg auf die Ecken, an denen die Richtung wechselt.
- Linien (Wände): `walls_from_flat`, `segments_cross`, `segment_distance_between`, `crosses_any`, `point_segment_distance`. `wall_checker(...)` liefert eine Funktion, die prüft, ob eine Kante im Gitter eine Linie kreuzt oder zu nah daran vorbeigeht.
- `heading_steps` und `heading_index`: Richtungen der 4 oder 8 Nachbarn, Umrechnung von Winkel in Index.

#### `petoi_nav/outside_planner.py`

Planung der Route **außerhalb** des Feldes. Das ist die Standardstrategie (`strategy: outside`). Der Roboter soll um das Feld herumlaufen und den Zielpunkt von einer Kante aus anfahren, ohne mit dem Körper auf das Feld zu treten.

- `Waypoint`: ein Zielpunkt des Greifers, mit Flags `backward` (rückwärts gehen) und `allow_field` (Körper darf das Feld berühren).
- `OutsideSettings`: alle Abstände und Gewichte (Greifer-Versatz `reference_offset`, Körperradius `body_radius`, Sicherheitsabstände, Gewichte für Feldstrecken).
- `Rect`: Rechteck (Feld und vergrößerte Zonen) mit Abstands- und Schnittprüfungen.
- `plan_outside(start, heading, goal, ...)`: Hauptfunktion. Sie prüft, ob der Roboter das Feldgebiet zuerst verlassen muss. Danach wählt sie die günstigste Anfahrtsrichtung (links, rechts, oben, unten oder diagonal) und plant den Weg um das Feld (Sichtbarkeitsgraph).
- `plan_least_field(...)`: Ausweichplan, wenn es keine Route gibt, die den Körper ganz vom Feld fernhält. Er sucht per Dijkstra auf einem Kostengitter die Route mit dem geringsten Weg über dem Feld.
- `_legs_to_route(...)`: macht aus dem Kostengitter gerade Teilstrecken und prüft, dass der Greifer dabei keine Linie kreuzt.

#### `petoi_nav/objects.py`

Erkennung der Spielsteine per Farbe.

- `DEFAULT_COLORS`: HSV-Bereiche für `red` (zwei Bereiche, weil Rot um 0° liegt) und `blue`.
- `DetectedObject`: Farbe, Position in Feldkoordinaten, Fläche und Radius.
- `detect_objects(image, model, ...)`: entzerrt das Kamerabild per Homographie zu einer Draufsicht, maskiert die Farben, findet Konturen und liefert die Objekte, sortiert nach Größe. Blobs unter `min_area_m2` werden verworfen. Objekte in `ignore` (z. B. der Roboter selbst) werden übersprungen.
- `nodes_covered(lattice, obj, extra)`: welche Gitterknoten ein Objekt blockiert (Radius plus Abstand).

#### `petoi_nav/localization.py`

Erkennung des Roboters im Kamerabild.

- `PixelPose`: Mittelpunkt, "Front" (Mitte der ersten Kante des Markers) und Umriss des Markers in Pixeln.
- `PoseEstimator`: Basisklasse mit `detect(image, hint)`.
- `ArucoPoseEstimator`: sucht den ArUco-Marker mit der ID `marker_id` (Standard 50). Es gibt drei Stufen:
  1. Suche nur im Bereich um die letzte Position (schnell),
  2. wenn nötig Suche um einen vom Nutzer gesetzten Punkt (`hint`) mit gründlicheren Parametern und Vergrößerung,
  3. Suche im ganzen Bild.
- `create_estimator(method, node)`: erzeugt den Schätzer aus dem Parameter `method` (nur `aruco`).

Die Feldkalibrierung selbst (Eckpunkte setzen, speichern, laden) läuft über `field.py` und `calibration_node.py`.

---

### ROS-Nodes

Jede Node-Datei hat eine `main()`-Funktion, die über `common.run()` gestartet wird.

#### `camera_node.py` (Node `camera`)

Liest die Kamera und veröffentlicht die Bilder.

- Öffnet die Kamera per OpenCV (V4L2) über den Parameter `device`, z. B. `/dev/video48` oder `0`. Setzt Auflösung, FPS, Codec (`MJPG`) und Puffergröße.
- Veröffentlicht `camera/image_raw` mit Sensor-QoS.
- Startet die Kamera neu, wenn 30 Mal hintereinander kein Bild kommt.

#### `calibration_node.py` (Node `field_calibration`)

Speichert die Lage des Feldes im Kamerabild.

- Lädt beim Start eine vorhandene Kalibrierung (`calibration_file`, Standard `~/.ros/petoi_field_calibration.json`). Sonst gibt es eine Warnung.
- Service `field/calibrate` (`Calibrate`): mit `method='manual'` öffnet sich das Klickfenster (vier Ecken), mit `method='load'` wird die Datei neu geladen.
- Veröffentlicht `field/calibration` (`FieldCalibration`, latched) jede Sekunde und nach jeder Änderung.

#### `localization_node.py` (Node `localization`)

Berechnet die Position und Richtung des Roboters.

- Liest `camera/image_raw`, findet den Marker (über `localization.py`) und rechnet die Pixelposition in Feldkoordinaten um. Optional wird der Parallaxfehler korrigiert (`marker_height_m`, `camera_height_m`).
- Die Richtung kommt aus der Linie Markermitte → Markerfront plus `heading_offset_deg`. Der Greifer-Referenzpunkt liegt `reference_offset_m` vor der Markermitte.
- Veröffentlicht `robot/pose` (`RobotPose2D`) mit `valid`, Position, Richtung und Gitterzelle. Ist der Marker nicht gefunden oder außerhalb des Feldes (`max_outside_m`), ist `valid = false`.
- Veröffentlicht `robot/grid_xy` (`GridPoint`): den Gitterknoten, den der Greifer berührt. `(-1, -1)` heißt: keiner.
- Service `localization/set_front` (`SetFront`): der Nutzer klickt die Vorderseite des Roboters an. Daraus wird der Richtungs-Offset berechnet und in `heading_file` gespeichert.
- Service `localization/set_position` (`SetRobotPosition`): der Nutzer sagt, wo der Roboter ist, wenn er verloren wurde. Die Suche läuft dann für `position_search_time_s` in einem Umkreis.

#### `grid_manager_node.py` (Node `grid_manager`)

Verwaltet die Karte: Hindernisse und Linien.

- Hält das Belegungsgitter (`FREE` / `OBSTACLE`). Startwerte kommen aus dem Parameter `obstacles` (Liste von `row, col`-Paaren).
- Service `grid/set_cells` (`SetCellState`): setzt Zellen auf `FREE` oder `OBSTACLE`. Wird von Auto-Erkennung und Klick im Fenster benutzt.
- Service `grid/set_walls` (`SetWalls`): `add` (Linien mit `[x1, y1, x2, y2, ...]` hinzufügen), `remove` (die Linie nahe einem Punkt löschen) und `clear`. Die Linien werden in `walls_file` (Standard `~/.ros/petoi_walls.json`) gespeichert und beim Start wieder geladen.
- Veröffentlicht `grid/state` (`GridState`, latched) regelmäßig und bei jeder Änderung. Enthält Gitter, Linien, Ziel (`GOAL`) und Roboterzelle (`ROBOT`).

#### `planner_node.py` (Node `path_planner`)

Berechnet auf Anfrage den Weg.

- Service `planner/plan` (`PlanPath`). Je nach Parameter `strategy`:
  - `outside` (Standard): ruft `outside_planner.plan_outside` auf und liefert Wegpunkte in Metern, dazu die Flags `backward` und `allow_field`.
  - `grid`: A* über das Gitter (`grid.plan`), mit Hindernis-Aufblähung (`inflation_cells`) und Mindestabstand zu Linien (`wall_clearance_m`). Liefert Gitterzellen.
- Die Startzelle wird ggf. an die echte Roboterposition angepasst (`pick_start`), damit keine Linie zwischen Start und Weg liegt.
- Das Ziel darf nicht auf einer Linie liegen und nicht auf einem Hindernis.

#### `motion_controller_node.py` (Node `motion_controller`)

Setzt einzelne Schritte und ganze Wegpunkte in Bewegung um. Das ist der Regelkreis mit der Kamera.

- Action-Server `motion/move_to_waypoint` (`MoveToWaypoint`): fährt zu einem Punkt. Auf jede Bewegung folgt eine Messung. Ist der Punkt zu weit weg, wird gedreht und dann gelaufen. Nahe am Ziel wird langsamer und in kleineren Schritten gefahren.
- Service `motion/step` (`MotionStep`): einzelner Schritt (`forward`, `backward`, `left`, `right`, `stop`) mit Dauer.
- Prüft, ob Befehle wirken (`verify`). Passt die Geschwindigkeiten selbst an (`adapt`, `adapt_gain`).
- Verhindert, dass der Körper (Zone `body_radius` um die Markermitte) das Feld berührt, außer `allow_field` ist gesetzt (`allowed_body_step`).
- Ohne gültige Lokalisierung (`pose_timeout`) wird sofort gestoppt. Ein Schritt wird nie ohne aktuelle Position ausgeführt.
- Sendet die Befehle über den Treiber aus `drivers.py`.

#### `navigator_node.py` (Node `navigator`)

Die übergeordnete Steuerung: Ziel annehmen, planen, fahren, bei Abweichung neu planen.

- Action-Server `navigation/navigate_to_cell` (`NavigateToCell`): das Ziel als Gitterzelle. Die Action ruft den Planer auf und schickt die Wegpunkte einzeln an den Motion-Controller.
- Ziel auch über Topics: `navigation/goal` (`GridCell`, Zeile/Spalte), `navigation/goal_xy` (`GridPoint`, x = Spalte, y = Zeile) und `navigation/cancel` (`Empty`).
- Erkennt, wenn der Roboter den Weg verlassen hat (`deviation_threshold`), wenn ein Hindernis auf dem Weg liegt (`path_blocked`) oder wenn die Lokalisierung verloren geht. Dann wird neu geplant (bis `max_replans`).
- Veröffentlicht `navigation/status` (`NavigationStatus`: Zustand wie `planning`, `driving`, `localization_lost`, `succeeded`, `failed`, `canceled`) und `navigation/path` (`Path`, zum Anzeigen).

#### `auto_node.py` (Node `auto`)

Erkennt Spielsteine im Kamerabild und setzt daraus Ziel und Hindernisse.

- Service `auto/start` (`Trigger`):
  1. Sucht einen **blauen** Stein (Ziel). Ohne blauen Stein bricht die Funktion ab.
  2. Sucht **rote** Steine (Hindernisse) und setzt die betroffenen Gitterknoten als Hindernisse.
  3. Hindernisse aus der letzten Erkennung werden entfernt, Hindernisse, die von Hand gesetzt wurden, bleiben.
  4. Veröffentlicht den blauen Stein als Ziel auf `navigation/goal`.
- Ignoriert Objekte in der Nähe des Roboters (`robot_ignore_m`).
- Benötigt ein Kamerabild, das nicht älter als 2 s ist.

#### `visualization_node.py` (Node `visualization`)

Zeigt das Kamerabild, die Draufsicht und den Zustand an und nimmt Mausklicks entgegen. Veröffentlicht außerdem das gerenderte Bild auf `visualization/image`.

- Zeichnet Feld, Gitter, Hindernisse, Linien, Roboter, Ziel und geplanten Weg (Kamerabild und Draufsicht nebeneinander).
- Tastenbelegung im Fenster (aus `info_lines`/`on_key`):
  - **Linke Maustaste:** Ziel setzen
  - **Rechte Maustaste:** Hindernis setzen oder entfernen
  - `l`: Linienmodus (zwei Klicks = Linie, rechte Maustaste löscht die nächste Linie, `x` löscht alle)
  - `f`: Front des Roboters markieren
  - `p`: Position des Roboters markieren, wenn er verloren ist
  - `a`: automatische Erkennung starten (Auto-Node)
  - `m`: Feld neu kalibrieren
  - `c`: Navigation abbrechen
  - `Esc`: Aktion abbrechen
- Wird über den Parameter `show_window` abgeschaltet. Ohne Bildschirm läuft die Node ohne Fenster.

---

## Übersicht der Nodes und ihrer Schnittstellen

| Node (Executable) | Datei | Wichtigste Ein-/Ausgänge |
|---|---|---|
| `camera_node` | `camera_node.py` | pub `camera/image_raw` |
| `calibration_node` | `calibration_node.py` | sub `camera/image_raw`; pub `field/calibration`; srv `field/calibrate` |
| `localization_node` | `localization_node.py` | sub `camera/image_raw`, `field/calibration`; pub `robot/pose`, `robot/grid_xy`; srv `localization/set_front`, `localization/set_position` |
| `grid_manager_node` | `grid_manager_node.py` | sub `robot/pose`, `navigation/status`; pub `grid/state`; srv `grid/set_cells`, `grid/set_walls` |
| `planner_node` | `planner_node.py` | sub `grid/state`; srv `planner/plan` |
| `motion_controller_node` | `motion_controller_node.py` | sub `robot/pose`; action `motion/move_to_waypoint`; srv `motion/step` |
| `navigator_node` | `navigator_node.py` | sub `robot/pose`, `grid/state`, `navigation/goal`, `navigation/goal_xy`, `navigation/cancel`; pub `navigation/status`, `navigation/path`; action `navigation/navigate_to_cell` |
| `auto_node` | `auto_node.py` | sub `camera/image_raw`, `field/calibration`, `robot/pose`; pub `navigation/goal`; srv `auto/start` |
| `visualization_node` | `visualization_node.py` | sub fast alle; pub `visualization/image`, `navigation/goal`, `navigation/cancel`; Clients für alle Services oben |
| `petoi_subscriber` | `petoi_subscriber.py` | sub `/bittle_01/cmd_vel`; WebSocket zum Roboter |

---

## Hinweise zum Code

- **Fehlende Datei:** `src/petoi_bridge/setup.py` deklariert den Entry Point `petoi_camera = petoi_bridge.petoi_camera:main`. Die Datei `petoi_bridge/petoi_camera.py` existiert in `src/` nicht. Der Befehl ist daher nach dem Build nicht lauffähig. Entweder die Zeile entfernen oder die Datei ergänzen.
- **Hartcodierte Werte:** IP-Adresse des Roboters und Topic-Namen (`/bittle_01/...`) stehen direkt im Code bzw. als Standardwerte. Die IP steht in `petoi_subscriber.py`.
- **Dateien mit Doppelung:** `build/` und `install/` enthalten Kopien der Python-Dateien (und ROS-generierte Message-Module). Änderungen gehören in `src/`.
- **Versionierte `__pycache__`-Dateien:** Im Git-Status sind `.pyc`-Dateien als geändert markiert. Sie sollten nicht versioniert werden (z. B. per `.gitignore`).
