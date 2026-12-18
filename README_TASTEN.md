# Tastenkürzel und Mausaktionen

Nur die Tasten und was sie auslösen.

## Pocketbot: Live-Fenster (`pocketboy/pocketbot_final/field/vision.py --cam 0`)

| Taste / Aktion | Befehl |
|---|---|
| Linksklick auf das Feld | Pocketbot-Position setzen (nächster Schnittpunkt, nur wenn der AprilTag nicht sichtbar ist) |
| `h` | Kopfrichtung des manuell gesetzten Pocketbots weiterdrehen (N → E → S → W) |
| `c` | Manuell gesetzte Pocketbot-Position löschen |
| `p` | Sokoban prüfen: ist das Feld lösbar? Blaue Steine sind Hindernisse |
| `s` | Aktuelles Kamerabild als `frame_NN.png` speichern |
| `q` | Beenden |

## Pocketbot: Kalibrierung und Einrichtung (`pocketboy/pocketbot_final/field/`)

| Programm | Taste / Aktion | Befehl |
|---|---|---|
| `setup_field.py` | Leertaste | Gitter erkennen und Feld speichern |
| `setup_field.py` | `q` | Abbrechen |
| `setup_field.py` | beliebige Taste | Draufsicht-Fenster schließen (nach erfolgreicher Erkennung) |
| `detect_caps.py` | `s` | Aktuelles Bild speichern (zum Einstellen der Parameter) |
| `detect_caps.py` | `q` | Beenden |
| `robots.py` | `q` | Beenden |
| `calib/capture.py` | Leertaste oder `s` | Schachbrett-Bild für die Kamerakalibrierung speichern |
| `calib/capture.py` | `q` | Beenden |

## Petoi: Navigations-Visualisierung (`src/petoi_nav/petoi_nav/visualization_node.py`)

| Taste / Aktion | Befehl |
|---|---|
| Linksklick | Ziel setzen (Gitterknoten) |
| Rechtsklick | Hindernis setzen oder entfernen (Gitterknoten) |
| `a` / `A` | Automatisch: blauen Stein als Ziel und rote Objekte als Hindernisse übernehmen |
| `m` | Manuelle Kalibrierung starten (4 Ecken anklicken) |
| `f` | Frontmodus: nächster Linksklick markiert die Vorderseite des Roboters (Greifer) |
| `p` | Positionsmodus: nächster Linksklick markiert die Roboterposition (wenn er verloren ist) |
| `l` | Linienmodus ein/aus |
| Linienmodus: Linksklick (2×) | Linie zeichnen, die nicht gekreuzt werden darf |
| Linienmodus: Rechtsklick | Nächste Linie löschen |
| Linienmodus: `x` | Alle Linien löschen |
| `v` | Wegprüfung: ist das gesetzte Ziel über freie Knoten erreichbar? Blaue und rote Steine blockieren |
| `c` | Laufende Fahrt abbrechen |
| `Esc` | Modus verlassen / letzten Punkt einer Linie verwerfen |

## Petoi: Manuelle Kalibrierung (4 Ecken, `petoi_nav/field.py`)

| Taste / Aktion | Befehl |
|---|---|
| Linksklick (4×) | Feldecken setzen |
| `Enter` | Bestätigen, wenn 4 Ecken gesetzt sind |
| `Backspace` / `Entf` | Letzte Ecke entfernen |
| `Esc` | Abbrechen |

## Kamera-Suche (`find_cameras.py`)

| Taste | Befehl |
|---|---|
| `q` oder `Esc` | Kamera-Vorschau beenden |
