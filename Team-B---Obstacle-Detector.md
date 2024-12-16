# Objekterkennung mit ROS CPP

## Teammitglieder

- Hanna Langenberg  
- Dominik Elfenkämper  
- Mohamed Chamharouch Aukili  

## Zielsetzung

Das Ziel des Arbeitspakets für das Team B im Rahmen des CRNB-Projekts in der Rettungsrobotik im Modul AMS (Autonome Mobile Systeme) der Blockwoche 2 im Wintersemester 2024/2025 bestand aus der Entwicklung einer Objekterkennung. Diese sollte es dem Roboter ermöglichen, ein Fass mit Gefahrengut zuverlässig zu identifizieren, zu lokalisieren und zum Ausgangspunkt zurückzubringen. Im Rahmen der Erkundung (*Team A1 – Exploration*) ist es das Ziel, das Gefahrengut zu detektieren (*Team B - Obstacle Detector*), um nach Abschluss der Erkundung zu dessen Position navigieren (*Team A2 – Navigation*) zu können. Der installierte Greifer (*Team C – Grabber*) am EduRob dient dem Zweck das Fass zu greifen und in eine nicht-kritische Position (Startpunkt) zu transportieren.

---

## Vorgehensweise

### Recherche und Auswahl eines geeigneten ROS-Objekterkennungsprojekts

Nach einer Analyse möglicher Ansätze haben wir uns für das Open-Source-ROS-Projekt **obstacle_detector** von Mateusz Przybyla entschieden ([GitHub-Link](https://github.com/tysik/obstacle_detector)). Diese Repository wurde ursprünglich für die Erkennung zylindrischer Hindernisse mittels zweier Laserscanner (vorne und hinten) entwickelt.

Das Projekt umfasst die folgenden 4 Komponenten bzw. Nodes:
1. **Scans Merger:** Zusammenführung der Daten der beiden Laserscanner.  
2. **Obstacle Extractor:** Analyse der Laserdaten zur Identifikation von Hindernissen.  
3. **Obstacle Tracker:** Verfolgung der erkannten Hindernisse.  
4. **Obstacle Publisher:** Veröffentlichung von virtuellen Hindernissen zu Testzwecken.  

---

## Anpassungen und Herausforderungen

### Probleme bei der Integration

1. **Einsatz eines einzigen Laserscanners:**  
   - **Korrektur:** Ursprünglich war der Node `scans_merger` für zwei Laserscanner konzipiert. Wir mussten daher einen der beiden Topic-Namen anpassen. Der `scans_merger`-Node bleibt aktiv, aber wir haben ihn so modifiziert, dass das Topic `scan` statt `front_scan` abonniert wird. Der `rear_scan` wird nicht genutzt.
2. **Falsch erkannte Hindernisse:**  
   - Ecken und dünne Wände wurden aufgrund von Rauschen und schlechter Sensor-Genauigkeit als Hindernisse markiert. Dies erforderte eine Anpassung der Parameter für die Hindernisgröße:
     - Einführung eines minimalen Radius-Parameters `p_min_circle_radius_`, um kleine Objekte auszuschließen.
     - Fine-Tuning des maximalen Radius-Parameters `p_max_circle_radius_`.

3. **Transformation der Positionsdaten:**  
   - Die Berechnung globaler Koordinaten war sehr rechenintensiv. Dies führte zu Verzögerungen in der Objekterkennung, weshalb wir alternative Ansätze zur effizienteren Datenverarbeitung untersuchten.

4. **Schreibrechte im geklonten Repository:**  
   - Um den Code lokal anzupassen, wurde die VSC (Visual Studio Code)-Erweiterung *Save as Root* verwendet, da Schreibrechte in der Standardkonfiguration fehlten.

---

### Implementierung der Objekterkennung

#### **Scans Merger**

**Dateien:** `scans_merger.h` & `scans_merger.cpp`

Die ursprüngliche Konfiguration sieht vor, dass Daten aus zwei Laserscannern (Front- und Rear-Scanner) zusammengeführt werden. Der entsprechende Code-Ausschnitt ist wie folgt implementiert:

```cpp
front_scan_sub_ = nh_.subscribe("front_scan", 10, &ScansMerger::frontScanCallback, this);
rear_scan_sub_ = nh_.subscribe("rear_scan", 10, &ScansMerger::rearScanCallback, this);
```

Da in unserem Projekt nur ein Laserscanner verwendet wurde, haben wir die `front_scan_sub_` angepasst, um direkt das Topic `scan` zu abonnieren:

```cpp
front_scan_sub_ = nh_.subscribe("scan", 10, &ScansMerger::frontScanCallback, this);
```

Der `rear_scan_sub_` wird nicht genutzt. Die Klasse `ScansMerger` bleibt somit aktiv und stellt die Verbindung zum Laserscanner her. Das Scans_Merger-Panel (für RViz) wurde jedoch deaktiviert, da es in unserer Konfiguration nicht benötigt wird.

---

#### **Obstacle Extractor**

**Dateien:** `obstacle_extractor.h` & `obstacle_extractor.cpp`

- **Funktion:** Analyse und Gruppierung der Laserdaten zur Hinderniserkennung basierend auf Krümmung und Größe der Segmente.
- **Herausforderung:** Präzise Parametereinstellung zur Verbesserung der Objekterkennung.
- **Lösung:** 
  - Definition eines minimalen und maximalen Radius zur Hindernisfilterung.
  - Verbesserte Datenfilterung zur Reduzierung von Rauschen.

Die Komponente wertet die Laserscannerdaten aus und identifiziert Hindernispunkte. Anpassungen zur Präzisierung umfassen:

```cpp
// if (circle.radius < p_max_circle_radius_) {
if (circle.radius > p_min_circle_radius_ && circle.radius < p_max_circle_radius_) { ... }
```

Durch die Einführung von `p_min_circle_radius_` werden kleinere Objekte gefiltert, was die Detektion robuster macht. Diese Anpassungen ermöglichen eine zuverlässigere Identifikation des Zielobjekts, indem unerwünschte Objekte rausgefiltert und die Position des Ziels konsistent erfasst wird.

---

#### **Tracked Obstacle (tracked_obstacle.h)**

**Dateien:** `tracked_obstacle.h`

Jedes Hindernis wird als Instanz der Klasse `TrackedObstacle` erstellt, welche relevante Informationen, wie die Position und die Zeit, wie lange das Objekt sichtbar war, speichert und mit `updateState` aktualisiert. 

- **Zeit im Sichtbereich:**
  - Gespeichert in `seen_time: Time`.
  - Beim ersten Sichtkontakt beginnt das Programm die `seen_time` für das Hindernis hochzuzählen.
  - Verlässt das Hindernis den Sichtbereich, wird das Messen der Zeit gestoppt.
  - Bei erneuter Sichtbarkeit wird die Zeit weiter hochgerechnet.
  - Dadurch erhält das Zielobjekt durchgehend die höchste `seen_time` und wird somit zuverlässig erkannt.
  - Zudem werden so Hindernisse erkannt, die konstant vorhanden sind. Überschreitet die `seen_time` fünf Sekunden, so wird das Hindernis auf `is_persistent_ = True` gesetzt.

- **Speicherverhalten:** 
  - Hindernisse, die nicht persistent sind, bleiben nur gespeichert, solange sie im Sichtfeld des Lasers sind.
  - Persistente Hindernisse sind fest gespeichert. Sie werden dauerhaft verfolgt auch, wenn sie aus dem Sichtfeld verschwinden.
  
- **Positionsdaten:**
  - **Relative Position:** Werden in `local_coordinates: PointStamped` gespeichert und bei jeder Aktualisierung angepasst.
  - **Globale Position:** Beim ersten Erkennen in `map_coordinates: PointStamped` gespeichert und beibehalten für die Zielverfolgung außerhalb des Sichtbereichs.

**Wofür wird die Zeit im Sichtbereich benötigt?**\
Für die Erkennung der zylindrischen Hindernisse ist in der herangezogenen Repository der [Satz des Heron](https://en.wikipedia.org/wiki/Heron%27s_formula) implementiert. Dieser Satz ist eine Spezialform des [Sehnenvierecks](https://de.wikipedia.org/wiki/Sehnenviereck). Die Definition sagt aus, dass die Eckpunkte des Sehnenvierecks alle auf dem Umkreis dieses Vierecks liegen.\
Bild zur Veranschaulichung des Sehnenvierecks: [Bild](https://en.wikipedia.org/wiki/File:Cyclic_quadrilateral.svg)\
Diese Eigenschaft führt allerdings zu Problemen mit den Wänden, die in der Blockwoche verwendet wurden. Diese haben eine Stärke und Krümmung, die gerade groß genug sind, dass der Laserscanner von unglücklichen Positionen aus, diese als Punkte in Form eines 'L' erkennt. Diese werden vom Algorithmus als Sehnenviereck interpretiert, wobei die lange Seite meistens zwischen den definierten min und max-Radien liegt. Daher sind die Parameter `p_min_circle_radius_` und `p_max_circle_radius_` alleine nicht ausreichend, um das Zielobjekt sicher zu identifizieren. Da die fehlerhaften Stellen an den Wänden allerdings immer nur kurz sichtbar sind, haben wir uns dazu entschieden die Sichtzeit für die Objekte zu messen.

Diese Mechanismen gewährleisten eine präzise und beständige Verfolgung des Zielobjekts, indem sie sowohl kurzfristige als auch persistente Hindernisse effektiv verwalten.

---

#### **Obstacle Tracker**

**Dateien:** `obstacle_tracker.h` & `obstacle_tracker.cpp`

Der `obstacle_tracker`-Node ist eine zentrale Komponente zur Erkennung und Verfolgung von Hindernissen im Robotersystem. Er empfängt Rohdaten aus dem Topic `raw_obstacles` und verarbeitet diese mittels eines Kalman-Filters, um die Genauigkeit des Trackings zu verbessern. Der Filter gleicht kleine Positionsabweichungen aus, wodurch sichergestellt wird, dass kontinuierlich dasselbe Hindernis verfolgt wird. Selbst wenn ein Hindernis temporär aus dem Sichtfeld verschwindet, ermöglicht der Tracker eine erneute Zuordnung und Fortsetzung der Verfolgung bei Wiedererkennung.

**Hauptfunktionen:**

1. **Datenverarbeitung und Tracking:**
   - **Eingangsdaten:** Empfang von Rohdaten aus dem Topic `raw_obstacles`.
   - **Kalman-Filter:** Anwendung zur Glättung von Positionsabweichungen und Verbesserung der Verfolgungsgenauigkeit.
   - **Hindernisverwaltung:**
     - Neue Hindernisse werden in eine interne Liste aufgenommen.
     - Der Zustand bekannter Hindernisse wird regelmäßig aktualisiert.
     - Hindernisse, die über einen definierten Zeitraum nicht mehr aktualisiert werden, werden aus der Liste entfernt.

2. **Veröffentlichung der verfolgten Hindernisse:**
   - **Output:** Veröffentlicht die Liste der verfolgten Hindernisse über das ROS-Topic `detected_obstacles`.
   - **Visualisierung:** Ermöglicht die Darstellung der Hindernisse in RViz.

3. **Interaktion mit der Exploration Node:**
   - **Empfang von Signalen:** Wartet auf Nachrichten vom Topic `explore_lite_logs`, die das Ende der Explorationsaufgabe signalisieren.
   - **Zielbestimmung:** Bei Empfang einer solchen Nachricht wird die Funktion `publishNavigationGoalMessages(const std_msgs::String::ConstPtr& msg)` aufgerufen.

**Zielbestimmung:**

In der Funktion `publishNavigationGoalMessages` wird die Liste aller verfolgten Hindernisse durchlaufen. Das Hindernis mit der höchsten `seen_time` wird als Ziel ausgewählt, da dies darauf hinweist, dass es sich wahrscheinlich um das gewünschte Zielobjekt, hier ein Fass mit Gefahrgut, handelt.

**Implementierungsschritte:**

1. **Auswahl des Zielhindernisses:**
   ```cpp
   // Bestimmung des Hindernisses mit der höchsten "seen_time"
   if (!tracked_obstacles_.empty()) {
       for (auto& obstacle : tracked_obstacles_) {
           if (obstacle.seen_time > latest_seen_time) {
               latest_seen_time = obstacle.seen_time;
               latest_obstacle = &obstacle;
           }
       }
   }
   ```

2. **Erstellung und Veröffentlichung der Zielposition:**
   ```cpp
   // Erstellung einer PointStamped-Nachricht mit der globalen Position des Zielhindernisses
   if (latest_obstacle != nullptr) {
       geometry_msgs::PointStamped point_stamped_msg;
       point_stamped_msg.header.stamp = ros::Time::now();
       point_stamped_msg.header.frame_id = "map";
       point_stamped_msg.point = latest_obstacle->map_coordinates.point;
       nav_goal_pub_.publish(point_stamped_msg);
   }
   ```
   - **ROS-Topic:** Die erstellte `PointStamped`-Nachricht wird über das Topic `/docking_node/goal_position` veröffentlicht.
   - **Zweck:** Ermöglicht dem Roboter, das ausgewählte Ziel anzufahren.

**Erweiterungen und Anpassungen:**

- **Persistenz von Hindernissen:** Die Verwaltung der Persistenz (`is_persistent_`) wird innerhalb der **Tracked_Obstacle**-Klasse gehandhabt.
- **Berechnung der Verweildauer:** Die `seen_time` eines Hindernisses wird ebenfalls in der **Tracked_Obstacle**-Klasse berechnet und gepflegt.

**Abschluss der Aufgabe:**

Mit der Veröffentlichung des Navigationsziels über das Topic `/docking_node/goal_position` ist die Aufgabe des Obstacle Tracker Nodes abgeschlossen. Der Tracker sorgt dafür, dass erkannte Hindernisse kontinuierlich überwacht und das relevante Zielobjekt präzise bestimmt wird, wodurch eine effektive und zuverlässige Navigation des Roboters gewährleistet wird.

---

#### **Zusammenfassung:**

Der *Obstacle Tracker* nutzt einen Kalman-Filter zur präzisen Verfolgung von Hindernissen und verwaltet diese in einer dynamische Liste verfolgter Objekte. Er bestimmt das Zielobjekt basierend auf der längsten Sichtzeit (`seen_time`), um so sicherzustellen, dass kein dem Zielobjekt ähnliches Hindernis fälschlicherweise für das Ziel gehalten wird. Dadurch ist die Zielbestimmung zuverlässig, selbst bei temporärem Sichtverlust. Letzlich sendet der *Obstacle Tracker* die Position des erkannten Zielobjekts an den Navigation-Node.

---

#### **Obstacle Publisher**

**Dateien:** `obstacle_publisher.h` & `obstacle_publisher.cpp`

Trotz seines Namens kann der *Obstacle Publisher* ausschließlich virtuelle Hindernisse veröffentlichen, was für unsere Anforderungen nicht relevant war. Ursprünglich war vorgesehen, diese Komponente so anzupassen, dass in ihr potenzielle Ziele gespeichert werden. Alle anderen Hindernisse sollten verworfen werden. Nach Abschluss der *Exploration - Team A1*, sollte der *Obstacle Publisher* dann das Nav-Goal im Topic `/docking_node/goal_position` publishen.

Da es jedoch aufgrund der Implementierung so nicht möglich war, das Zielobjekt eindeutig zu bestimmen, wurde dieser Ansatz verworfen. Stattdessen entschieden wir uns, die gesamte Zielbestimmungslogik direkt in den `obstacle_tracker` zu integrieren, da dort bereits die Verfolgung der Hindernisse implementiert war. Der `obstacle_publisher` wurde daher nicht weiter angepasst und hatte in dieser Umsetzung keinen weiteren Nutzen.

**Zusammenfassung:**  
Aufgrund der Beschränkung auf virtuelle Hindernisse wurde der *Obstacle Publisher* nicht verwendet. Stattdessen wurde die gesamte Zielbestimmungslogik in den `obstacle_tracker`-Node integriert.

---

## Einrichtung der Visualisierung in RViz
Zur Parameterisierung und Visualisierung wurde das Custom Panel aus dem geklonten Repository verwendet und RViz auf unsere Bedürfnisse angepasst. Die Einrichtung erfolgt wie folgt:

1. Installation benötigter ROS-Packages:
   ```bash
   sudo apt install ros-noetic-rviz ros-noetic-rviz-plugin-tutorials
   sudo apt install ros-noetic-navigation ros-noetic-costmap-2d
   sudo apt install ros-noetic-laser-filters ros-noetic-pointcloud-to-laserscan
   ```
2. Kompilierung des Projekts und Sourcing der Workspace-Umgebung:
   ```bash
   catkin build obstacle_detector
   source devel/setup.bash
   ```
3. Laden der RViz-Konfigurationsdatei (`obstacle_detector_teamb.rviz`) aus dem Verzeichnis `src/obstacle_detector/resources`.

---

## Lessons Learned

1. **Anpassungen bestehender ROS-Nodes:**  
   - Die Integration bestehender Nodes erfordert tiefgehende Anpassungen, insbesondere bei abweichender Hardware.

2. **Effiziente Ressourcennutzung:**  
   - Alle Nodes laufen auf einem Raspberry Pi 4 und müssen mit der großen Anzahl an ausgetauschten Nachrichten und einigen ressourcen-intensiven Berechnungen klarkommen. Mit den vorhandenen Ressourcen wurde es stellenweise durchaus eng, und wir mussten uns effizientere Vorgehensweisen überlegen.

3. **Fehler- und Debugging-Strategien:**  
   - Bei Problemen mit der ROS_INFO-Logging-Funktion sind alternative Ansätze (z. B. Nutzung von `ROS_WARN` und `ROS_ERROR`) hilfreich.  

---

## Fazit

Trotz der Herausforderungen konnte eine robuste Objekterkennung mit der eingebauten Hardware realisiert werden. Die gewählten Anpassungen der Nodes ermöglichten die präzise Identifikation und Verfolgung des Gefahrenguts, wodurch der Roboter in der Lage ist, das Fass (hier genannt Hindernis/Objekt) erfolgreich zu lokalisieren und zu transportieren.