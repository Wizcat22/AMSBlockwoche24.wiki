---
title: Exploration
---
# Teammitglieder
- Dennis Drögehoff
- Kevin Drögehoff
- Aydin Seven


# ROS-Pakete

- [RPLidar_ros](https://wiki.ros.org/rplidar) für Laser-Daten
- [gmapping](https://wiki.ros.org/gmapping) für Kartenerstellung und Lokalisierung
- [explore_lite](https://wiki.ros.org/explore_lite) für automatische Kartenerkundung
- [map_server](https://wiki.ros.org/map_server) für Kartenspeicherung

# Erzeugung der Umgebungskarte

Für die Erzeugung der Umgebungskarte wird der Laser Scanner RPLIDAR A1 benötigt, der Laserdaten bereitstellt. Die Laserdaten werden unter dem ROS-Topic [/laser/scan](https://docs.ros.org/en/api/sensor_msgs/html/msg/LaserScan.html) zur Verfügung gestellt.

Als SLAM-Algorithmus kann **gmapping** als ROS-Node verwendet werden. **iris-lama** ist ohne Änderungen im Paket nicht nutzbar, da es mehr Daten zur Verfügung stellt als explore-lite nutzen kann. Beide SLAM Pakete erwarten `/scan` als Laserdaten-Topic, daher muss dort ein Remapping erfolgen. Iris-Lama hat dies im Code festgelegt, daher muss dort der Code ebenfalls bearbeitet werden. \
Mit den ROS-Paketen lässt sich aus den Laserscan-Daten eine 2D-Karte der Umgebung erstellen. Neben der Kartenerstellung ist auch die Lokalisierung des Roboters innerhalb der Karte möglich. In gmapping ist jedoch nur beides zusammen möglich, d.h. man muss für Lokalisierung **ohne Kartenerstellung** ein anderes Paket nutzen.

```
roslaunch rplidar_ros rplidar_a1.launch

rosrun iris_lama_ros slam2d_ros scan_topic:=/laser/scan (nicht getestet)
rosrun gmapping slam_gmapping scan:=/laser/scan
```

# Autonome Erkundung der Umgebung

Für die autonome Erkundung der unbekannten Umgebung kann die ROS-Node **explore-lite** eingesetzt werden. Hierbei wird die Karte benutzt, um freie Bereiche zu identifizieren, welche als ["frontiers"](https://docs.ros.org/en/api/visualization_msgs/html/msg/MarkerArray.html) bezeichnet werden. Diese werden mit Hilfe von Navigationszielen (markers) per `move_base` angesteuert.

`roslaunch explore explore.launch` startet explore_lite und map_saver Nodes.

# Visualisierung der Karte

Für die Visualisierung der Karte kommt **RViz** zum Einsatz. In RViz lassen sich die Topics `LaserScan`, `Map` und `MarkerArray` hinzufügen, um die Erstellung der Karte zu beobachten.

`rosrun rviz rviz`

# Speicherung der Karte

Für die Speicherung der Karte kann die ROS-Node **map_server** benutzt werden. Dabei wird ein ".yaml" und ".pgm" File in einem Ordner abgelegt, nachdem die Karte vollständig erkundet wurde. In der yaml Datei sind Parameter gespeichert, in der PGM Datei ist die Karte als Bild gespeichert.

`rosrun map_server map_saver -f ~catkin_ws/src/explore/my_map`

# Änderungen am Code
## explore_lite Paket

Hier wurde die Datei [`/explore_lite/src/explore.cpp`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads) bearbeitet, im [Header](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L38) die packages `ros.h` sowie `std_msgs` hinzugefügt, um in der Funktion [`stop()`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L292) eine String-Message in das Topic `/explore_lite_logs` zu veröffentlichen. Diese gibt eine Nachricht aus, sobald die Map komplett erstellt worden ist. Dafür mussten noch [Zeile 53](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L53) und [83](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L83) hinzugefügt werden, um den Publisher zu initialisieren.

## Map Saver Paket

Das Paket wurde nicht geändert, sondern die online verfügbare Version genutzt. Da es die Map nur abspeichert und dann wieder das Programm beendet, muss es lediglich zum Ende hin aktiviert werden. Dies geschieht mit [`/explore/scripts/save_post_shutdown.py`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads), welches das Topic `/explore_lite_logs` [abonniert](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads#L24) und `rosrun map_server map_saver -f PATH` [aufruft](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads#L12), sobald eine Message dort veröffentlicht wird. Dies geschieht nur am Ende der Erkundung. Eine Alternative über `rospy.on_shutdown()` funktioniert nicht, da die Map bei Shutdown vor Abspeichern bereits zurückgesetzt wird. Ein Timeout funktioniert ebenfalls nicht, da die Erkundung oftmals stockt und dann lange keine Daten sendet, was ein frühzeitiges Auslösen bedeutet. 