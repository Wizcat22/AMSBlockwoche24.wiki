# Teammitglieder
- Dennis Drögehoff
- Kevin Drögehoff
- Aydin Seven

# ROS-Pakete

- [RPLidar_ros](https://wiki.ros.org/rplidar) für Laser-Daten
- [gmapping](https://wiki.ros.org/gmapping) für Kartenerstellung und Lokalisierung
- [explore_lite](https://wiki.ros.org/explore_lite) für automatische Kartenerkundung
- [map_server](https://wiki.ros.org/map_server) für Kartenspeicherung

## Erzeugung der Umgebungskarte

Für die Erzeugung der Umgebungskarte wird der Laser Scanner RPLIDAR A1 benötigt, der Laserdaten bereitstellt. Die Laserdaten werden unter dem ROS-Topic [/laser/scan](https://docs.ros.org/en/api/sensor_msgs/html/msg/LaserScan.html) zur Verfügung gestellt.

Als SLAM-Algorithmus kann **gmapping** als ROS-Node verwendet werden. **iris-lama** ist ohne Änderungen im Paket nicht nutzbar, da es mehr Daten zur Verfügung stellt als explore-lite nutzen kann. Beide SLAM Pakete erwarten `/scan` als Laserdaten-Topic, daher muss dort ein Remapping erfolgen. Iris-Lama hat dies im Code festgelegt, daher muss dort der Code ebenfalls bearbeitet werden. \
Mit den ROS-Paketen lässt sich aus den Laserscan-Daten eine 2D-Karte der Umgebung erstellen. Neben der Kartenerstellung ist auch die Lokalisierung des Roboters innerhalb der Karte möglich. In gmapping ist jedoch nur beides zusammen möglich, d.h. man muss für Lokalisierung **ohne Kartenerstellung** ein anderes Paket nutzen, z.B. [AMCL](https://wiki.ros.org/amcl).

```
roslaunch rplidar_ros rplidar_a1.launch

rosrun gmapping slam_gmapping scan:=/laser/scan
```

## Autonome Erkundung der Umgebung

Für die autonome Erkundung der unbekannten Umgebung kann die ROS-Node **explore-lite** eingesetzt werden. Hierbei wird die Karte benutzt, um freie Bereiche zu identifizieren, welche als ["frontiers"](https://docs.ros.org/en/api/visualization_msgs/html/msg/MarkerArray.html) bezeichnet werden. Diese werden mit Hilfe von Navigationszielen (markers) per `move_base` angesteuert.

`roslaunch explore explore.launch` startet explore_lite und map_saver Nodes:
```
<launch>
    <!-- Explore Lite -->
    <include file="$(find explore_lite)/launch/explore.launch"/>

    <!-- Save Map --> 
    <node pkg="explore" type="save_post_shutdown.py" name="save_post_shutdown" output="screen"/>
</launch>
```
## Visualisierung der Karte

Für die Visualisierung der Karte kommt **RViz** zum Einsatz. In RViz lassen sich die Topics `LaserScan`, `Map` und `MarkerArray` hinzufügen, um die Erstellung der Karte zu beobachten.

`rosrun rviz rviz`

## Speicherung der Karte

Für die Speicherung der Karte wird die ROS-Node **map_server** benutzt. Dabei wird je eine ".yaml" und ".pgm" Datei in einem Ordner abgelegt. In der yaml Datei sind Parameter gespeichert, in der PGM Datei ist die Karte als Bild gespeichert. Damit Map-Daten abgespeichert werden können, darf die SLAM-Node noch nicht beendet worden sein, da dies die Map sofort zurücksetzt.

`rosrun map_server map_saver -f ~catkin_ws/src/explore/maps`

# Änderungen am Code
## explore_lite Paket

Hier wurde die Datei [`/explore_lite/src/explore.cpp`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads) bearbeitet, im [Header](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L38) die packages `ros.h` sowie `std_msgs` hinzugefügt:
```
#include <explore/explore.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <thread>
```
um in der Funktion [`stop()`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L292) eine String-Message in das Topic `/explore_lite_logs` zu veröffentlichen:
```
void Explore::stop()
{
  move_base_client_.cancelAllGoals();
  exploring_timer_.stop();
  ROS_INFO("Exploration stopped.");

  // Sende die Log-Nachricht an das Topic 
  std_msgs::String msg;
  msg.data = "Exploration stopped.";
  log_pub_.publish(msg);
}
```
Diese gibt eine Nachricht aus, sobald die Map komplett erkundet worden ist, d.h. wenn keine weiteren Marker/Frontiers mehr vorhanden sind. Dafür mussten noch [Zeile 53](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L53) und [83](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore_lite/src/explore.cpp?ref_type=heads#L83) hinzugefügt werden, um den Publisher zu initialisieren:
```
namespace explore
{
  ros::Publisher log_pub_; // Zeile 53
Explore::Explore()
  : private_nh_("~")
  , tf_listener_(ros::Duration(10.0))
  , costmap_client_(private_nh_, relative_nh_, &tf_listener_)
  , move_base_client_("move_base")
  , prev_distance_(0)
  , last_markers_count_(0)
{
...
  // Publisher initialisieren
  log_pub_ = private_nh_.advertise<std_msgs::String>("/explore_lite_log", 10); // Zeile 83
```

## Map Saver Paket

Das Paket wurde nicht geändert, sondern die online verfügbare Version genutzt. Da es die Map nur abspeichert und dann wieder das Programm beendet, muss es lediglich zum Ende hin aktiviert werden. Dies geschieht mit [`/explore/scripts/save_post_shutdown.py`](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads), welches das Topic `/explore_lite_logs` [abonniert](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads#L24) und `rosrun map_server map_saver -f PATH` [aufruft](https://git.inf.fh-dortmund.de/01/mocha005/ams-bw-ws2425/-/blob/main/catkin_ws/src/explore/scripts/save_post_shutdown.py?ref_type=heads#L12), sobald eine Message dort veröffentlicht wird:
```
#!/usr/bin/env python
import rospy
from std_msgs.msg import String
import subprocess
import os

# Ruft map_server map_saver über rosrun in einer shell auf
def save_map():
    rospy.loginfo("Saving map!")
    path = os.path.join(os.path.dirname(__file__), '../maps/map')
    try:
        subprocess.run(['rosrun','map_server','map_saver','-f',path])
        print(subprocess.list2cmdline(['rosrun','map_server','map_saver','-f',path]))
    except Exception as e:
        print(e)

def log_message_callback(msg):
    rospy.loginfo("Received log message: %s", msg.data)
    save_map()

if __name__=="__main__":
    rospy.init_node("map_saver")
    try:
        rospy.Subscriber('/explore_lite_log', String, log_message_callback)
        rospy.spin()

    except rospy.ROSInterruptException:
        rospy.loginfo("Interrupt received!")

```
Dies geschieht nur am Ende der Erkundung. Eine Alternative über `rospy.on_shutdown()` funktioniert nicht, da die Map bei Shutdown vor Abspeichern bereits zurückgesetzt wird. Ein Timeout funktioniert ebenfalls nicht, da die Erkundung oftmals stockt und dann lange keine Daten sendet, was ein frühzeitiges Auslösen bedeutet. 