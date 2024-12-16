
---
# **Teammitglieder**

* Sebastian Rosewick
* David Czekalla
* Alexander Riefel

# **ROS-Pakete**

* RPLidar ROS: ROS Treiber für den Laserscanner (https://github.com/Slamtec/rplidar_ros)
* rosserial_server: Serielle Kommunikation mit dem ESP32 des EduRobs (https://wiki.ros.org/rosserial_server)
* gmapping: Slam-Node der direkt kompatibel zu ExploreLite ist (https://github.com/iris-ua/iris_lama_ros)
* move_base: Globaler und lokaler Pfad-Planer inkl. Cost-Maps (https://wiki.ros.org/move_base)

---
# **Einrichten des EduRobs**
Bevor der Navigation-Stack installiert und eingerichtet werden kann, wurde getestet, wie der EduRob auf Twist-Kommandos mittels `teleop_twist_keyboard` reagiert und die seriellen Ausgaben des Odometrie-Tasks kontrolliert. Dabei fiel auf, dass die Geschwindigkeit in y-Richtung, sowie die Drehgeschwindigkeit um die Hochachse invertiert sind. Dies wird in der Datei `kinematik.cpp` wie folgt angepasst:

In der Matrix `kinematik`, welche die Robotergeschwindigkeiten v<sub>x</sub>, v<sub>y</sub> und theta auf die Radgeschwindigkeiten abbildet, werden in der zweiten und dritten Spalte die Vorzeichen getauscht.
```math
kinematik = \begin{bmatrix} 
    1 & \color{red}{\textsf{-}} \color{black}{1} & \color{red}{\textsf{-}} \color{black}{(l1 + l2)} \\
    1 & \color{red}{\textsf{+}} \color{black}{1} & \color{red}{\textsf{+}} \color{black}{(l1 + l2)} \\
    1 & \color{red}{\textsf{-}} \color{black}{1} & \color{red}{\textsf{+}} \color{black}{(l1 + l2)} \\
    1 & \color{red}{\textsf{+}} \color{black}{1} & \color{red}{\textsf{-}} \color{black}{(l1 + l2)}
   \end{bmatrix}
```
\
In der Matrix `kinematikInv`, die Radgeschwindigkeiten auf Robotergeschwindigkeiten abbildet, werden die Vorzeichen der zweiten und dritten Zeile getauscht.
```math
kinematikInv = \begin{bmatrix} 
    1 & 1 & 1 & 1 \\
    \color{red}{\textsf{-}}  \color{black}{1} & \color{red}{\textsf{+}}  \color{black}{1} & \color{red}{\textsf{-}}  \color{black}{1} & \color{red}{\textsf{+}}  \color{black}{1} \\
    \color{red}{\textsf{-}}  \color{black}{\frac{1}{l1 + l2}} & \color{red}{\textsf{+}} \color{black}{\frac{1}{l1 + l2}} & \color{red}{\textsf{+}} \color{black}{\frac{1}{l1 + l2}} &  \color{red}{\textsf{-}}  \color{black}{\frac{1}{l1 + l2}}
   \end{bmatrix}
```
\
Als nächstes wurde in der Usercode-Sektion in `EduRob.ino` eine Prozedur geschrieben, welche den EduRob 1,5m vorwärts fahren lässt. Mit einem Maßband wurde die tatsächlich gefahrene Distanz gemessen. Dabei zeigte sich eine Differenz von ~41cm. Nachdem auch eine Kontrolle der eingetragenen Radradien keine Verbesserung brachte, wurde der Radradius in `parameter.h` mit einem Korrekturfaktor von `109/150.0` angepasst, woraufhin sich die angezeigten Odometriewerte ausreichend gut verbesserten. Eine mögliche Ursache für die Ungenauigkeiten kann in der Untersetzung durch die Motorengetriebe liegen. Des Weiteren trat bei holonomen Fahrmanövern, sowie der Drehung um die z-Achse ein relativ großer Schlupf an den Rädern auf.

# **Parametrisierung des NavStacks**

* Als LocalPlanner wird `TebLocalPlannerROS` aus dem Paket `move_base` verwendet.
* Innerhalb der `base_local_planner_params.yaml` werden die maximalen Translations- und Rotationsgeschwindigkeiten aus dem Header `parameter.h` übernommen:

  ```yaml
  acc_lim_x: 0.7 #(double, default: 0.5) Maximum translational acceleration of the robot in meters/sec^2
  acc_lim_y: 0.7 #(double, default: 0.0) Maximum strafing velocity of the robot
  acc_lim_theta: 1.5 #(double, default: 0.5) Maximum angular acceleration of the robot in radians/sec^2
  max_vel_x: 0.4 #(double, default: 0.4)Maximum translational velocity of the robot in meters/sec
  max_vel_x_backwards: 0.2 #(double, default: 0.2) Maximum absolute translational velocity of the robot while driving backwards in meters/sec. See optimization parameter weight_kinematics_forward_drive
  max_vel_theta: 1.5 #(double, default: 0.3) Maximum angular velocity of the robot in radians/sec
  ```
* Für die Hindernisvermeidung sind folgende Parameter in `base_local_planner_params.yaml` relevant:
```
#Obstacle Parameters
min_obstacle_dist: 0.06 #(double, default: 0.5) Minimum desired separation from obstacles in meters
inflation_dist: 0.04 #(double, default: 0.6) Buffer zone around obstacles with non-zero penalty costs (should be larger than min_obstacle_dist in order to take effect). Also refer to the weight weight_inflation.

```
* `min_obstacle_dist` stellt den minimalen Abstand zu Hindernissen dar und wurde auf 6cm gesetzt. Die Breite des Inflation-Layers für den Local-Planner wird mit `inflation_dist` bestimmt. Eine Breite von 4cm hat sich als praktikabel erwiesen, sodass der EduRob auch noch durch enge Passagen manövrieren kann.

* Der Footprint berücksichtigt den angebrachten Greifarm (innerhalb der `base_local_planner_params.yaml` und `costmap_common_params.yaml`)

  ```
  #(neu)
  footprint_model/vertices: [
        [0.20, 0.105],
        [-0.20, 0.105],
        [-0.20, -0.105],
        [0.20, -0.105]
      ]
  #(alt)
  footprint_model/vertices: [
        [0.15, 0.105],
        [-0.15, 0.105],
        [-0.15, -0.105],
        [0.15, -0.105]
      ]
  ```
* Als Zieltoleranz (Radius in welchem ein Ziel anerkannt wird) wird 8cm festgelegt: `xy_goal_tolerance=0.08 #(vorher 0.2)`
* Um Rechenzeit einzusparen wird die Anzahl der aufgerufenen Iterationen des Trajektorien-Optimierers während der Navigation von den Standardwerten herabgesetzt.
```
# Optimization Parameters
no_inner_iterations: 3 #(int, default: 5) Number of actual solver iterations called in each outerloop iteration. See param no_outer_iterations.
no_outer_iterations: 2 #(int, default: 4) Each outerloop iteration automatically resizes the trajectory according to the desired temporal resolution dt_ref and invokes the internal optimizer (that performs no_inner_iterations). The total number of solver iterations in each planning cycle is therefore the product of both values.
```

* Für die lokale Pfadplanung werden die Via-Points verwendet, welche vom Global-Planner zur Verfügung gestellt werden, um nah an der globalen Trajektorie zu bleiben.

  ```
  global_plan_viapoint_sep: 0.1 #(double, default: -0.1 (disabled)) If positive, via-points are extrected from the global plan (path-following mode)
  ```
* Das Strafing durch die holonomen Fahreigenschaften kann ebenfalls konfiguriert werden. Mit dem folgenden Parameter werden nicht-holonome Fahrmanöver (entsprechend eines Diff-Drive Roboters) gewichtet. Dadurch wird verhindert, dass der EduRob längere Strecken seitwärts zurücklegt, da hier mehr Schlupf auftritt. Trotzdem muss der Wert niedrig genug gewählt werden, sodass in engen Passagen auf holonome Bewegungen zurückgegriffen wird.

```
weight_kinemactics_nh : 3.5
```

```
 weight_acc_lim_y: 1.0
```

* Innerhalb der Costmap-Parameter für die Local und Global Costmap (`local_costmap_params.yaml` und `global_costmap_params.yaml`) wird die Frequenz, mit welcher die map aktualisiert wird, auf 15Hz gesetzt. Dies entspricht ebenfalls der Frequenz, mit der die Laserdaten vom RPLidar-Node veröffentlicht werden. Die Frequenz mit der die aktualisierten Map-Daten für die Visualisierung gepublished werden, ist niedriger eingestellt, um weiterhin Rechenzeit einzusparen.

  ```
    update_frequency: 15.0
    publish_frequency: 5.0
  ```
* Die Maße der erzeugten Map sollten ungefähr in der Größenordnung des Raumes, in welcher die Navigation durchgeführt wird, liegen. Dafür wird die Map auf 14x14 Meter und eine Zellengröße von 10cm Seitenlänge gesetzt.

  ```
    width: 14.0
    height: 14.0
    resolution: 0.1
  ```
* Um Hindernisse wird ebenfalls ein Inflation-Radius gesetzt, welcher die Kosten für den Roboter erhöht, wenn dieser nah an Hindernisse heranfährt. Für die globale Costmap wird dieser Radius auf 10cm gesetzt. Für die lokale Costmap wird dieser Radius auf 8cm gesetzt, um dem Roboter etwas mehr Freiraum zu geben, wenn dieser aufgrund des Local-Planners den Kurs ändern möchte. Deshalb ist der `cost_scaling_factor` ebenfalls geringer für die local_costmap.

  ```
  #global_costmap_params.yaml
  inflater_layer:
      inflation_radius: 0.10  # vorher 0.125
      cost_scaling_factor: 0.05
  #local_costmap_params.yaml
  inflater_layer:
      inflation_radius: 0.08
      cost_scaling_factor: 0.2
  
  ```

---

# **Umsetzung des Laser Filters**

Bei der Navigation besteht die Problematik, dass das Zielobjekt (das Fass) auch als Hindernis erkannt wird. Um das zu verhindern haben wir beschlossen, zwei verschiedene Laser-Scan Topics zu publishen. Um dies umzusetzen, haben wir das _laser_filters_ Ros-Package verwendet. Dieses Package bietet die Funktionalität [sensor_msgs/LaserScan](http://docs.ros.org/en/api/sensor_msgs/html/msg/LaserScan.html)-Nachrichten nach bestimmten Kriterien zu filtern. Beispielsweise existieren BoxFilter, PolygonFilter oder AngleFilter. Wir verwenden für die Filterung einen AngularBoundsFilter, welcher die Laserdaten auf einen angegebenen Winkelbereich beschränkt. Für diesen Filter kann in der angle_filter_example.yaml ein maximaler und minimaler Winkel (in Radiant) und der entsprechende Typ des Filters angegeben werden.

```
scan_filter_chain:
- name: angle
  type: laser_filters/LaserScanAngularBoundsFilter
  params:
    lower_angle: -2.915 
    upper_angle:  2.915 
```

Hierbei wurde der Standardwert von -1.57 und 1.57 auf -2.915 und 2.915 angehoben, wodurch ein 26 Grad großer Winkel hinter dem Roboter ausgeschnitten wird.

Es werden zwei Ros-Topics für die Laserdaten verwendet:

1. _/raw_scan_ für die ungefilterten Laserdaten, welche vom rp_lidar gepublished werden.
2. _/scan_ für die gefilterten Laserdaten, welche vom Laser Filter gepublished werden.

Damit diese Topics richtig vom Laserfilter erkannt werden, mussten folgende Statements innerhalb von **_scan_to_scan_filter_chain.cpp_** angepasst werden. Innerhalb des Listenkonstruktors der ScanToScanFilterChain-Klasse musste folgende Subscription angepasst werden:

```
scan_sub_(nh_, "raw_scan", 50)
```

Hierbei muss das Topic für die ungefilterten Laserdaten angegeben werden. Um dann die gefilterten Laserdaten auszugeben, muss auch innerhalb des Konstruktors hinterlegt werden unter welchem Topic-Namen die gefilterten Laserdaten gepublished werden.

```cpp
output_pub_ = nh_.advertise<sensor_msgs::LaserScan>("scan", 1000);
```
# Troubleshooting
## Performance Probleme
In Tests ist es zunächst häufig zu Kollisionen mit Wänden und Hindernissen gekommen, obwohl der Hindernisvermeidung eine hohe Priorität zugewiesen wurde. Diese können teilweilse auf die Netzwerklatenz zurückgeführt werden, da der Slam-Algorithmus zu Beginn auf dem Laptop und nicht auf dem Raspberry Pi ausgeführt wurde. Da dies jedoch zu zu späten Updates der Costmaps geführt hat, wurden sämtliche für die Navigation relevanten Nodes ausschließlich auf dem Raspberry Pi ausgeführt. Ebenfalls wurde die Darstellung von Maps, Trajektorien und LaserScans in Rviz auf dem Laptop deutlich reduziert, da dieser Overhead ebenfalls zu Performance-Einbrüchen führte.
## lama_ros und Gmapping
lama_ros bietet die Möglichkeit den Node auf Localization-Only umzustellen, was Performance-Vorteile für die Rückfahrt nach dem Erstellen der Map gehabt hätte. Jedoch erstellt lama_ros die Costmap zu feingranular, als das explore_lite diese Map ohne Anpassungen benutzten könnte. Vorraussetzung ist dabei, dass die Map nur aus Zellen der Werte `EMPTY`, `UNKNOWN` und `LETHAL` besteht. Gmapping erstellt die Map nach diesem Schema und kann sofort mit explore_lite verwendet werden, bietet allerdings nicht die Möglichkeit, das Mapping auszuschalten.