# Anfahren des Zielpunktes
Nach der abgeschlossenen Exploration und dem Erkennen des Zielobjektes muss der EduRob zunächst den Behälter anfahren und in die beiden Zangen des Greifers manövrieren. Da die Anfahrt über den Navstack für diesen Zweck zu unpräzise ist, wurde für diese Aufgabe ein eigener Node geschrieben.

Das Anfahren an das Zielobjekt erfolgt in mehreren Schritten:

1. Zuerst muss sich der Roboter mit dem Greifer zum Zielobjekt ausrichten.
2. Danach muss sich der Roboter dem Zielobjekt annähern.
3. Wenn sich die Orientierung des Roboters zum Zielobjekt verschlechtert, muss die Rotation erneut angepasst werden.
4. Abschließend wird der Greifer geschlossen und der Roboter über den `move_base`-Actionserver zum Ursprung der Map navigiert.

Der Docking-Node veröffentlicht und abonniert dabei die folgenden Topics:

```cpp
    ros::Subscriber sub_action = nh.subscribe("/docking_node/start", 5, starter_callback);
    ros::Subscriber sub_scan = nh.subscribe("/raw_scan", 1000, raw_laser_callback); 
    ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1000);
    ros::Publisher pub_gripper = nh.advertise<std_msgs::Float32>("grabber/angle", 10);
```

Das Andocken wird über die Callback-Funktion `starter_callback` gestartet, welche ausgeführt wird, sobald unter dem Topic `/docking_node/start` der Boolean-Wert `true` veröffentlicht wird.


# Filtern der LaserScans
Eintreffende Laserdaten werden im callback `raw_laser_callback` verarbeitet. Dabei wird wie folgt vorgegegangen:
Zunächst wird eine vordefinierte Anzahl (`NUM_INIT_LOOPS`) von Nachrichten ausgewertet, um die ungefähre Entfernung zum Zielobjekt zu schätzen. Diese Schätzung ist notwendig, um nachfolgende LaserScan-Nachrichten herauszufiltern, die das Zielobjekt überhaupt nicht enthalten.
```cpp
void raw_laser_callback(const sensor_msgs::LaserScan::ConstPtr& scan_in){
    if(current_init_iter < NUM_INIT_LOOPS){
        float min_of_all_scans = scan_in->ranges[0];
        for (size_t i = 0; i < scan_in->ranges.size(); ++i) {
            float range = scan_in->ranges[i];
            if (range < min_of_all_scans) {
                min_of_all_scans = range;
            }
        }
        if(min_of_all_scans < approx_start_dist_barrel){
            approx_start_dist_barrel = min_of_all_scans;
        }
        current_init_iter++;
        return;
    }

    float min_of_all_scans = scan_in->ranges[0];
    for (size_t i = 0; i < scan_in->ranges.size(); ++i) {
        float range = scan_in->ranges[i];
        if (range < min_of_all_scans) {
            min_of_all_scans = range;
            current_angle = scan_in->angle_min + i * scan_in->angle_increment;
        }
    }

    if(min_of_all_scans < approx_start_dist_barrel + TOLERANCE_TO_BARREL){
        current_dist = min_of_all_scans;
        got_first_scan = true;
    }
}
```
Die erste if-Abzweigung bestimmt aus den LaserScan-Daten einen minimalen Abstand und speichert diesen in `approx_start_dist_barrel`. Ist der Minimalwert in späteren Scans wesentlich höher als `approx_start_dist_barrel`, können diese ignoriert werden, da das Zielobjekt nicht getroffen wurde.
Anschließend wird aus der eintreffenden LaserScan-Message das Minimum bestimmt und falls dieses abzgl. einer Toleranz kleiner als der initial geschätze Abstand ist, der aktuelle Abstand zum Zielobjekt aktualisiert.
# Korrektur des Abstandes und Orientierung


Das Anfahren des Zielobjektes wird in der folgenden `while`-Schleife realisiert:
```cpp
    while(ros::ok() && (std::fabs(current_dist) > DIST_TO_BARREL_M || std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE))){
        while(ros::ok() && std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE)){
            correct_attitude(pub);
        }
        while(std::fabs(current_dist) > DIST_TO_BARREL_M && ros::ok()){
            move_to_barrel(pub);
            if(std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE)){
                break;
            }
        }
    }
```
Diese wird durchgeführt, solange die aktuelle Distanz größer als die Zieldistanz ist oder die Ausrichtung zum Ziel noch einen Toleranzwert überschreitet.
Die verschachtelten `while`-Schleifen korrigieren mit der Prozedur `correct_attitude` und `move_to_barrel` zunächst die Ausrichtung vom EduRob zum Ziel und bewegen den Roboter mit dem Greifer gewandt zum Barrel. Sollte sich während der Anfahrt die Orientierung wieder verschlechtern, wird aus der zweiten inneren Schleife ausgebrochen und die Orientierung erneut korrigiert bis sie unter der Fehlertoleranz liegt.
\
Ist das Anfahren abgeschlossen, wird der EduRob zunächst gestoppt und eine Nachricht zum Schließen des Greifers veröffentlicht:
```cpp
    std_msgs::Float32 grapper_msg;
    grapper_msg.data = GRIP_CLOSE;

    for(int i = 0; i < RESENDS; i++){
        pub_gripper.publish(grapper_msg);
        grab_rate.sleep();
        ros::spinOnce();
    }
```
Dabei entspricht der Wert `GRIP_CLOSE` einer Stellung von 240 bis 270 Grad. Hierbei besteht ohne Force-Feedback die Gefahr, auf dem EduRob einen Brown-Out zu verursachen, falls der Winkel zu klein gewählt wird und der Greifer einen zu hohen Strom zieht.

# MoveBase-Actionserver
Über einen `MoveBaseClient` wird der Ursprung der Map als Zielpose für den Navigation-Stack gesetzt, woraufhin der EduRob das Barrel zurück zur Startposition bringt und über das Greifer-Topic absetzt.

```cpp
    MoveBaseClient ac("move_base", true);
    //wait for the action server to come up
    while(!ac.waitForServer(ros::Duration(5.0))){
      ROS_INFO("Waiting for the move_base action server to come up");
    }
    move_base_msgs::MoveBaseGoal goal;
    //we'll send a goal to the robot to move 1 meter forward
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = 0.0;
    goal.target_pose.pose.position.y = 0.0;
    goal.target_pose.pose.orientation.w = 1.0;
    ROS_INFO("Sending goal");
    ac.sendGoal(goal);
    ac.waitForResult();
```

# Offene ToDos
In der Callback-Funktion `barrel_pose_callback` ist eine unvollständige Implementierung des Anfahrens des Zielobjektes zu finden. Wird vom Detection-Node eine Nachrichten unter dem Topic `/docking_node/goal_position` veröffentlicht, berechnet dieses Callback eine Pose, welche 30cm entfernt vom erkannten Ziel in Richtung des EduRob liegt. Diese wird anschließend mittels des `move_base`-Nodes angefahren.
\
Eine weitere Idee war es, die erkannte Position an den Service `make_plan` des `move_base`-Nodes zu übergeben und auf eine `nav_msgs/Path.msg`-Nachricht zu warten. Diese Nachricht erhält ein Array von Posen auf der Trajektorie zum Ziel. Dieses Array kann interativ durchlaufen werden und die Pose in 30cm Entfernung zum Ziel gefunden werden. Diese wird anschließend dem `move_base`-Actionserver übergeben und der EduRob steuert die nächste Umgebung des Zielobjektes an. Im Vergleich zum ersten Ansatz wäre hier auch garantiert, dass dieser Punkt frei und unverdeckt zum Ziel ist.