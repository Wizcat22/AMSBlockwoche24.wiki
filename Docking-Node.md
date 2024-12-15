Nach der abgeschlossenen Exploration und dem Erkennen des Zielobjektes, muss der EduRob zunächst den Behälter anfahren und in die beiden Zangen des Greifers manövrieren. Da die Anfahrt über den Navstack für diesen Zweck zu unpräzise ist, wurde für diese Aufgabe ein eigener Node geschrieben.

Das Anfahren an das Zielobjekt erfolgt in mehreren Schritten:

1. Zuerst muss sich der Roboter mit dem Greifarm zu dem Zielobjekt ausrichten.
2. Danach muss sich der Roboter dem Zielobjekt annähern.
3. Wenn sich die Orientierung des Roboters zu dem Zielobjekt verschlechtert, muss die Rotation wieder angepasst werden
4. Abschließend wird der Greifer geschlossen und über den `move_base`-Actionserver zum Ursprung der Map navigiert.

Der Docking-Node veröffentlicht und abbonniert dabei die folgenden Topics:

```cpp
    ros::Subscriber sub_action = nh.subscribe("/docking_node/start", 5, starter_callback);
    ros::Subscriber sub_scan = nh.subscribe("/raw_scan", 1000, raw_laser_callback); 
    ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1000);
    ros::Publisher pub_gripper = nh.advertise<std_msgs::Float32>("grabber/angle", 10);
```

* Um das Andocken zu starten, existiert die Prozedur `starter_callback`, welche darauf lauscht, dass unter dem Topic `/docking_node/start` der Boolean-Wert `true` veröffentlicht wird.
