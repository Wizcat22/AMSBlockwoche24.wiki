Nachdem sich der Roboter dem Zielobjekt (dem Fass) nah genug genähert hat, muss der Roboter eine Folge von kontrollierten Schritten durchführen, um sich zum Fass zu orientieren und dieses zu greifen. Da die Anfahrt über den Navstack für diesen Zweck zu unpräzise ist, haben wir uns entschieden einen eigenen Node zu schreiben, welche diese Aufgabe übernimmt: **Die Docking-Node** 

Das Anfahren an das Zielobjekt erfolgt aus mehreren Schritten:

1. Zuerst muss sich der Roboter mit dem Greifarm zu dem Zielobjekt ausrichten
2. Danach muss sich der Roboter dem Zielobjekt nähern
3. Wenn sich die Orientierung des Roboters zu dem Zielobjekt verschlechtert muss die Rotation wieder angepasst werden

Die Node published und subscribt auf die folgenden Topics:

```cpp
    ros::Subscriber sub_action = nh.subscribe("/docking_node/start", 5, starter_callback);
    ros::Subscriber sub_scan = nh.subscribe("/raw_scan", 1000, raw_laser_callback); 
    ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1000);
    ros::Publisher pub_gripper = nh.advertise<std_msgs::Float32>("grabber/angle", 10);
```

* Um das andocken zu starten existiert ein `starter_callback` , welches darauf wartet dass die `/docking_node/start` Topic einen `true` Wert zurückgibt.
* Um zu ermitteln, welches Objekt sich am nähesten befindet werden die rohen Laserdaten des rp_lidars benötigt `/raw_scan` . In dem `raw_laser_callback` wird ermittelt welcher Winkel und welche Distanz der Roboter zu dem Zielobjekt hat.
* Zunächst wird eine fest definierte Anzahl von LaserScan-Nachrichten ausgewertet, um die Distanz zur Dose zu schätzen. Wenn genug Nachrichten ausgewertet werden, kann mit Sicherheit davon ausgegangen werden, dass das Fass erfasst wurde und mit dem Minimum aus allen gemessenen Abständen kann der Abstand zum Fass geschätzt werden. Dieser Abstand zuzüglich einer Toleranz wird benutzt, um alle zukünftig eintreffenden Nachrichten zu kontrollieren, ob Sie das Fass erfasst haben.
* Die Methode `correct_attitude(ros::Publisher& pub)`  nimmt den Publisher des `/cmd_vel` Topics entgegen und published eine Message, welche die Orientierung des Roboters anpasst `msg.angular.z = ROT_SPEED` oder `msg.angular.z = -ROT_SPEED` je nachdem welche Rotationsrichtung schneller ist
* Die Rotation wird solange durchgeführt bis der Roboter sich zu dem Objekt hinorientiert hat, wobei es hier eine kleine Winkeltoleranz eingebaut wird (`#define ANGLE_TOLERANCE 2`)
* Nach der Rotation bewegt sich der Roboter solange auf das Ziel zu bis es nah genug dran ist `move_to_barrel(ros::Publisher& pub)` 
* Die gewünschte Distanz zu dem von dem Roboter zu der Dose beträgt **17cm** und wird ebenfalls definiert `#define DIST_TO_BARREL_M 0.17` 
* Wenn die Orientierung nicht mehr passt wird diese Abfolge nochmal von vorne durchgeführt -\> Bzw. der Roboter bleibt kurz stehen und passt seine Rotation an

```cpp
while(std::fabs(current_dist) > DIST_TO_BARREL_M || std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE)){
    while(std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE) && ros::ok()){
        correct_attitude(pub);
    }
    ROS_INFO("Startint to move towards barrel");
    while(std::fabs(current_dist) > DIST_TO_BARREL_M && ros::ok()){
        move_to_barrel(pub);
        if(std::fabs(std::fabs(current_angle) - M_PI) > DEG_TO_RAD(ANGLE_TOLERANCE)){
            break;
        }
    }
}
```

* Daraufhin wird der Roboter mit einer passenden Message gestoppt 

```cpp
geometry_msgs::Twist msg;
msg.linear.x = 0.f;
msg.linear.y = 0.f;
msg.angular.z = 0.f;
    
ros::Rate stop_rate(100);
for(int i = 0; i < 5; i++){
   pub.publish(msg);
   stop_rate.sleep();
   ros::spinOnce();
}
```

* Nun wird die Greifhand über den `pub_gripper`-Publisher geschlossen. Die geschlossene Position `GRIP_CLOSE` entspricht einer Stellung von 270 Grad. Da das einmalige Senden der Nachricht den Greifer nicht zuverlässig geschlossen hat, wird die Nachricht `RESENDS` Mal geschickt. Das dreimalige Schicken der Nachricht hat ausgereicht.

```
    std_msgs::Float32 grapper_msg;
    grapper_msg.data = GRIP_CLOSE;

    for(int i = 0; i < RESENDS; i++){
        pub_gripper.publish(grapper_msg);
        grab_rate.sleep();
        ros::spinOnce();
    }

```

* Als letztens wird dann mit einem MoveBaseClient wieder bis zu dem Ursprung der Map geschickt

```
MoveBaseClient ac("move_base", true);

while(!ac.waitForServer(ros::Duration(5.0))){
   ROS_INFO("Waiting for the move_base action server to come up");  
}
move_base_msgs::MoveBaseGoal goal;

goal.target_pose.header.frame_id = "map";
goal.target_pose.header.stamp = ros::Time::now();
goal.target_pose.pose.position.x = 0.0;
goal.target_pose.pose.position.y = 0.0;
goal.target_pose.pose.orientation.w = 1.0;
ROS_INFO("Sending goal");
ac.sendGoal(goal);
ac.waitForResult();
if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
   ROS_INFO("Hooray, the base moved 1 meter forward");
else
   ROS_INFO("The base failed to move forward 1 meter for some reason");
```