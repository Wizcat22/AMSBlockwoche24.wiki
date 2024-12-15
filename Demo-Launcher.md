# Blockwoche Startup Launch Skript
Das Skript `demo.launch` aus dem Paket `blockwoche_startup` dient zum Starten der Demonstration. Es beinhaltet den RPLidar-, Rosserial_Server-, Gmapping-, ExploreLite- und den Docking-Node.
Nach dem Ausführen des Skripts beginnt der EduRob mit der Exploration der Umgebung und versucht die erstellte Karte zu vervollständigen. Der Obstacle Detector Node wird dabei separat gestartet. 
\
\
Da die Ereigniskette noch nicht eigenständig alle folgenden Schritte startet, ist es notwendig, nach der vollständigen Exploration in Rviz ein 2D-NavGoal in der Nähe des Barrels zu setzen. Der Punkt muss so gewählt werden, dass das Barrel das Objekt ist, welches am nächsten zum EduRob liegt. Der EduRob navigiert daraufhin selbstständig zum gesetzten Zielpunkt. Über `rostopic pub /docking_node/start std_msgs/Bool 'data: true'` wird anschließend der Docking Node gestartet, welcher das Barrel anfährt, greift und abschließend zum Ursprung des Map-Koordinatensystems fährt und das Objekt absetzt.

# Ausblick/ToDos