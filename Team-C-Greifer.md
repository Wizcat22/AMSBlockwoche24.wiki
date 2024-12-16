---
title: Team C – Greifer
---

# AMS Greifarm Dokumentation

### Mitglieder: 
- Alexander Metsker
- Florian Tillmann
- Jannik Schmöle
- Jonas Wotzlawski
- Nils Knäpper
- Tim Groppe

## Zielsetzung
Das Ziel dieses Teilprojekts ist es, den Grabber so zu entwickeln und zu konfigurieren, dass er das bereitgestellte Fass zuverlässig greifen und sicher festhalten kann. Dieses Ziel soll durch eine Kombination aus präziser Positionsregelung, angepasster Griffkraft und Force-Feedback-Funktionalität erreicht werden.

## Tests für die Sicherstellung der Funktionalität des Grabbers
Szenarien:
1. Das Fass wurde in den Greifarm gelegt und es wurden verschiedene Positionen angesteuert.
    - Grabber erreicht eine Position, die das Fass umgreift
2. Griffkraft
    - Der Haltestrom wurde so konfiguriert, dass das Fass sicher gehalten wird, ohne den Servo zu überlasten oder den Greifer zu beschädigen
    - Die Kraft des Greifarms muss ausreichend sein, um das Fass sicher zu transportieren
3. Force Feedback: Der Greifer wurde so eingestellt, dass er automatisch stoppt, sobald das Fass sicher gegriffen ist, um mechanische Schäden zu vermeiden.
    -  Keine Überlastungen der Stromversorgung beim Edurob während des Tests festgestellt. 

## Greifer
Kernstück des Greifers ist ein [Dynamixel XL330-M288-T](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/), dieser kann im Gegensatz zu herkömmlichen Modellbau-Servos die eigene Position zurückmelden und den eigenen Stromverbrauch messen. Dadurch können auch Objekte mit unterschiedlichem Durchmesser gegriffen werden, denn sobald der Motor das Objekt fest umschließt, steigt der Haltestrom.

Der Greifer wird mithilfe von zwei Schrauben am Edurob befestigt und der Stecker auf der Platine des Edurobs eingesteckt. Auf der Platine des Edurobs ist die notwendige Hardware vorhanden, um das Voll-Duplex-Protokoll von UART auf das Halb-Duplex-Protokoll des Dynamixels zu konvertieren.

![Photo of the Edurob, with the 3d printed gripper attached to the back of the four wheeled robot. The claws of the gripper are about to grab an orange barrel. 🦞✂️](https://github.com/user-attachments/assets/fb15a098-08e6-411f-8883-8dfbbb334a8c)


## Greifer-Ansteuerung
Der Dynamixel befindet sich im `OP_CURRENT_BASED_POSITION` Modus. Das bedeutet, dass eine Zielposition vorgegeben wird, die der Greifer versucht anzufahren, bis der Haltestrom erreicht wird. Dann hält der Greifer mit dem angegebenen Haltestrom fest. Der maximale Stromverbrauch des Servos wurde begrenzt, um einen Reboot des Edurobs durch einen Brownout zu vermeiden.

**Topics:**
- `/grabber/angle`: Öffnen/Schließen des Greifers. 
- `/grabber/feedback`: Druck des Greifers in Milliampere, wobei das Vorzeichen die Kraftrichtung angibt

| Beschreibung                       | Wert        |
| ---------------------------------- | ----------: |
| Greifer Positionen (Zu – Offen)    | 250° - 350° |
| Greifer Haltestrom (`GoalCurrent`) | 600 mA      |
| Maximaler Strom (`CURRENT_LIMIT`)  | 1200 mA     |


## Libraries
Zusätzlich zu den Abhängigkeiten der Edurob Firmware für ROS 1 werden die folgenden Bibliotheken benötigt, um den Greifer anzusteuern:

- https://github.com/ROBOTIS-GIT/Dynamixel2Arduino
  * Treiber für den Dynamixel
- https://github.com/maehem/ESP32-Dynamixel
  * Ermöglicht das Ermitteln der Baudrate des Servos. Stellt zudem einen Serial-Port-Handler zur Verfügung. Dieser ist notwendig um dem Dynamixel Treiber mitzuteilen, welcher der verschiedenen Serial-Ports des ESPs verwendet werden soll.

Das folgende Minimalbeispiel stellt eine Verbindung zwischen dem Edurob und dem Dynamixel Servo her:
```c++
#include <Dynamixel2Arduino.h>
#include "ESP32SerialPortHandler.cpp"

#define DXL_SERIAL   Serial1
constexpr uint16_t DXL_BAUD_RATE = 57600; // Baud rate, can be changed by Firmware
DXL_VERSION = 2.0 // Dynamixel Protocol Version
DXL_ID = 11; // ID of the Dynamixel, can be changed by Firmware
DXL_DIR_PIN = 3; //  DIR Pin on the Edurob
DXL_RX_PIN = 15; //  RX Pin on the Edurob
DXL_TX_PIN = 16; //  TX Pin on the Edurob

Dynamixel2Arduino dxl;
ESP32SerialPortHandler esp_dxl_port(DXL_SERIAL, DXL_RX_PIN, DXL_TX_PIN, DXL_DIR_PIN);

void initDynamixel()
{
    // Set custom port handler
    dxl.setPort(esp_dxl_port);
}
```

Der vollständige Quellcode kann im [Fork der Edurob Firmware](https://github.com/Wizcat22/AMSBlockwoche24/blob/main/Edurob/src/Grabber.cpp) eingesehen werden.


## Edurob Schaltplan
CAD-Modell des Edurob Greifers mit dem Dynamixel Servo:
[Gripper_Blockwoche.STEP](uploads/41fcb566dfa6baf89199bc0af9c0cc01/Gripper_Blockwoche.STEP)

Schaltplan des Edurobs, die Ansteuerung für den Dynamixel befindet sich auf Seite 5:
[EduRobSchaltplan.pdf](uploads/35466a144dfe5dda64e208642e1b46d8/EduRobSchaltplan.pdf)

## Troubleshooting
### Die LED am Dynamixel Blinkt rot
Die Software ist so konfiguriert, dass sie den Servo automatisch resettet, sobald im Statusregister ein Fehler gesetzt wird. Sollte das Problem trotzdem noch auftreten, muss das System einmal komplett Stromlos geschaltet werden (USB-Kabel ab und Akku raus).

### Die LED am Dynamixel leuchtet gar nicht
Die LED sitzt an der Unterseite und ist bei Tageslicht schwer zu erkennen. Wenn sie definitiv nicht leuchtet, muss überprüft werden, ob die richtige Firmware geflasht wurde und ob die Verbindung zwischen Edurob-Platine und Servo in Ordnung ist. Denn die Firmware sollte, sobald sie mit dem Dynamixel kommunizieren kann, die LED einschalten.

### Der Servo reagiert nicht auf Topics
1. Überprüfen, dass der Servo nicht blinkt
2. Überprüfen, dass das USB-Kabel eingesteckt ist und `rosserial` läuft

```bash
ls /dev/ttyACM*
rosrun rosserial_server serial_node _port:=/dev/ttyACM0 _baud:=115200
rostopic list
```

Wenn das Topic weiterhin nicht gelistet wird, sollte die Firmware neu geflashed werden.

### Der ESP kann nicht geflasht werden
Lösung: Boot halten, dann Reset drücken → ESP in Programmiermodus booten

---

### Ablauf
- Recherche:
	- https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/
	- https://github.com/maehem/ESP32-Dynamixel
	- https://github.com/ROBOTIS-GIT/Dynamixel2Arduino
	- Dynamixel ID: 11
	- DXL_DIR_PIN = 3; //  DIR pin
	- DXL_RX_PIN = 15; //  RX PIN
	- DXL_TX_PIN = 16; //  TX PIN
- Roboter auseinanderbauen:
	- USB-C Port von Greifer verdeckt
	- Die Räder und das komplette Gehäuse mussten ab
	- Greifer wurde an der Rückseite angebracht
- Scan-Baudrate des Dynamixel ermittelt: 
	- 57600 kbit/s
- Inbetriebnahme des Greifers:
	- Anbindung des Greifers an das Board mittels der Dynamixel2Arduino und ESP32-Dynamixel Libraries
	- Testscript zum Ansteuern des Greifers
	- Tweaken der Velocity und Grad zahlen des Greifers
- Interaktion zwischen ROS und dem Greifer:
	- Eigenes Topic (mit Grad als Übergabeparameter)
	- Roboter subscribed das Topic
- Force Feedback:
	- Damit der Roboter unterschiedlich große Objekte festhalten kann und den Servo nicht überdreht, soll er mittels Force Feedback stoppen
- Launchfile:
	- Erstellung eines Launchfiles zum einfachen Starten der Module

### Probleme

- Upload erfolgreich, aber keine Funktion:
	- Regelmäßige Resets 
- Rote Error LED am Greifarm:
	- Greifarm hat sich entweder nur minimal oder gar nicht bewegt
	- Greifarm musste manuell geöffnet werden, damit er schließen konnte
	- Wir haben die Einheit von Encodereinheiten in Grad geändert (10^12)
	- Es stellte sich raus der Fehler war, dass der Servo sich überdreht und sich dadurch abgeschaltet hat
	- Via Trial-and-Error Gradzahlen auf Fass abgestimmt (270-360)
- Mergekonflikte:
	- Da die Branches erst erstellt wurden, nachdem wir bereits etwas in den main branch gepusht haben, kam es zu einigen Konflikten
- Kurz vor der Präsentation mussten wir dann wieder auf `OP_POSITION` wechseln, weil der Greifer die vorgegebene Position nicht mehr angefahren hat. Die genaue Ursache ist unbekannt, denn als wir das System isoliert getestet haben, hat alles funktioniert und für ausführliche Integrations-Tests fehlte am Ende die Zeit. Wir vermuten, dass aufgrund von Reibung oder Verschleiß das Stromlimit überschritten wurde.




### Zeitlicher Ablauf
- Montag:
	- Recherche
	- Auseinander bauen
	- Erste Versuche, den Greifer anzusteuern
- Dienstag:
	- Inbetriebnahme des Greifers
	- Interaktion zwischen ROS und dem Greifer
- Mittwoch:
	- Force-Feedback
	- Dokumentation
	- Launchfile
- Donnerstag:
    - Integrationstest & Optimierung
- Freitag: 
    - Integrationstest & Bugfixing, Präsentation