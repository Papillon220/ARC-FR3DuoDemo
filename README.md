# Mobile FR3 Duo – Demo (ARC · DHBW Stuttgart)

Öffentliche Demo-Fassung des Simulators *MobileFR3DuoSim* aus dem Labor ARC – Automation, Robotics & Control der
DHBW Stuttgart (Prof. Dr.-Ing. Frank Bender): mobiler Zweiarm-Manipulator aus holonomer Plattform (TMR), Hubachse und
zwei Armen vom Typ Franka Research 3.

- Demo „Würfel sortieren & einlagern“: `index.html?demo=sort`
- Demo „Labor: Holen & Ablegen“: `index.html?demo`
- ohne Parameter: Startbildschirm mit beiden Demos

Die vollständige Simulation und die Steuerung des realen Roboters sind nur im Labornetz verfügbar. In dieser Fassung
ist der Greifer vereinfacht dargestellt.

Dieser Ordner wird automatisch erzeugt (`node tools/build-public-demo.js` im Repository MobileFR3DuoSim) – Änderungen
dort vornehmen, nicht hier.

**Modelle:** `models/` enthält Geometrie aus *franka_description* (Copyright Franka Robotics GmbH, Apache License 2.0,
siehe `models/LICENSE` und `models/NOTICE`).
