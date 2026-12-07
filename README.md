# Low-cost ultrasonic obstacle detection for a smart walker

> **Developed as part of my Bachelor's thesis within the IAS-Lab (Intelligent Autonomous Systems Lab), Neurorobotics group, Department of Information Engineering, University of Padua (UNIPD), for the EasyWalk smart walker.**
> Thesis: *Design and Implementation of a Low-Cost Ultrasonic Obstacle Detection System for Smart Walkers*, Giada Izzo, 2026. Supervisor: Prof. Luca Tonin. [PDF in this repository](doc/Izzo_Giada_thesis.pdf) · [Read it online](https://giadaizzo23.github.io/#projects).

This repository is the code **as it was at the end of the thesis**. The package continues in the lab's repository, [EasyWalk-smartwalker/easywalk_ultrasonic](https://github.com/EasyWalk-smartwalker/easywalk_ultrasonic), where Anna Polato, PhD candidate at the IAS-Lab, later moved it to a new firmware (v2.0) that streams raw time of flight, with temperature compensation and per-sensor calibration.

An obstacle detection subsystem built around six HC-SR04 ultrasonic sensors, an Arduino Mega 2560 and a **ROS 2 Jazzy** pipeline. It classifies what is in front of the walker into nine actionable states, from a clear path to a full stop or a floor drop, for about €54 of hardware.

## Why

Standard walkers give mechanical support but no awareness of what is around them. Research smart walkers usually rely on depth cameras or LiDAR, which keeps them expensive. This project tests how far a cheap, well-understood sensor can go when the geometry and the decision logic are designed carefully.

## At a glance

| | |
| :-- | :-- |
| Sensors | 6 × HC-SR04: five frontal (−30°, −15°, 0°, +15°, +30°) and one facing the floor |
| Microcontroller | Arduino Mega 2560, 5 V logic, no level shifting needed |
| Host | Ubuntu 24.04 on WSL2, ROS 2 Jazzy |
| Output | `/walker/action`, one of 9 states, with hysteresis |
| Worst-case latency | ≈ 180 ms (requirement: 200 ms) |
| Hardware cost | ≈ €53.60 (budget: €65) |

## How it works

```
HC-SR04 ×6 ──► Arduino Mega 2560 ──USB serial, 57600 baud──► serial_publisher ──► decision_node ──► /walker/action
               (walker_sensors.ino)                              │
                                                                 ├──► distance_printer (live readout)
                                                                 └──► /walker/range/* ──► RViz cones
```

1. **Firmware** (`arduino/walker_sensors.ino`). The Arduino reads the six sensors in sequence and sends one line per cycle, for example
   `L30:45.2,L15:38.7,CTR:62.1,R15:41.0,R30:55.3,BOT:12.4`. Out-of-range readings (outside 2–300 cm) become `-1.0`. No filtering or logic runs on the board.
2. **`serial_publisher`** reads the serial port and publishes each distance twice: as `std_msgs/Float32` (cm) on `/walker/distance/<sensor>` and as `sensor_msgs/Range` (m) on `/walker/range/<sensor>`, so RViz can draw the cones. Invalid readings are not published.
3. **`decision_node`** keeps the latest reading of each sensor and runs a priority-ordered state machine. It publishes the result as `std_msgs/String` on `/walker/action`.
4. **`distance_printer`** prints one live line with all six distances.

Each stage has one job, so any of them can be replaced without touching the others. Adding, say, a buzzer node only means subscribing to `/walker/action`.

### The nine states

Checked from top to bottom; the first match wins.

| State | When |
| :-- | :-- |
| `DROP STOP` | the floor sensor sees a drop or a step |
| `STOP` | obstacle closer than `stop_distance`, no side is clearly free |
| `STEER LEFT` / `STEER RIGHT` | obstacle closer than `stop_distance`, one side has more room |
| `WARN LEFT` / `WARN RIGHT` | obstacle inside the warning zone, one side has more room |
| `MOVE LEFT` / `MOVE RIGHT` | path ahead is clear, but something is close on one side |
| `CLEAR` | nothing nearby |

A side "has more room" when the average of its two lateral sensors beats the other side by more than `steer_margin`. **Hysteresis** keeps a critical state until the reading clears the threshold by a margin, so the output does not flicker when a reading sits on a boundary. If the centre reading is invalid, the previous state is kept as a safe default.

### Tuning without recompiling

Every threshold is a ROS 2 parameter, loaded from `config/sensor_params.yaml`:

| Parameter | Default | Meaning |
| :-- | --: | :-- |
| `stop_distance` | 50 cm | full stop |
| `warn_distance` | 80 cm | warning zone |
| `side_distance` | 60 cm | lateral clearance |
| `drop_threshold` | 8 cm | minimum floor reading for a drop |
| `bottom_valid_max` | 40 cm | maximum valid floor reading |
| `stop_hysteresis` | 2 cm | margin to leave STOP |
| `warn_hysteresis` | 2 cm | margin to leave WARN |
| `steer_margin` | 15 cm | difference needed to suggest a side |

## Repository layout

```
.
├── arduino/walker_sensors.ino          Arduino Mega sketch (57600 baud)
├── easywalk_ultrasonic/                ROS 2 nodes (Python, rclpy)
│   ├── serial_publisher.py
│   ├── decision_node.py
│   └── distance_printer.py
├── launch/
│   ├── walker_launch.py                live pipeline: the three nodes
│   └── rviz_launch.py                  robot model + sensor cones in RViz
├── config/
│   ├── sensor_params.yaml              thresholds for decision_node
│   ├── hcsr04.yaml                     sensor poses relative to base_link
│   └── walker.rviz
├── urdf/
│   ├── walker_sensors.urdf.xacro       hcsr04_sensors macro (six fixed joints)
│   └── easywalk_ultrasonic.urdf.xacro  EasyWalk robot + sensors
├── package.xml, setup.py, setup.cfg    ament_python package
└── test/                               standard ament lint tests
```

## Getting started

### Hardware

Wire each HC-SR04 to the Mega (5 V, GND, TRIG, ECHO); the pin map is at the top of `arduino/walker_sensors.ino`. Flash the sketch with the Arduino IDE and open the Serial Monitor at **57600 baud**: you should see one line of six readings per cycle.

### Software

Requires Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `python3-serial`.

```bash
mkdir -p ~/walker_ws/src && cd ~/walker_ws/src
git clone https://github.com/GiadaIzzo23/smartwalker-ultrasonic.git
cd ~/walker_ws
colcon build --symlink-install
source install/setup.bash
```

The RViz view also needs the lab's `easywalk_description` package (the EasyWalk robot model) in the same workspace; it is not part of this repository. The live pipeline does not use it.

### On WSL2: give Linux the Arduino

WSL2 cannot see USB devices on its own. Install [usbipd-win](https://github.com/dorssel/usbipd-win), then in an **administrator** PowerShell:

```powershell
usbipd list                     # find the Arduino's BUSID
usbipd bind --busid <BUSID>     # once
usbipd attach --wsl --busid <BUSID>
```

In WSL the board appears as `/dev/ttyACM0`. Allow access (needed after each attach):

```bash
sudo chmod a+rw /dev/ttyACM0
```

### Run

```bash
ros2 launch easywalk_ultrasonic walker_launch.py   # the three nodes, Arduino connected
ros2 topic echo /walker/action                     # in a second terminal
ros2 launch easywalk_ultrasonic rviz_launch.py     # model and cones (needs easywalk_description)
```

## Known limitations

- Tight latency margin: about 20 ms between the estimated worst case and the requirement.
- Very narrow obstacles can fall between adjacent sensor cones.
- The floor sensor covers a single point in front of the walker.
- Breadboard wiring: fine for a prototype, not for daily use.

## Credits

- **IAS-Lab, Neurorobotics group**, Department of Information Engineering, University of Padua: the EasyWalk platform, its robot description, and supervision.
- **Anna Polato** (IAS-Lab): set up the package in the lab's repository and continued it with firmware v2.0 and the calibrated driver.
- Sensor enclosure: [HC-SR04 Casing + Angle Adjustable Cradle](https://www.thingiverse.com/thing:1799012) by SavageRodent (Thingiverse), not included here.

© 2026 Giada Izzo. All rights reserved. The code is shared for viewing; please ask before reusing it.
