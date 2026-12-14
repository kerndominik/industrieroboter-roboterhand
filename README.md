# industrieroboter-roboterhand

Software of the robot hand (group project *Industrieroboter*, TU Graz):
firmware for an **Arduino Mega 2560** that drives the ten finger servos (two
per finger; later also reads strain gauges), and a **ROS 2 Humble** workspace
for the hardware interface, the URDF model with TF, a control/visualization GUI
including the **Denavit-Hartenberg** kinematics, and a bringup launch file.

```
 ┌────────────── PC (Ubuntu 22.04 / WSL 2, ROS 2 Humble) ────────────────┐
 │                                                                        │
 │  robothand_gui ──closure/joint_command──► robothand_interface ◄─USB──┼──► Arduino Mega 2560
 │      ▲   ▲                                   │  │  │                   │      10 servos, strain gauges
 │      │   └──────── robothand/state, strain_gauges                       │
 │      │                                       ▼                          │
 │      └── TF ◄── robot_state_publisher ◄── /joint_states                │
 │                        (URDF)                │                          │
 │                          └──────────► RViz2 ◄┘                          │
 └────────────────────────────────────────────────────────────────────────┘
```

## Repository layout

| Path | Content |
|---|---|
| `embedded_software/arduino_mega_2560/` | Firmware for the Arduino Mega 2560 (`config.h` = pins, pulse widths, limits) |
| `ros2_ws/src/robothand_msgs` | Messages `HandState`, `StrainGauges` |
| `ros2_ws/src/robothand_interface` | Node `robothand_interface`: ROS 2 ⇄ serial; firmware emulator for tests |
| `ros2_ws/src/robothand_description` | URDF/xacro, STL meshes, RViz config, DH parameters, `robot_state_publisher` launch |
| `ros2_ws/src/robothand_gui` | Qt GUI: finger control, presets, motion sequence, live plots, DH kinematics |
| `ros2_ws/src/robothand_bringup` | `robothand.launch.py` – starts everything |
| `ros2_ws/config/` | DDS configuration for WSL 2 (see [WSL notes](#wsl-2-notes)) |
| `tools/serial_tcp_bridge.py` | Serial ⇄ TCP bridge (use a Windows COM port from WSL without usbipd) |

## Quick start

```bash
# once: dependencies (ROS 2 Humble desktop is assumed)
sudo apt install python3-serial ros-humble-joint-state-publisher-gui ros-humble-xacro \
                 ros-humble-rmw-cyclonedds-cpp

cd ros2_ws
colcon build --symlink-install
source install/setup.bash
source config/dds_localhost.sh          # only needed in WSL 2, see below

# without hardware (emulated microcontroller)
ros2 launch robothand_bringup robothand.launch.py simulate:=true

# with the real hand (Arduino Mega with CH340: /dev/ttyUSB0, original Arduino: /dev/ttyACM0)
ros2 launch robothand_bringup robothand.launch.py port:=/dev/ttyUSB0

# with the real hand from WSL 2 without usbipd (bridge on Windows, see WSL notes)
ros2 launch robothand_bringup robothand.launch.py port:=socket://localhost:5555

# only the model in RViz with joint sliders (no interface, no GUI)
ros2 launch robothand_description display.launch.py
```

Launch arguments of `robothand.launch.py`: `simulate`, `port`, `baudrate`,
`params_file` (calibration, default `robothand_interface/config/robothand_interface.yaml`),
`gui`, `rviz`, `rviz_config`.

Your user needs access to the serial port: `sudo usermod -aG dialout $USER` (log in again).

## Firmware

Flash with the Arduino IDE (open `embedded_software/arduino_mega_2560/arduino_mega_2560.ino`)
or with `arduino-cli`:

```bash
arduino-cli compile --fqbn arduino:avr:mega embedded_software/arduino_mega_2560
arduino-cli upload  --fqbn arduino:avr:mega -p COM3 embedded_software/arduino_mega_2560
```

### Servos and wiring (`config.h`)

Every finger has two SG90 servos pulling strings:

* **base servo** – bends only the base joint (MCP),
* **all-joints servo** – its string runs over all joints of the finger. With the
  base servo it bends the middle and tip joint. Because its string also runs over
  the base joint, it has to turn **together with the base servo** (by the same
  angle) when the base joint bends.

| Servo | Finger | Function | Mega pin | open (stretched) | closed (bent) |
|---|---|---|---|---|---|
| 0 | thumb  | base       | 51 | 135° | 50° |
| 1 | thumb  | all joints | 25 | 75°  | 179° |
| 2 | index  | base       | 49 | 115° | 70° |
| 3 | index  | all joints | 27 | 0°   | 179° |
| 4 | middle | base       | 45 | 115° | 70° |
| 5 | middle | all joints | 31 | 0°   | 179° |
| 6 | ring   | base       | 43 | 115° | 70° |
| 7 | ring   | all joints | 33 | 0°   | 179° |
| 8 | little | base       | 39 | 125° | 70° |
| 9 | little | all joints | 37 | 0°   | 179° |

At 90° the servo lever is horizontal. The open / closed angles were measured on the
assembled hand (one servo at a time, e.g. with the `P` command); they are
`SERVO_OPEN_DEG` / `SERVO_CLOSED_DEG` in `config.h`
and `servo_open_deg` / `servo_closed_deg` in the ROS parameter file (keep both in sync).

* Power the servos from a **separate 5–6 V supply**; connect its GND with the
  board GND. Never power them from the USB 5 V pin. The firmware switches the
  servos on one after the other (`ATTACH_STAGGER_MS`) to avoid a current peak.
* Strain gauge source: `STRAIN_GAUGE_SOURCE` in `config.h` = `SG_SOURCE_NONE`
  (default, no gauges mounted yet), `SG_SOURCE_ANALOG` (amplified bridge on A0–A4)
  or `SG_SOURCE_HX711` (one HX711 per gauge, DOUT 22/24/26/28/30, shared SCK 23).
* Safety: every servo stays between its open and closed angle, the all-joints
  servo is always kept at least as far closed as its base servo (`FLEX_PER_BASE`,
  protects the strings, also for raw `P`/`S` commands), speed ramp (`V` command),
  optional command watchdog (`COMMAND_TIMEOUT_MS`). The servos are limp after
  power-up until the first command arrives, and are detached when the ROS node stops.

### Serial protocol (115200 baud, ASCII lines)

Servo order: thumb base, thumb all-joints, index base, index all-joints, … (table above).

| PC → board | Meaning |
|---|---|
| `S a0 … a9` | target angles of all servos [deg] (attaches the servos) |
| `P i a` | target angle of servo *i* |
| `E 0` / `E 1` | detach (limp) / attach servos |
| `V deg_per_s` | max. speed, `0` = no ramp |
| `R hz` | telemetry rate (0 = off, default 50 Hz) |
| `H`, `T`, `Q`, `I` | open hand, tare gauges, one telemetry frame, board info |

| Board → PC | Meaning |
|---|---|
| `I ROBOTHAND <board> <fw> <n_servos> <n_gauges> <sg_source>` | info (also sent at boot) |
| `A <t_ms> <enabled> c0 … c9` | current (ramped) servo angles [deg] |
| `G <t_ms> g0 … g4` | strain gauge values (raw, tared) |
| `OK <cmd>` / `ERR <text>` / `# <text>` | acknowledge / error / log |

The protocol can be tried with any serial monitor (newline line ending).

## ROS 2 interface

| Name | Type | Direction | Description |
|---|---|---|---|
| `robothand/closure_command` | `std_msgs/Float64MultiArray` | in | closures 0 … 1, `NaN` = keep. **5 values**: whole finger (thumb, index, middle, ring, little). **10 values**: base, distal of thumb, base, distal of index, … |
| `robothand/joint_command` | `sensor_msgs/JointState` | in | target angles [rad] of `*_mcp_joint` (base), `*_pip_joint` / `thumb_ip_joint` (distal) and `thumb_rotation_joint` (partial messages ok) |
| `robothand/servo_command` | `std_msgs/Float64MultiArray` | in | 10 raw servo angles [deg], for calibration (firmware limits and coupling still apply) |
| `joint_states` | `sensor_msgs/JointState` | out | all 15 URDF joints (from the servo feedback, DIP joints computed via `<mimic>`) |
| `robothand/state` | `robothand_msgs/HandState` | out | connection, firmware, servo angles/targets, base and distal closure |
| `robothand/strain_gauges` | `robothand_msgs/StrainGauges` | out | raw and calibrated values (`value = raw * gauge_scale + gauge_offset`) |
| `robothand/enable` | `std_srvs/SetBool` | service | attach / detach servos (while disabled no targets are sent) |
| `robothand/home` | `std_srvs/Trigger` | service | open all fingers |
| `robothand/tare` | `std_srvs/Trigger` | service | zero the strain gauges |

Examples:

```bash
# whole fingers: thumb 50 %, index + middle closed
ros2 topic pub --once /robothand/closure_command std_msgs/msg/Float64MultiArray "{data: [0.5, 1.0, 1.0, 0.0, 0.0]}"
# base / distal per finger: index bent only at the base, middle only at middle + tip joint
ros2 topic pub --once /robothand/closure_command std_msgs/msg/Float64MultiArray "{data: [0,0, 1,0, 0,1, 0,0, 0,0]}"
ros2 service call /robothand/enable std_srvs/srv/SetBool "{data: false}"
```

### Finger model and calibration

Per finger there are two closures, 0 = stretched, 1 = fully bent: **base** b (base
joint) and **distal** d (middle + tip joint). The servo angles are
(o = open angle, c = closed angle, k = `flex_per_base`):

```
base servo       = o_b + b · (c_b − o_b)
all-joints servo = o_a ± (k · b · |c_b − o_b|  +  d · (|c_a − o_a| − k · |c_b − o_b|))
```

When only the base bends, the all-joints servo turns by the same angle as the base
servo (k = 1); the rest of its range bends the middle and tip joint. b = d = 1 puts
both servos at "closed". Example index finger: base only → base 70°, all-joints 45°;
middle + tip only → base 115°, all-joints 134°; fist → 70° / 179°.

In `robothand_interface/config/robothand_interface.yaml`:

* `servo_open_deg` / `servo_closed_deg`: 10 servo angles of the stretched / fully
  bent finger (same values as in `config.h`). Find them with
  `robothand/servo_command` or the `P` command in a serial monitor.
* `flex_per_base`: all-joints servo degrees per degree of the base servo (per finger).
* `base_joint_closed_rad` / `distal_joint_closed_rad`: URDF angle of the MCP / PIP
  (thumb: IP) joint at "fully bent" (thumb 90°, fingers 85°).
* `passive_joints` / `passive_joint_positions`: the thumb rotation has no servo;
  set its real (manually adjusted) angle here or from the GUI.
* `gauge_scale`, `gauge_offset`, `gauge_unit`: calibration of the strain gauges.

## Kinematic model

The URDF (`robothand_description/urdf/robothand.urdf.xacro`) was derived from the
STEP assembly `Hand.stp` and the revised thumb base `Daumen_Grundgelenk_neu.stp`:
the joint axes and pivots are the pin bores of the parts (endteil: pivots at
y = −7 / 37 mm, mittelteil: −7 / 27 mm, Fingerkuppe: −2 mm), the MCP pivots are the
knuckle bores of the palm. Frames (right hand): x across the palm (thumb at +x),
y along the fingers, palm side = +z. Positive joint angles flex the fingers towards
the palm side. The forearm / servo housing (`Base.stl`) is not part of the model.

* Long fingers: `*_mcp_joint` (base servo), `*_pip_joint` (all-joints servo) and
  `*_dip_joint` coupled by `<mimic>` (DIP = 0.7 × PIP, adjustable at the top of the xacro).
* Thumb: `thumb_rotation_joint` (rotation of *Daumen_Grundgelenk_neu* about an axis
  parallel to y, passive; 0 = thumb in the palm plane, positive = towards the palm
  side, CAD pose 16.4°), `thumb_mcp_joint` (base servo), `thumb_ip_joint` (all-joints servo).
  The thumb MCP hinge is the fork of the new thumb base, its pin axis lies at 45°
  in the palm plane; the straight thumb points along (1, 1, 0)/√2.
* The little finger uses a *mittelteil* as proximal phalanx (34 mm instead of 44 mm).

### Denavit-Hartenberg parameters

Standard DH convention, `A_i = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)`,
`θ_i = q_i + offset_i`, `T_palm_tip = T_palm_0 · A_1 · A_2 · A_3`
(full table incl. the base transforms `T_palm_0`: `robothand_description/config/dh_parameters.yaml`).

| Chain | i | joint | θ offset | d [mm] | a [mm] | α |
|---|---|---|---|---|---|---|
| index / middle / ring | 1 | MCP | 0 | 0 | 44.0 | 0 |
| | 2 | PIP | 0 | 0 | 34.0 | 0 |
| | 3 | DIP | 0 | 0 | 36.7 | 0 |
| little | 1–3 | MCP, PIP, DIP | 0 | 0 | 34.0, 34.0, 36.7 | 0 |
| thumb | 1 | rotation | 0 | −76.11 | 0 | 45° |
| | 2 | MCP | −90° | 58.21 | 44.0 | 0 |
| | 3 | IP | 0 | 0 | 36.7 | 0 |

The GUI tab *Kinematics (DH)* shows the table with the current joint angles, all
`A_i` matrices, `T_palm_tip` and compares the DH tip position with the TF
transform from `robot_state_publisher` (difference 0.000 mm). The unit test
`robothand_gui/test/test_kinematics.py` checks the DH table against the URDF for
random joint angles (tip position, joint axes, frame origins).

## GUI

`ros2 run robothand_gui robothand_gui` (started by the bringup launch):

* **Control** – two sliders per finger (base joint, middle + tip joint, 0–100 %;
  optionally moved together), thumb rotation, grasp presets (open, fist, pinch,
  tripod, cylinder, hook, table top, point, …), demo motion sequence with smooth
  interpolation, enable/disable servos, connection status.
* **Joint angles** – live plot of the MCP and PIP / thumb IP angles and table of all joints.
* **Strain gauges** – live plot and bar chart, tare button.
* **Kinematics (DH)** – see above, 3D view of all DH chains and frames.

## Tests

```bash
cd ros2_ws && colcon test && colcon test-result --verbose
```

32 tests: protocol parser, servo/closure/joint mapping incl. tendon coupling and
mimic expansion, firmware emulator, URDF consistency, DH vs. URDF. Without hardware, the complete serial
path can be tested with a virtual serial device:

```bash
ros2 run robothand_interface fake_mcu            # creates /tmp/ttyROBOTHAND
ros2 launch robothand_bringup robothand.launch.py port:=/tmp/ttyROBOTHAND
```

## WSL 2 notes

* **DDS:** with `networkingMode=mirrored`, the loopback interface is not multicast
  capable and UDP datagrams larger than ~1.4 kB are dropped. Symptom: nodes do not
  see each other, or `/tf` (15 transforms) never arrives, so RViz shows no
  robot pose. Fix: use CycloneDDS with the provided localhost configuration in
  **every** terminal: `source ros2_ws/config/dds_localhost.sh`
  (e.g. add it to `~/.bashrc` after sourcing ROS).
* **USB serial:** WSL does not see USB devices by default. Either
  * attach the device with [usbipd-win](https://github.com/dorssel/usbipd-win):
    `usbipd list`, `usbipd bind --busid <id>` (admin, once),
    `usbipd attach --wsl --busid <id>` → `/dev/ttyUSB0`, or
  * run the bridge on Windows: `py -3 tools\serial_tcp_bridge.py COM3`
    (needs `pip install pyserial`) and launch with `port:=socket://localhost:5555`.
* GUI windows (RViz, robothand_gui) work with WSLg out of the box.
