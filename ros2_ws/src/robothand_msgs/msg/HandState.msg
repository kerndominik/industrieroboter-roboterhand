# Status of the robot hand hardware interface.
#
# Every finger has two servos: a base servo (bends the base joint) and an
# all-joints servo (its tendon runs over all joints of the finger).

std_msgs/Header header

# true if a microcontroller (or the simulated one) is connected and answering
bool connected

# true if the servos are attached (powered). false = limp
bool servos_enabled

# Firmware identification, e.g. "ROBOTHAND MEGA2560 2.0.0"
string firmware

# Finger names (thumb, index, middle, ring, little)
string[] fingers

# Servo names in firmware order: thumb_base, thumb_all, index_base, index_all, ...
string[] servos

# Current servo angles reported by the firmware (ramped positions) [deg]
float64[] servo_angles_deg

# Current target servo angles sent to the firmware [deg]
float64[] servo_targets_deg

# Per finger, 0.0 = stretched, 1.0 = fully bent:
# base joint (MCP) and distal joints (middle + tip joint, thumb: IP joint)
float64[] base_closure
float64[] distal_closure
