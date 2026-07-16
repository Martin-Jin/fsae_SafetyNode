# fsg_msgs/msg/VehicleStatus.msg
# Custom message capturing FSG AS States and Safety Monitoring

std_msgs/Header header

# --- ASSI Status Constants (T11.9.5 / T14.8.3, SECTION 5 of FSG beginner guide) ---
uint8 AS_FINISHED=0
uint8 AS_EMERGENCY=1
uint8 AS_READY=2
uint8 AS_DRIVING=3
uint8 AS_OFF=4

uint8 assi_state # The current active state of the ASSI

# --- Autonomous Mission Constants (T14.10.1) ---
uint8 MISSION_NOT_SELECTED=0
uint8 MISSION_ACCELERATION=1
uint8 MISSION_SKIDPAD=2
uint8 MISSION_AUTOCROSS=3
uint8 MISSION_TRACKDRIVE=4
uint8 MISSION_EBS_TEST=5
uint8 MISSION_INSPECTION=6
uint8 MISSION_MANUAL_DRIVING=7

uint8 selected_mission

# --- Safety Critical Subsystems Status (Add more SCS to monitor as needed)---
bool shutdown_circuit_open # True if SDC is broken/opened
bool ami_set               # True if Autonomous Mission Indicator is valid
bool asms_on               # True if Autonomous System Master Switch is active
bool res_emergency_stop    # True if Remote Emergency System E-Stop is triggered
bool eb_activated          # True if Emergency Brake System is tripped/activated
bool scs_fault             # True if a System Critical Signal fault is detected


# --- Actuator Gate Feedback ---
bool throttle_gated        # True if throttle commands are blocked by the node