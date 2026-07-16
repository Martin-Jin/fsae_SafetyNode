#!/usr/bin/env python3
"""
Title: FSAE ROS 2 Python Vehicle Status Monitor and Throttle Gate
Description: Consolidates safety-critical subsystem inputs, broadcasts the total
             vehicle health profile, enforces safety-critical throttle gating, 
             and executes the mandatory 16-step supervisor startup check routine. 
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, UInt8
from fsae_interfaces.msg import VehicleStatus

class VehicleStatusMonitorNode(Node):
    def __init__(self):
        super().__init__('vehicle_status_monitor_node')

        # --- Parameters ---
        self.declare_parameter('max_throttle_allowance', 100.0) 
        self.max_throttle = self.get_parameter('max_throttle_allowance').value

        # Volatile runtime variables tracking safety critical signals (SCS)
        self.current_assi_state = VehicleStatus.AS_OFF
        self.sdc_open = False
        self.asms_active = False
        self.res_estop = False
        self.ebs_activated = False
        self.throttle_gated_status = True
        
        # --- Missing Tracking Attributes for Logs ---
        self.last_health_print_time = self.get_clock().now()

        # --- Startup Sequence Tracking Attributes ---
        self.startup_step = 1
        self.startup_sequence_complete = False
        self.startup_timestamp = self.get_clock().now()
        self.wd_is_ready = False
        
        # Simulated hardware feedback for local testing channels
        self.brake_accumulator_pressure = 0.0  # Nominal threshold example: >= 5.0 Bar
        self.brake_line_pressure = 0.0         # Nominal threshold example: >= 3.0 Bar
        self.ts_status_active = False

        # --- Quality of Service Profiles ---
        safety_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # --- Vehicle status publishers ---
        self.status_pub = self.create_publisher(
            VehicleStatus, 
            'vehicle_status', 
            safety_qos
        )
        #TODO Integrate this to ack_to_can to prevent inputs to be fowarded by actuators
        self.gated_throttle_pub = self.create_publisher(
            Float32, 
            'gated_throttle', 
            10 
        )
        
        self.startup_status_pub = self.create_publisher(
            Bool, 
            'startup_sequence_complete', 
            10 
        )

        # Startup Sequence Hardware I/O Interlock Publishers 
        self.wd_toggle_pub = self.create_publisher(
            Bool,
            'hardware/watchdog_toggle',
            10
        ) 
        self.as_close_sdc_pub = self.create_publisher(
            Bool,
            'hardware/as_close_sdc',
            safety_qos
        )
        self.ebs_actuator_1_pub = self.create_publisher(
            Bool,
            'hardware/ebs_actuator_1_enable',
            safety_qos
        )
        self.ebs_actuator_2_pub = self.create_publisher(
            Bool,
            'hardware/ebs_actuator_2_enable',
            safety_qos
        )

        # --- Subscribers ---
        # 1. External ASSI State (Subscribing to UInt8 coming from as_status node)
        self.assi_state_sub = self.create_subscription(
            UInt8,
            'as_status', 
            self.assi_state_callback,
            10
        )

        # 2. Safety Critical Subsystems (SCS) Hardware Interlocks
        self.sdc_sub = self.create_subscription(
            Bool,
            'shutdown_circuit_open', 
            self.sdc_callback,
            safety_qos
        )
        self.asms_sub = self.create_subscription(
            Bool,
            'asms_active',
            self.asms_callback,
            safety_qos
        )
        self.res_sub = self.create_subscription(
            Bool,
            'res_estop_triggered',
            self.res_callback,
            safety_qos
        )
        self.ebs_sub = self.create_subscription(
            Bool,
            'ebs_activated',
            self.ebs_callback,
            safety_qos
        )

        # 3. Startup Sequence Feedback Channels
        self.wd_ready_sub = self.create_subscription(
            Bool,
            'hardware/wd_is_ready',
            self.wd_ready_callback,
            10
        )
        self.accumulator_pressure_sub = self.create_subscription(
            Float32,
            'hardware/ebs_accumulator_pressure',
            self.accumulator_pressure_callback,
            10
        )
        self.line_pressure_sub = self.create_subscription(
            Float32,
            'hardware/brake_line_pressure',
            self.line_pressure_callback,
            10
        )
        self.ts_active_sub = self.create_subscription(
            Bool,
            'hardware/ts_active',
            self.ts_active_callback,
            safety_qos
        )

        # 4. Dynamic Control Path Raw Requests
        self.raw_throttle_sub = self.create_subscription(
            Float32,
            'raw_throttle',
            self.throttle_gate_callback,
            10
        )

        # --- Timers ---
        # Fixed 50 Hz control loop timer
        self.timer = self.create_timer(0.02, self.control_loop)
        
        # Dedicated 100 Hz high-frequency timer execution loop driving the startup sequence checks
        self.startup_timer = self.create_timer(0.01, self.run_startup_sequence)
        
        self.get_logger().info("FSG Vehicle Status Monitor Node [Python] fully initialized.")

    def rcl_state_mapping(self, team_code: int) -> int:
        """
            Maps team's custom internal state array matrix into formal 
            VehicleStatus / ASSI constants definition format.
            Team mapping indices: 0: finished, 1: emergency, 2: ready, 3: driving, 4: off
            
            Args
            ------------------------------
            - team_code: Integer code received from the raw `as_status` evaluation channel.

            Returns
            ------------------------------
            - Integer constant defined within `VehicleStatus` corresponding to mapped state.
        """
        mapping = {
            0: VehicleStatus.AS_FINISHED,
            1: VehicleStatus.AS_EMERGENCY,
            2: VehicleStatus.AS_READY,
            3: VehicleStatus.AS_DRIVING,
            4: VehicleStatus.AS_OFF
        }
        return mapping.get(team_code, VehicleStatus.AS_OFF)

    def i_state_driving_valid(self) -> bool:
        """Helper to evaluate if the team state matches driving tracking parameters."""
        return self.current_assi_state == VehicleStatus.AS_DRIVING

    def assi_state_callback(self, msg: UInt8):
        new_state = self.rcl_state_mapping(msg.data)
        if new_state != self.current_assi_state:
            self.get_logger().info(
                f"ASSI State Transition Detected: {self.current_assi_state} -> {new_state} "
                f"(Raw Code Recieved: {msg.data})"
            )
        self.current_assi_state = new_state

    def sdc_callback(self, msg: Bool):
        if msg.data != self.sdc_open:
            if msg.data:
                self.get_logger().error("SCS ALERT: Shutdown Circuit (SDC) has been OPENED!")
            else:
                self.get_logger().info("SCS STATUS: Shutdown Circuit (SDC) cleanly closed/reset.")
        self.sdc_open = msg.data

    def asms_callback(self, msg: Bool):
        if msg.data != self.asms_active:
            state_str = "ACTIVE" if msg.data else "INACTIVE"
            self.get_logger().info(f"SCS STATUS: Autonomous System Master Switch (ASMS) is now {state_str}.")
        self.asms_active = msg.data

    def res_callback(self, msg: Bool):
        if msg.data != self.res_estop:
            if msg.data:
                self.get_logger().error("SCS ALERT: Remote Emergency Stop (RES) has been EXTERNAL TRIGGERED!")
            else:
                self.get_logger().info("SCS STATUS: Remote Emergency Stop (RES) hardware fault cleared.")
        self.res_estop = msg.data

    def ebs_callback(self, msg: Bool):
        if msg.data != self.ebs_activated:
            if msg.data:
                self.get_logger().error("SCS ALERT: Emergency Brake System (EBS) has been ACTIVATED!")
            else:
                self.get_logger().info("SCS STATUS: Emergency Brake System (EBS) latch pressure released.")
        self.ebs_activated = msg.data

    def wd_ready_callback(self, msg: Bool):
        self.wd_is_ready = msg.data
        
    def accumulator_pressure_callback(self, msg: Float32):
        self.brake_accumulator_pressure = msg.data

    def line_pressure_callback(self, msg: Float32):
        self.brake_line_pressure = msg.data

    def ts_active_callback(self, msg: Bool):
        self.ts_status_active = msg.data

    def run_startup_sequence(self):
        """
            Executes the safety-critical initial checkup sequence.
            Deliberately stress-tests the hardware windowed watchdog path, checks energy storage,
            and validates the individual diagnostic isolation paths of both parallel EBS power MOSFETs.
            
            Args
            ------------------------------
            - None

            Returns
            ------------------------------
            - None (Manipulates discrete physical hardware outputs through independent driver sub-topics)
        """
        # Terminate timer thread handling once sequence validations check out cleanly
        if self.startup_sequence_complete:
            return

        now = self.get_clock().now()
        elapsed_step_time = (now - self.startup_timestamp).nanoseconds / 1e9

        # Instantiate generic tracking message types
        bool_msg = Bool()
        bool_msg.data = False
        self.startup_status_pub.publish(bool_msg)

        # Step 1: Start Toggling Watchdog Pulse Pin
        if self.startup_step == 1:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.get_logger().info("STARTUP STEP 1: Commencing supervisor watchdog line toggle stream.")
            self.startup_timestamp = now
            self.startup_step = 2

        # Step 2: Wait for Watchdog Logic to Acknowledge Pulse State
        elif self.startup_step == 2:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)  # Keep feeding watchdog
            if self.wd_is_ready:
                self.get_logger().info("STARTUP STEP 2: Watchdog acknowledged active state (`WD_is_ready` HIGH).")
                self.startup_timestamp = now
                self.startup_step = 3
            elif elapsed_step_time > 2.0:
                self.sequence_panic("Timeout waiting for external hardware watchdog to initialize.")

        # Step 3: Stop Toggling Watchdog Pulse Pin & Wait for Low Drop Compliance
        elif self.startup_step == 3:
            # Force the line low
            bool_msg.data = False
            self.wd_toggle_pub.publish(bool_msg)
            
            # Log once when entering the step tracking window
            if elapsed_step_time == 0.0 or elapsed_step_time < 0.015:
                self.get_logger().info("STARTUP STEP 3: Intentionally suppressing watchdog toggle to test drop line.")

            # If the watchdog drops low successfully within the threshold limit, progress forward
            if not self.wd_is_ready:
                self.get_logger().info("STARTUP STEP 4: Fail-safe verification successful. Watchdog dropped low cleanly.")
                self.startup_timestamp = now
                self.startup_step = 5
            
            # If it takes longer than 100ms to drop low, trigger an immediate safety panic
            elif elapsed_step_time > 0.10:
                self.sequence_panic("CRITICAL SAFETY FAILURE: External Watchdog failed to drop within 100ms window!")

        # Step 4: (Consolidated cleanly into Step 3's evaluation loop context window above)
        elif self.startup_step == 4:
            pass

        # Step 5: Resume Watchdog Pulse & Re-initialize Safety Stream
        elif self.startup_step == 5:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            if self.wd_is_ready:
                self.get_logger().info("STARTUP STEP 5: Watchdog signal safely re-engaged and stabilized.")
                self.startup_timestamp = now
                self.startup_step = 6
            elif elapsed_step_time > 2.0:
                self.sequence_panic("Failed to re-engage external watchdog path.")

        # Step 6: Verify EBS Energy Storage Reservoirs Are Filled
        elif self.startup_step == 6:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            MIN_ACCUMULATOR_BAR = 5.0
            if self.brake_accumulator_pressure >= MIN_ACCUMULATOR_BAR:
                self.get_logger().info(f"STARTUP STEP 6: EBS energy storage filled ({self.brake_accumulator_pressure} Bar).")
                self.startup_timestamp = now
                self.startup_step = 7
            elif elapsed_step_time > 3.0:
                self.sequence_panic(f"EBS pressure insufficient. Stored: {self.brake_accumulator_pressure} Bar.")

        # Step 7: Verify Core Mechanical Brake Line Static Pressure Configuration
        elif self.startup_step == 7:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            MIN_BRAKE_LINE_BAR = 3.0
            if self.brake_line_pressure >= MIN_BRAKE_LINE_BAR:
                self.get_logger().info(f"STARTUP STEP 7: Initial static hydraulic brake line pressure verified.")
                self.startup_timestamp = now
                self.startup_step = 8
            elif elapsed_step_time > 2.0:
                self.sequence_panic("Brake line pressure failed to stabilize within parameters.")

        # Step 8: Assert SDC Interlock Authorization Signal High
        elif self.startup_step == 8:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)  # Set AS_close_SDC High
            self.get_logger().info("STARTUP STEP 8: `AS_close_SDC` line asserted. Interlock system armed for TS.")
            self.startup_timestamp = now
            self.startup_step = 9

        # Step 9: Await Manual External TS Activation via ASR Cockpit/External Interaction Switch
        elif self.startup_step == 9:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            if self.ts_status_active:
                self.get_logger().info("STARTUP STEP 9: Tractive System (TS) active confirmation received.")
                self.startup_timestamp = now
                self.startup_step = 10
            elif elapsed_step_time > 15.0:  # Timeout boundary for the ASR to trigger the button
                self.sequence_panic("Timeout waiting for manual Tractive System activation sequence.")

        # Step 10: Isolate EBS Actuator Path 1 (Isolating Blue MOSFET No. 1)
        elif self.startup_step == 10:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            
            # Disable Actuator Powerstage 1 to test isolated redundancy on Path 2
            bool_msg.data = False
            self.ebs_actuator_1_pub.publish(bool_msg)
            self.get_logger().info("STARTUP STEP 10: Isolated EBS Actuator Powerstage 1. Evaluating Path 2 integrity.")
            self.startup_timestamp = now
            self.startup_step = 11

        # Step 11: Verify Hydraulic Pressure Holds via Secondary Path
        elif self.startup_step == 11:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            
            if self.brake_line_pressure >= 3.0:
                self.get_logger().info("STARTUP STEP 11: Redundancy Path 2 passed isolated system pressure hold test.")
                self.startup_timestamp = now
                self.startup_step = 12
            elif elapsed_step_time > 1.0:
                self.sequence_panic("CRITICAL SAFETY REDUNDANCY FAULT: Path 2 failed to maintain brake holding pressure.")

        # Step 12: Re-engage EBS Actuator Path 1 Powerstage
        elif self.startup_step == 12:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)  # Set True to re-engage
            self.get_logger().info("STARTUP STEP 12: Re-engaged EBS Actuator Powerstage 1.")
            self.startup_timestamp = now
            self.startup_step = 13

        # Step 13: Isolate EBS Actuator Path 2 (Isolating Blue MOSFET No. 2)
        elif self.startup_step == 13:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            
            # Disable Actuator Powerstage 2 to test isolated redundancy on Path 1
            bool_msg.data = False
            self.ebs_actuator_2_pub.publish(bool_msg)
            self.get_logger().info("STARTUP STEP 13: Isolated EBS Actuator Powerstage 2. Evaluating Path 1 integrity.")
            self.startup_timestamp = now
            self.startup_step = 14

        # Step 14: Verify Hydraulic Pressure Holds via Primary Path
        elif self.startup_step == 14:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            
            if self.brake_line_pressure >= 3.0:
                self.get_logger().info("STARTUP STEP 14: Redundancy Path 1 passed isolated system pressure hold test.")
                self.startup_timestamp = now
                self.startup_step = 15
            elif elapsed_step_time > 1.0:
                self.sequence_panic("CRITICAL SAFETY REDUNDANCY FAULT: Path 1 failed to maintain brake holding pressure.")

        # Step 15: Re-engage EBS Actuator Path 2 Powerstage
        elif self.startup_step == 15:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            self.ebs_actuator_2_pub.publish(bool_msg)  # Set True to re-engage
            self.get_logger().info("STARTUP STEP 15: Re-engaged EBS Actuator Powerstage 2. All safety paths normal.")
            self.startup_timestamp = now
            self.startup_step = 16

        # Step 16: Transition Internal Flag Configuration into Fully Checked System Profiles
        elif self.startup_step == 16:
            self.startup_sequence_complete = True
            self.startup_timer.cancel()  # Destroy the high-frequency startup verification timer instance
            self.get_logger().info("STARTUP STEP 16: Sequence verification completed successfully. System ready.")
            
            # Publish ready message
            bool_msg.data = True
            self.startup_status_pub(bool_msg)

    def sequence_panic(self, fault_reason: str):
        """Helper to drop SDC lines immediately and trip the software node state during setup crashes."""
        bool_msg = Bool()
        bool_msg.data = False
        self.wd_toggle_pub.publish(bool_msg)
        self.as_close_sdc_pub.publish(bool_msg)
        self.ebs_actuator_1_pub.publish(bool_msg)
        self.ebs_actuator_2_pub.publish(bool_msg)
        self.startup_timer.cancel()
        
        self.current_assi_state = VehicleStatus.AS_EMERGENCY
        self.get_logger().fatal(f"STARTUP SEQUENCER ABORTED! Reason: {fault_reason}")

    def control_loop(self):
        """
            Periodic 50 Hz evaluation loop compiling all subsystem variables into a unified 
            telemetry payload. Monitors safety compliance transitions and updates global logs.
            
            Args
            ------------------------------
            - None

            Returns
            ------------------------------
            - None (Publishes state serialization onto the shared `vehicle_status` DDS topic)
        """
        # Continuously keep the external watchdog fed once the startup routine clears out safely
        if not self.startup_sequence_complete:
            self.get_logger().info("Startup checks incomplete, status monitoring paused.")
            
        bool_msg = Bool()
        bool_msg.data = True
        self.wd_toggle_pub.publish(bool_msg)
            

        status_msg = VehicleStatus()
        status_msg.header.stamp = self.get_clock().now().to_msg()
        status_msg.header.frame_id = "base_link"

        #TODO Any other safety critical signals needs to be added
        status_msg.assi_state = self.current_assi_state
        status_msg.shutdown_circuit_open = self.sdc_open
        status_msg.asms_on = self.asms_active
        status_msg.res_emergency_stop = self.res_estop
        status_msg.eb_activated = self.ebs_activated
        status_msg.throttle_gated = self.throttle_gated_status
        
        # Calculate compound interlock state fault
        fault_state = (self.sdc_open or self.res_estop or self.ebs_activated)
        status_msg.scs_fault = fault_state

        # Alert the log stream immediately upon fault boundary transitions
        if fault_state:
            self.get_logger().error(
                f"SCS Fault Vector Triggered! SDC Open: {self.sdc_open} | "
                f"RES E-Stop: {self.res_estop} | EBS Active: {self.ebs_activated}"
            )
            
        # --- Periodic Healthy Status Printout ---
        if not fault_state and self.current_assi_state != VehicleStatus.AS_EMERGENCY:
            current_time = self.get_clock().now()
            elapsed_time = current_time - self.last_health_print_time
            
            if elapsed_time.nanoseconds >= 1e9:  # 1.0 second throttle
                state_desc = "DRIVING" if self.i_state_driving_valid() else "STAGED/READY"
                
                self.get_logger().info(
                    f"System Nominal: All interlocks secure. Vehicle is operating correctly ({state_desc})."
                )
                self.last_health_print_time = current_time

        self.status_pub.publish(status_msg)

    def throttle_gate_callback(self, msg: Float32):
        """
            Intercepts raw request inputs from the planning/control layers, validating the 
            current operational tracking context before passing commands or suppressing them to 0.0.
            
            Args
            ------------------------------
            - msg: A ROS message of type `Float32`, containing the raw target throttle percentage.

            Returns
            ------------------------------
            - None (Publishes bounded or zeroed out data payloads onto the `gated_throttle` topic)
        """
        gated_msg = Float32()

        # Enforce strict blocking gate if raw commands arrive before completing the 16-step check
        if self.i_state_driving_valid() and self.startup_sequence_complete:
            if msg.data > self.max_throttle:
                self.get_logger().info(
                    f"Control Path Notice: Raw throttle ({msg.data}%) capped to maximum "
                    f"allowance parameter boundary ({self.max_throttle}%)."
                )
                gated_msg.data = self.max_throttle
            else:
                gated_msg.data = msg.data
                
            self.throttle_gated_status = False
            self.gated_throttle_pub.publish(gated_msg)
        else:
            gated_msg.data = 0.0
            self.throttle_gated_status = True
            self.gated_throttle_pub.publish(gated_msg)

            if msg.data > 0.01:
                self.get_logger().warn(
                    f"Propulsion command dropped! Throttle blocked while in invalid state or pre start up checking: "
                    f"{self.current_assi_state}",
                    throttle_duration_sec=1.0
                )

def main(args=None):
    rclpy.init(args=args)
    node = VehicleStatusMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()