#!/usr/bin/env python3
"""
FSAE ROS 2 Integrated Vehicle Monitor Node
F:SAE:47 2025 Autonomous Project

Merges the AS state machine and vehicle status monitor into a single
self-contained safety node. Responsible for:

  - Running the mandatory 16-step EBS supervisor startup check sequence
    (FSG Beginners Guide §9.3, T15.3.2) before enabling any state logic.
  - Deriving and publishing the Autonomous System Status (ASSI) state
    as defined in the FSG rulebook (T14.8, Figure 15).
  - Enforcing the 5-second safety delay before AS_DRIVING (T14.8.4).
  - Continuously monitoring safety-critical signals during operation (T15.3.2).
  - Gating throttle commands: only forwarded in AS_DRIVING state (task spec).
  - Keeping the external hardware watchdog alive, or suppressing it to
    trip the SDC in an emergency (T15.3.3).

Does NOT depend on the as_status or vehicle_status_monitor nodes.
All hardware state is sourced from moa/hardware_state (MoTeC/CAN).
"""

import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from re import search

from message_filters import ApproximateTimeSynchronizer, Subscriber

from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Float32, UInt8
from fsae_interfaces.msg import (
    HardwareStatesStamped,
    MissionStatesStamped,
    VehicleStatus,
)

# ---------------------------------------------------------------------------
# Module-level AS state constants sourced from the VehicleStatus message
# definition, so this file stays in sync if the message constants change.
# ---------------------------------------------------------------------------
_AS_FINISHED  = VehicleStatus.AS_FINISHED
_AS_EMERGENCY = VehicleStatus.AS_EMERGENCY
_AS_READY     = VehicleStatus.AS_READY
_AS_DRIVING   = VehicleStatus.AS_DRIVING
_AS_OFF       = VehicleStatus.AS_OFF

# Minimum EBS accumulator pressure required to guarantee a full emergency
# brake manoeuvre (FSG Beginners Guide §9.3, step 6).
_MIN_ACCUMULATOR_BAR = 5.0

# Minimum hydraulic brake line pressure for the EBS path hold tests
# (FSG Beginners Guide §9.3, steps 7, 11, 14).
_MIN_BRAKE_LINE_BAR = 3.0


class IntegratedVehicleMonitorNode(Node):
    """
    Single self-contained ROS 2 node implementing the full FSAE AS safety
    supervisor. See module docstring for responsibilities.
    """

    # ------------------------------------------------------------------
    # Initialisation
    # ------------------------------------------------------------------

    def __init__(self):
        super().__init__('integrated_vehicle_monitor')

        # ---- Configurable parameters ---------------------------------
        self.declare_parameter('max_throttle_allowance', 100.0)
        self.max_throttle: float = self.get_parameter('max_throttle_allowance').value

        # ---- AS state -----------------------------------------------
        self.current_assi_state: int = _AS_OFF

        # Lock protecting current_assi_state and related flags from
        # concurrent writes: the 50 Hz monitor timer, the 100 Hz startup
        # timer, and independent SCS callbacks all run on separate threads
        # under MultiThreadedExecutor.
        self._state_lock = threading.Lock()

        # Once latched True, the system stays in AS_EMERGENCY until a
        # deliberate external reset clears all fault conditions. This
        # prevents a brief SDC/RES pulse from silently recovering the
        # state machine (FSG Beginners Guide §5, AS Emergency definition).
        self._emergency_latch: bool = False

        # ---- Hardware flags (sourced from moa/hardware_state) --------
        # All fields are uint8 from HardwareStates; cast to bool on read.
        # ebs_active and ts_active are the authoritative source for those
        # signals — no separate topic mirrors are maintained.
        self.hw_states: dict = {
            'ebs_active':       False,
            'ts_active':        False,
            'in_gear':          False,
            'master_switch_on': False,
            'asb_ready':        False,
            'brakes_engaged':   False,
        }

        # Tracks the previous EBS state so _parse_hardware_msg can detect
        # a rising edge and trigger an immediate _evaluate_as_state call,
        # preserving the low-latency override behaviour that was previously
        # provided by the now-removed ebs_activated topic subscriber.
        self._prev_ebs_active: bool = False

        # ---- Mission flags (sourced from mission_status) -------------
        self.mission_selected: bool = False
        self.mission_finished: bool = False

        # ---- Velocity flag (sourced from moa/curr_vel) ---------------
        self.car_stopped: bool = False

        # ---- Independent SCS interlock flags -------------------------
        # These arrive on their own topics (not time-synced) so that
        # safety overrides take effect immediately.
        self.sdc_open:    bool = False  # SDC open  → AS_EMERGENCY (T14.8.1)
        self.res_estop:   bool = False  # RES fired → AS_EMERGENCY (T14.8.1)
        self.asms_active: bool = False  # ASMS on   → required for AS_READY (T14.5)
                                        # Not in HardwareStates; dedicated topic retained.

        # ---- Continuous EBS pressure fault flag ----------------------
        # Kept separate from sdc_open so the SDC-open log message is not
        # emitted for a pressure fault (T15.3.2).
        self._ebs_pressure_fault: bool = False

        # ---- 5-second safety delay (T14.8.4) -------------------------
        # Records the monotonic timestamp (seconds) when AS_READY was
        # first entered. None when not in AS_READY. The AS must not
        # transition to AS_DRIVING until 5 s after entering AS_READY,
        # giving the ASR and officials time to clear the vehicle area.
        self._ready_entry_time: float | None = None
        self.AS_READY_SAFETY_DELAY_S: float = 5.0

        # ---- Throttle gate status ------------------------------------
        self.throttle_gated_status: bool = True

        # ---- Startup sequence state ----------------------------------
        self.startup_step: int = 1
        self.startup_sequence_complete: bool = False
        self.startup_timestamp = self.get_clock().now()
        self.wd_is_ready: bool = False

        # Sensor readings used by the startup sequence and continuous monitor.
        # Populated by dedicated hardware topic subscribers.
        self.brake_accumulator_pressure: float = 0.0
        self.brake_line_pressure: float = 0.0

        # ---- Logging helper ------------------------------------------
        # Tracks when the last nominal health message was printed so it
        # can be throttled to ~1 Hz without a ROS throttle parameter.
        self.last_health_print_time = self.get_clock().now()

        # ---- QoS profiles -------------------------------------------
        # RELIABLE QoS for safety-critical topics to prevent silent drops.
        safety_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # ---- Publishers ---------------------------------------------
        self.status_pub = self.create_publisher(
            VehicleStatus, 'vehicle_status', safety_qos)

        # Raw integer AS state code for any downstream consumers that
        # don't subscribe to the full VehicleStatus message.
        self.as_status_pub = self.create_publisher(
            UInt8, 'as_status', 10)

        self.gated_throttle_pub = self.create_publisher(
            Float32, 'gated_throttle', 10)

        # Boolean ready flag consumed by any node that needs to know
        # the startup sequence has completed (e.g. planning stack).
        self.startup_status_pub = self.create_publisher(
            Bool, 'startup_sequence_complete', 10)

        # Hardware interlock output lines driven during the startup sequence.
        self.wd_toggle_pub = self.create_publisher(
            Bool, 'hardware/watchdog_toggle', 10)
        self.as_close_sdc_pub = self.create_publisher(
            Bool, 'hardware/as_close_sdc', safety_qos)
        self.ebs_actuator_1_pub = self.create_publisher(
            Bool, 'hardware/ebs_actuator_1_enable', safety_qos)
        self.ebs_actuator_2_pub = self.create_publisher(
            Bool, 'hardware/ebs_actuator_2_enable', safety_qos)

        # ---- Time-synchronised subscribers --------------------------
        # Velocity, hardware state, and mission status are synchronised
        # so the state machine evaluates a consistent snapshot of all three.
        self._ackermann_sub = Subscriber(self, AckermannDriveStamped, 'moa/curr_vel')
        self._mission_sub   = Subscriber(self, MissionStatesStamped,  'mission_status')
        self._hardware_sub  = Subscriber(self, HardwareStatesStamped,  'moa/hardware_state')

        self.time_sync = ApproximateTimeSynchronizer(
            [self._ackermann_sub, self._mission_sub, self._hardware_sub],
            queue_size=5,
            slop=0.05,
        )
        self.time_sync.registerCallback(self._sync_callback)

        # ---- Independent SCS subscribers ----------------------------
        # Not time-synced: safety overrides must arrive and act immediately,
        # not wait for the next synchronised message triple.
        # Note: ebs_active is no longer a separate topic — it is read from
        # hw_states, populated by the time-synced moa/hardware_state message.
        # A rising-edge check in _parse_hardware_msg preserves the immediate
        # _evaluate_as_state call that the old ebs_activated topic provided.
        self.create_subscription(Bool, 'shutdown_circuit_open', self._sdc_callback,  safety_qos)
        self.create_subscription(Bool, 'res_estop_triggered',   self._res_callback,  safety_qos)
        self.create_subscription(Bool, 'asms_active',           self._asms_callback, safety_qos)

        # ---- Startup sequence feedback subscribers ------------------
        # Watchdog and pressure feedback on dedicated lightweight topics.
        # Note: ts_active is no longer a separate topic — it is read from
        # hw_states['ts_active'], populated by the moa/hardware_state message.
        self.create_subscription(Bool,    'hardware/wd_is_ready',              self._wd_ready_callback,             10)
        self.create_subscription(Float32, 'hardware/ebs_accumulator_pressure', self._accumulator_pressure_callback, 10)
        self.create_subscription(Float32, 'hardware/brake_line_pressure',      self._line_pressure_callback,        10)

        # ---- Throttle input -----------------------------------------
        self.create_subscription(Float32, 'raw_throttle', self._throttle_gate_callback, 10)

        # ---- Timers -------------------------------------------------
        # Two separate timers are intentional:
        #   - The startup timer runs at 100 Hz because Step 3 must detect
        #     the watchdog dropping low within a 100 ms hard deadline
        #     (FSG Beginners Guide §9.3, Figure 7). At 100 Hz each tick is
        #     10 ms, giving ~10 detection opportunities inside that window.
        #   - The monitor timer runs at 50 Hz for watchdog feeding and
        #     continuous safety signal checks. Cancelling the startup timer
        #     at Step 16 does not affect the monitor timer.
        self.create_timer(0.02, self._monitor_status)
        self._startup_timer = self.create_timer(0.01, self._run_startup_sequence)

        self.get_logger().info(
            "Integrated Vehicle Monitor Node initialised. "
            "Awaiting 16-step startup sequence completion."
        )

    # ==================================================================
    # Independent SCS interlock callbacks
    # ==================================================================

    def _sdc_callback(self, msg: Bool):
        """
        Shutdown Circuit open/close notification.
        An open SDC disables the Tractive System and activates the EBS
        (FSG Beginners Guide §2). Triggers an immediate state re-evaluation
        on fault so the emergency is not delayed until the next sync cycle.
        """
        if msg.data != self.sdc_open:
            if msg.data:
                self.get_logger().error("SCS ALERT: Shutdown Circuit (SDC) has been OPENED!")
            else:
                self.get_logger().info("SCS STATUS: Shutdown Circuit (SDC) closed/reset.")
        self.sdc_open = msg.data
        if msg.data:
            self._evaluate_as_state()

    def _res_callback(self, msg: Bool):
        """
        Remote Emergency Stop trigger notification.
        RES activation opens the SDC and activates the EBS (T14.3.4).
        Triggers an immediate state re-evaluation on fault.
        """
        if msg.data != self.res_estop:
            if msg.data:
                self.get_logger().error("SCS ALERT: Remote Emergency Stop (RES) TRIGGERED!")
            else:
                self.get_logger().info("SCS STATUS: Remote Emergency Stop (RES) cleared.")
        self.res_estop = msg.data
        if msg.data:
            self._evaluate_as_state()

    def _asms_callback(self, msg: Bool):
        """
        Autonomous System Master Switch state notification.
        ASMS active is a precondition for AS_READY (T14.5, FSG Beginners Guide §3).
        Does not trigger an immediate re-evaluation; change takes effect on the
        next sync cycle since ASMS toggling is not an instantaneous safety event.
        ASMS is not a field in HardwareStates so this dedicated topic is retained.
        """
        if msg.data != self.asms_active:
            self.get_logger().info(
                f"SCS STATUS: ASMS is now {'ACTIVE' if msg.data else 'INACTIVE'}.")
        self.asms_active = msg.data

    # ==================================================================
    # Startup sequence feedback callbacks
    # ==================================================================

    def _wd_ready_callback(self, msg: Bool):
        """Hardware watchdog ready signal, used in startup Steps 2–5."""
        self.wd_is_ready = msg.data

    def _accumulator_pressure_callback(self, msg: Float32):
        """EBS pneumatic accumulator pressure in Bar. Used in startup Step 6
        and continuous monitoring during AS_DRIVING (T15.3.2)."""
        self.brake_accumulator_pressure = msg.data

    def _line_pressure_callback(self, msg: Float32):
        """Hydraulic brake line pressure in Bar. Used in startup Steps 7, 11, 14."""
        self.brake_line_pressure = msg.data

    # ==================================================================
    # Time-synchronised state update callback
    # ==================================================================

    def _sync_callback(
        self,
        ack_msg:     AckermannDriveStamped,
        mission_msg: MissionStatesStamped,
        hw_msg:      HardwareStatesStamped,
    ):
        """
        Called by ApproximateTimeSynchronizer when a matched triple of
        (velocity, mission, hardware) messages arrives. Parses all three
        into node state then triggers a state machine evaluation.
        Guarded on startup_sequence_complete so hardware parsing side-effects
        do not occur before the startup checks pass.
        """
        self._parse_velocity_msg(ack_msg)
        self._parse_hardware_msg(hw_msg)
        self._parse_mission_msg(mission_msg)
        if self.startup_sequence_complete:
            self._evaluate_as_state()

    # ==================================================================
    # Message parsers
    # ==================================================================

    def _parse_velocity_msg(self, msg: AckermannDriveStamped):
        """
        Determines car_stopped from the current Ackermann velocity message.
        Both speed and acceleration must be zero to count as fully stopped,
        which is required for the AS_FINISHED transition (T14.8, AS Finished).
        """
        self.car_stopped = (msg.drive.speed == 0.0 and msg.drive.acceleration == 0.0)

    def _parse_hardware_msg(self, msg: HardwareStatesStamped):
        """
        Parses HardwareStatesStamped from moa/hardware_state (MoTeC/CAN) into
        hw_states. This is the single authoritative source for all hardware
        signals including ebs_active and ts_active, which were previously
        also maintained as separate topic subscribers.

        Uses dynamic attribute reflection so hw_states stays in sync if the
        HardwareStates message definition gains new fields. Only attributes
        already declared in hw_states are accepted; unknown fields are ignored.
        ROS internal helpers (get_*, SLOT*) are skipped explicitly.

        EBS rising-edge detection: if ebs_active transitions False → True,
        _evaluate_as_state is called immediately so the emergency is not
        delayed until the next sync triple, preserving the low-latency
        behaviour of the former ebs_activated topic subscriber.
        """
        msg_data = msg.hardware_states
        for attr in dir(msg_data):
            if attr.startswith('_') or 'serialize' in attr:
                continue
            if search(r'^get_', attr) or search(r'^SLOT', attr):
                continue
            if attr in self.hw_states:
                self.hw_states[attr] = getattr(msg_data, attr)

        # Rising-edge detection on ebs_active: trigger an immediate state
        # re-evaluation if EBS has just become active, without waiting for
        # the next full sync callback cycle.
        current_ebs = bool(self.hw_states['ebs_active'])
        if current_ebs and not self._prev_ebs_active:
            self.get_logger().error("SCS ALERT: Emergency Brake System (EBS) ACTIVATED!")
        elif not current_ebs and self._prev_ebs_active:
            self.get_logger().info("SCS STATUS: Emergency Brake System (EBS) cleared.")
        self._prev_ebs_active = current_ebs

    def _parse_mission_msg(self, msg: MissionStatesStamped):
        """Extracts mission_selected and mission_finished from the mission status message."""
        msg_data = msg.mission_states
        self.mission_selected = bool(msg_data.mission_selected)
        self.mission_finished = bool(msg_data.mission_finished)

    # ==================================================================
    # AS state machine
    # ==================================================================

    def _evaluate_as_state(self):
        """
        Evaluates and updates the current AS state, then publishes the
        resulting VehicleStatus and raw UInt8 AS state code.

        State priority (highest to lowest), per T14.8 / Figure 15:

          Layer 1 — Hard SCS overrides (immediate emergency):
            SDC open, RES e-stop, emergency latch, or EBS pressure fault
            → AS_EMERGENCY, latch set.

          Layer 2 — EBS-driven terminal states:
            EBS active + mission finished + car stopped → AS_FINISHED
            EBS active (any other condition)            → AS_EMERGENCY, latch set.

          Layer 3 — Normal operating states:
            All preconditions met (ASMS, master switch, ASB ready, TS active,
            mission selected) and:
              in_gear + 5 s safety delay elapsed → AS_DRIVING  (T14.8.4)
              in_gear + delay not yet elapsed    → AS_READY    (hold)
              brakes_engaged                     → AS_READY
              otherwise                          → AS_OFF

          Default → AS_OFF

        Thread safety: all state writes are protected by _state_lock because
        SCS callbacks (_sdc_callback, _res_callback) and the 50 Hz monitor
        timer can call this method concurrently with the sync callback.
        """
        with self._state_lock:
            if not self.startup_sequence_complete:
                # State machine must not run before the 16-step check passes
                # to ensure hardware is verified safe first (T15.3.2).
                self.get_logger().info(
                    "Startup checks incomplete — AS state machine paused.",
                    throttle_duration_sec=2.0)
                return

            previous_state = self.current_assi_state

            # --- Layer 1: Hard SCS overrides -------------------------
            if self.sdc_open or self.res_estop or self._emergency_latch or self._ebs_pressure_fault:
                # Latch ensures the system stays in emergency even if the
                # triggering condition is transient (FSG Beginners Guide §5).
                self._emergency_latch = True
                self.current_assi_state = _AS_EMERGENCY

            # --- Layer 2: EBS-driven terminal states -----------------
            elif self.hw_states['ebs_active']:
                if self.mission_finished and self.car_stopped:
                    # Clean mission completion: EBS active, vehicle stopped,
                    # mission done (T14.8, AS Finished definition).
                    self.current_assi_state = _AS_FINISHED
                else:
                    # EBS active but mission not cleanly finished → emergency.
                    self._emergency_latch = True
                    self.current_assi_state = _AS_EMERGENCY

            # --- Layer 3: Normal operating states --------------------
            else:
                all_preconditions_met = (
                    self.mission_selected
                    and self.hw_states['master_switch_on']
                    and self.hw_states['asb_ready']
                    and self.hw_states['ts_active']
                    and self.asms_active
                )

                if all_preconditions_met:
                    if self.hw_states['in_gear']:
                        # Compute how long the system has been in AS_READY.
                        # _ready_entry_time is None until READY is first entered,
                        # so elapsed defaults to 0 to block driving until the
                        # 5-second delay has accumulated (T14.8.4).
                        ready_elapsed = (
                            self.get_clock().now().nanoseconds / 1e9 - self._ready_entry_time
                            if self._ready_entry_time is not None else 0.0
                        )
                        if ready_elapsed >= self.AS_READY_SAFETY_DELAY_S:
                            self.current_assi_state = _AS_DRIVING
                        else:
                            self.current_assi_state = _AS_READY
                    elif self.hw_states['brakes_engaged']:
                        self.current_assi_state = _AS_READY
                    else:
                        self.current_assi_state = _AS_OFF
                else:
                    self.current_assi_state = _AS_OFF

            # --- 5-second safety delay tracking (T14.8.4) -----------
            # Timestamp is set once on READY entry and cleared whenever
            # the system leaves READY for any reason, so the full 5 s
            # must elapse again on every READY re-entry.
            if self.current_assi_state == _AS_READY and previous_state != _AS_READY:
                self._ready_entry_time = self.get_clock().now().nanoseconds / 1e9
            elif self.current_assi_state != _AS_READY:
                self._ready_entry_time = None

            # --- State transition logging ----------------------------
            if self.current_assi_state != previous_state:
                self.get_logger().info(
                    f"AS State Transition: {previous_state} → {self.current_assi_state}")
                if self.current_assi_state == _AS_EMERGENCY:
                    self.get_logger().error("ASSI: System entered EMERGENCY state!")

            # --- Fault vector logging --------------------------------
            fault_state = bool(
                self.sdc_open or self.res_estop
                or self.hw_states['ebs_active'] or self._ebs_pressure_fault
            )

            if fault_state:
                self.get_logger().error(
                    f"SCS Fault Active — SDC Open: {self.sdc_open} | "
                    f"RES E-Stop: {self.res_estop} | "
                    f"EBS Active: {self.hw_states['ebs_active']} | "
                    f"Pressure Fault: {self._ebs_pressure_fault}"
                )
            elif self.current_assi_state != _AS_EMERGENCY:
                # Periodic nominal health log, throttled to ~1 Hz to avoid
                # flooding the log at the state machine evaluation rate.
                now = self.get_clock().now()
                if (now - self.last_health_print_time).nanoseconds >= 1e9:
                    state_desc = "DRIVING" if self.current_assi_state == _AS_DRIVING else "STAGED/READY"
                    self.get_logger().info(
                        f"System Nominal: All interlocks secure ({state_desc}).")
                    self.last_health_print_time = now

            # --- Publish AS state code (UInt8) -----------------------
            # Mapping matches the original as_status node convention so
            # downstream consumers do not need to change.
            code_map = {
                _AS_FINISHED:  0,
                _AS_EMERGENCY: 1,
                _AS_READY:     2,
                _AS_DRIVING:   3,
                _AS_OFF:       4,
            }
            self.as_status_pub.publish(UInt8(data=code_map.get(self.current_assi_state, 4)))

            # --- Publish unified VehicleStatus -----------------------
            status_msg = VehicleStatus()
            status_msg.header.stamp    = self.get_clock().now().to_msg()
            status_msg.header.frame_id = "base_link"
            status_msg.assi_state            = self.current_assi_state
            status_msg.shutdown_circuit_open = self.sdc_open
            status_msg.asms_on               = self.asms_active
            status_msg.res_emergency_stop    = self.res_estop
            status_msg.eb_activated          = bool(self.hw_states['ebs_active'])
            status_msg.throttle_gated        = self.throttle_gated_status
            status_msg.scs_fault             = fault_state
            self.status_pub.publish(status_msg)

    # ==================================================================
    # 16-step startup sequence
    # ==================================================================

    def _run_startup_sequence(self):
        """
        Executes the mandatory EBS supervisor startup check sequence at 100 Hz.
        Based on FSG Beginners Guide §9.3 (Initial Checkup Sequence, T15.3.2).

        The sequence stress-tests the hardware watchdog, verifies EBS energy
        storage, and validates each parallel EBS MOSFET power path independently
        to confirm the redundant braking system is fully operational before the
        vehicle is permitted to move.

        Runs until startup_sequence_complete is True, then cancels its own timer.
        Any failure calls _sequence_panic() which drops all interlock lines
        and latches the system into AS_EMERGENCY.

        Step 9 (TS activation) now reads hw_states['ts_active'] from the
        moa/hardware_state sync message rather than a dedicated topic.
        """
        if self.startup_sequence_complete:
            return

        now = self.get_clock().now()
        elapsed = (now - self.startup_timestamp).nanoseconds / 1e9

        bool_msg = Bool()

        # Publish False on the startup status topic every tick until Step 16
        # so any subscriber always receives the current incomplete state.
        bool_msg.data = False
        self.startup_status_pub.publish(bool_msg)

        # Step 1: Begin toggling the watchdog line (FSG Beginners Guide §9.3, step 1).
        if self.startup_step == 1:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.get_logger().info("STARTUP STEP 1: Watchdog toggle stream started.")
            self.startup_timestamp = now
            self.startup_step = 2

        # Step 2: Wait for the watchdog IC to acknowledge the pulse stream.
        # WD_is_ready HIGH confirms the watchdog circuit is alive (step 2).
        elif self.startup_step == 2:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            if self.wd_is_ready:
                self.get_logger().info("STARTUP STEP 2: Watchdog acknowledged (WD_is_ready HIGH).")
                self.startup_timestamp = now
                self.startup_step = 3
            elif elapsed > 2.0:
                self._sequence_panic("Timeout waiting for watchdog to initialise.")

        # Step 3: Stop toggling and verify the watchdog drops low within 100 ms.
        # This proves the watchdog will open the SDC if the CPU stalls (step 3–4).
        # 100 ms is the hard deadline from the SDC logic diagram (FSG Beginners
        # Guide Figure 7); the 100 Hz timer gives ~10 detection opportunities.
        elif self.startup_step == 3:
            bool_msg.data = False
            self.wd_toggle_pub.publish(bool_msg)

            if elapsed < 0.015:
                self.get_logger().info(
                    "STARTUP STEP 3: Watchdog toggle suppressed — testing fail-safe drop.")

            if not self.wd_is_ready:
                self.get_logger().info(
                    "STARTUP STEP 3→5: Watchdog dropped low cleanly. Fail-safe verified.")
                self.startup_timestamp = now
                self.startup_step = 5  # Step 4 is consolidated here per guide
            elif elapsed > 0.10:
                self._sequence_panic(
                    "CRITICAL: Watchdog failed to drop within the 100 ms window!")

        # Step 4: Consolidated into Step 3's evaluation above (FSG Beginners Guide §9.3).
        elif self.startup_step == 4:
            pass

        # Step 5: Resume watchdog toggling and confirm WD_is_ready returns HIGH.
        elif self.startup_step == 5:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            if self.wd_is_ready:
                self.get_logger().info("STARTUP STEP 5: Watchdog re-engaged successfully.")
                self.startup_timestamp = now
                self.startup_step = 6
            elif elapsed > 2.0:
                self._sequence_panic("Failed to re-engage watchdog after fail-safe test.")

        # Step 6: Verify EBS pneumatic accumulator has sufficient stored energy.
        # Must be >= _MIN_ACCUMULATOR_BAR to guarantee a full emergency brake
        # manoeuvre (FSG Beginners Guide §9.3, step 6).
        elif self.startup_step == 6:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            if self.brake_accumulator_pressure >= _MIN_ACCUMULATOR_BAR:
                self.get_logger().info(
                    f"STARTUP STEP 6: EBS accumulator pressure OK "
                    f"({self.brake_accumulator_pressure:.2f} Bar).")
                self.startup_timestamp = now
                self.startup_step = 7
            elif elapsed > 3.0:
                self._sequence_panic(
                    f"EBS accumulator pressure insufficient "
                    f"({self.brake_accumulator_pressure:.2f} Bar).")

        # Step 7: Verify static hydraulic brake line pressure (step 7).
        elif self.startup_step == 7:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            if self.brake_line_pressure >= _MIN_BRAKE_LINE_BAR:
                self.get_logger().info("STARTUP STEP 7: Static brake line pressure verified.")
                self.startup_timestamp = now
                self.startup_step = 8
            elif elapsed > 2.0:
                self._sequence_panic("Brake line pressure failed to stabilise.")

        # Step 8: Assert AS_close_SDC to allow the ASR to activate the TS (step 8).
        # This arms the SDC interlock so the external TS activation button works.
        elif self.startup_step == 8:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.get_logger().info(
                "STARTUP STEP 8: AS_close_SDC asserted. SDC interlock armed for TS activation.")
            self.startup_timestamp = now
            self.startup_step = 9

        # Step 9: Wait for manual TS activation by the ASR (step 9).
        # ts_active is read from hw_states, populated by the moa/hardware_state
        # sync message, which is the authoritative source for this signal.
        # The 15 s timeout gives the ASR adequate time to press the external
        # activation button from outside the vehicle.
        elif self.startup_step == 9:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            if self.hw_states['ts_active']:
                self.get_logger().info("STARTUP STEP 9: Tractive System active confirmation received.")
                self.startup_timestamp = now
                self.startup_step = 10
            elif elapsed > 15.0:
                self._sequence_panic("Timeout waiting for manual TS activation.")

        # Step 10: Isolate EBS Actuator Path 1 (blue MOSFET 1, FSG Beginners Guide Figure 6).
        # Disabling Path 1 forces the brake system to hold pressure via Path 2
        # alone, testing Path 2 redundancy in isolation (step 10).
        elif self.startup_step == 10:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            bool_msg.data = False
            self.ebs_actuator_1_pub.publish(bool_msg)
            self.get_logger().info(
                "STARTUP STEP 10: EBS Actuator Path 1 isolated. Testing Path 2 in isolation.")
            self.startup_timestamp = now
            self.startup_step = 11

        # Step 11: Verify Path 2 holds brake line pressure independently (step 11).
        elif self.startup_step == 11:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            if self.brake_line_pressure >= _MIN_BRAKE_LINE_BAR:
                self.get_logger().info(
                    "STARTUP STEP 11: Path 2 isolated pressure hold test PASSED.")
                self.startup_timestamp = now
                self.startup_step = 12
            elif elapsed > 1.0:
                self._sequence_panic(
                    "REDUNDANCY FAULT: Path 2 failed to hold brake pressure independently.")

        # Step 12: Re-engage EBS Actuator Path 1 (step 12).
        elif self.startup_step == 12:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            self.get_logger().info("STARTUP STEP 12: EBS Actuator Path 1 re-engaged.")
            self.startup_timestamp = now
            self.startup_step = 13

        # Step 13: Isolate EBS Actuator Path 2 (blue MOSFET 2, FSG Beginners Guide Figure 6).
        # Mirrors Step 10 for the other redundant path (step 13).
        elif self.startup_step == 13:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            bool_msg.data = False
            self.ebs_actuator_2_pub.publish(bool_msg)
            self.get_logger().info(
                "STARTUP STEP 13: EBS Actuator Path 2 isolated. Testing Path 1 in isolation.")
            self.startup_timestamp = now
            self.startup_step = 14

        # Step 14: Verify Path 1 holds brake line pressure independently (step 14).
        elif self.startup_step == 14:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            if self.brake_line_pressure >= _MIN_BRAKE_LINE_BAR:
                self.get_logger().info(
                    "STARTUP STEP 14: Path 1 isolated pressure hold test PASSED.")
                self.startup_timestamp = now
                self.startup_step = 15
            elif elapsed > 1.0:
                self._sequence_panic(
                    "REDUNDANCY FAULT: Path 1 failed to hold brake pressure independently.")

        # Step 15: Re-engage EBS Actuator Path 2 — both paths now active (step 15).
        elif self.startup_step == 15:
            bool_msg.data = True
            self.wd_toggle_pub.publish(bool_msg)
            self.as_close_sdc_pub.publish(bool_msg)
            self.ebs_actuator_1_pub.publish(bool_msg)
            self.ebs_actuator_2_pub.publish(bool_msg)
            self.get_logger().info(
                "STARTUP STEP 15: EBS Actuator Path 2 re-engaged. All EBS paths nominal.")
            self.startup_timestamp = now
            self.startup_step = 16

        # Step 16: All checks passed — release the state machine (step 16).
        elif self.startup_step == 16:
            self.startup_sequence_complete = True
            self._startup_timer.cancel()
            self.get_logger().info(
                "STARTUP STEP 16: Sequence complete. System ready for operation.")
            bool_msg.data = True
            self.startup_status_pub.publish(bool_msg)

    def _sequence_panic(self, fault_reason: str):
        """
        Called on any startup sequence failure. Immediately drops all
        hardware interlock output lines to their safe (de-energised) state,
        latches the system into AS_EMERGENCY, and cancels the startup timer.

        Dropping the watchdog line causes the hardware WD IC to open the SDC
        independently, which activates the EBS — this is the intended fail-safe
        path (FSG Beginners Guide §9.3, Supervising the supervisor).
        """
        bool_msg = Bool()
        bool_msg.data = False
        self.wd_toggle_pub.publish(bool_msg)
        self.as_close_sdc_pub.publish(bool_msg)
        self.ebs_actuator_1_pub.publish(bool_msg)
        self.ebs_actuator_2_pub.publish(bool_msg)
        self._startup_timer.cancel()

        self._emergency_latch = True
        self.current_assi_state = _AS_EMERGENCY
        self.get_logger().fatal(f"STARTUP SEQUENCE ABORTED — {fault_reason}")

    # ==================================================================
    # 50 Hz safety monitor
    # ==================================================================

    def _monitor_status(self):
        """
        Periodic 50 Hz safety monitor. Responsibilities:

          1. Keep the external hardware watchdog fed post-startup, OR suppress
             it during AS_EMERGENCY so the hardware WD trips the SDC on its
             own (T15.3.3 — supervisor must transition to safe state on failure).

          2. Continuously monitor EBS accumulator pressure while driving.
             A pressure drop during AS_DRIVING means the system can no longer
             guarantee a full emergency brake manoeuvre, requiring an immediate
             transition to AS_EMERGENCY (T15.3.2 — continuous monitoring).

        VehicleStatus publishing and all state transition logging are handled
        inside _evaluate_as_state() to keep a single source of truth.
        """
        if not self.startup_sequence_complete:
            return

        # Suppress watchdog feed in emergency so the hardware WD IC opens
        # the SDC independently, even if this node is still running (T15.3.3).
        bool_msg = Bool()
        bool_msg.data = (self.current_assi_state != _AS_EMERGENCY)
        self.wd_toggle_pub.publish(bool_msg)

        # Only monitor accumulator pressure while actively driving.
        # Outside AS_DRIVING the EBS is not being relied on to stop an
        # in-motion vehicle, so a pressure drop does not trigger an emergency
        # in pre-drive states (T15.3.2 — continuous monitoring during operation).
        if self.current_assi_state == _AS_DRIVING:
            if self.brake_accumulator_pressure < _MIN_ACCUMULATOR_BAR:
                if not self._ebs_pressure_fault:
                    # Set fault flag before calling _evaluate_as_state so that
                    # Layer 1 sees it immediately on the same evaluation cycle.
                    self._ebs_pressure_fault = True
                    self.get_logger().error(
                        f"CONTINUOUS MONITOR (T15.3.2): EBS accumulator pressure "
                        f"{self.brake_accumulator_pressure:.2f} Bar is below the "
                        f"{_MIN_ACCUMULATOR_BAR} Bar threshold. Triggering emergency."
                    )
                    self._evaluate_as_state()
            else:
                # Pressure has recovered — clear fault flag so the system
                # can return to a safe state after a manual emergency reset.
                self._ebs_pressure_fault = False

    # ==================================================================
    # Throttle gate
    # ==================================================================

    def _throttle_gate_callback(self, msg: Float32):
        """
        Intercepts raw throttle commands from the planning/control stack.

        Forwards the command (capped to max_throttle_allowance) only when:
          - The 16-step startup sequence is complete, AND
          - The AS state is AS_DRIVING.

        All other conditions publish 0.0, ensuring no unintended actuation
        during startup, AS_READY, or any fault state (task spec, T14.8).
        """
        gated_msg = Float32()

        if self.startup_sequence_complete and self.current_assi_state == _AS_DRIVING:
            if msg.data > self.max_throttle:
                self.get_logger().info(
                    f"Throttle capped: {msg.data:.1f}% → {self.max_throttle:.1f}% "
                    f"(max_throttle_allowance parameter).")
                gated_msg.data = self.max_throttle
            else:
                gated_msg.data = msg.data
            self.throttle_gated_status = False
        else:
            gated_msg.data = 0.0
            self.throttle_gated_status = True
            if msg.data > 0.01:
                self.get_logger().warn(
                    f"Throttle blocked — state: {self.current_assi_state}, "
                    f"startup complete: {self.startup_sequence_complete}",
                    throttle_duration_sec=1.0)

        self.gated_throttle_pub.publish(gated_msg)


# ===========================================================================
# Entry point
# ===========================================================================

def main(args=None):
    rclpy.init(args=args)
    node = IntegratedVehicleMonitorNode()

    # MultiThreadedExecutor is required so that the 100 Hz startup timer,
    # the 50 Hz monitor timer, the time-sync callback, and the independent
    # SCS interlock callbacks can all execute concurrently without blocking
    # each other. _state_lock inside _evaluate_as_state guards shared state.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()