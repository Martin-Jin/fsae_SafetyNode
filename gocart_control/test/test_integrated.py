# Language: Python | Title: test_integrated.py

import threading
import time
import pytest

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Float32
from fsae_interfaces.msg import (
    HardwareStatesStamped,
    MissionStatesStamped,
    VehicleStatus,
)
from fsae_interfaces.msg import HardwareStates

# AS State Constants — mirrors VehicleStatus message constants.
AS_FINISHED  = VehicleStatus.AS_FINISHED
AS_EMERGENCY = VehicleStatus.AS_EMERGENCY
AS_READY     = VehicleStatus.AS_READY
AS_DRIVING   = VehicleStatus.AS_DRIVING
AS_OFF       = VehicleStatus.AS_OFF


class SafetyTestHarness(Node):
    """
    A ROS 2 node that acts as both a stimulus injector and a response collector
    during tests. It publishes fake sensor/hardware inputs to the node under test,
    and subscribes to the node's output topics so tests can inspect the results.
    """
    def __init__(self):
        super().__init__('safety_test_harness')
        safety_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # --- Stimulus publishers (inputs to the node under test) ---
        self.vel_pub          = self.create_publisher(AckermannDriveStamped, 'moa/curr_vel', 10)
        self.mission_pub      = self.create_publisher(MissionStatesStamped,  'mission_status', 10)
        self.hw_pub           = self.create_publisher(HardwareStatesStamped, 'moa/hardware_state', 10)
        self.sdc_pub          = self.create_publisher(Bool,    'shutdown_circuit_open',              safety_qos)
        self.res_pub          = self.create_publisher(Bool,    'res_estop_triggered',                 safety_qos)
        self.asms_pub         = self.create_publisher(Bool,    'asms_active',                         safety_qos)
        self.raw_throttle_pub = self.create_publisher(Float32, 'raw_throttle',                        10)
        self.accum_press_pub  = self.create_publisher(Float32, 'hardware/ebs_accumulator_pressure',   10)
        self.line_press_pub   = self.create_publisher(Float32, 'hardware/brake_line_pressure',         10)
        self.wd_ready_pub     = self.create_publisher(Bool,    'hardware/wd_is_ready',                 10)

        # --- Response collectors (outputs from the node under test) ---
        self.latest_status         = None
        self.latest_gated_throttle = None

        self.create_subscription(VehicleStatus, 'vehicle_status',  self._status_cb,   safety_qos)
        self.create_subscription(Float32,        'gated_throttle',  self._throttle_cb, 10)

    def _status_cb(self, msg: VehicleStatus):
        self.latest_status = msg

    def _throttle_cb(self, msg: Float32):
        self.latest_gated_throttle = msg.data

    def send_sync_snapshot(self, speed=0.0, accel=0.0, mission_sel=False,
                           mission_fin=False, hw_dict=None):
        """
        Publishes a time-matched triple of velocity, mission, and hardware messages.
        The IntegratedVehicleMonitorNode uses an ApproximateTimeSynchronizer that
        requires all three to arrive with close timestamps before it fires its
        state-machine callback — this helper ensures they do.
        """
        now = self.get_clock().now().to_msg()

        vel_msg = AckermannDriveStamped()
        vel_msg.header.stamp = now
        vel_msg.drive.speed = speed
        vel_msg.drive.acceleration = accel
        self.vel_pub.publish(vel_msg)

        m_msg = MissionStatesStamped()
        m_msg.header.stamp = now
        m_msg.mission_states.mission_selected = mission_sel
        m_msg.mission_states.mission_finished = mission_fin
        self.mission_pub.publish(m_msg)

        hw_msg = HardwareStatesStamped()
        hw_msg.header.stamp = now
        h_states = HardwareStates()
        if hw_dict:
            for k, v in hw_dict.items():
                setattr(h_states, k, v)
        hw_msg.hardware_states = h_states
        self.hw_pub.publish(hw_msg)

    def wait_for_status(self, timeout_s: float = 1.0) -> bool:
        """Blocks until a VehicleStatus message has been received, or times out."""
        start = time.time()
        while self.latest_status is None:
            if (time.time() - start) > timeout_s:
                return False
            time.sleep(0.01)
        return True

    def wait_for_throttle(self, timeout_s: float = 1.0) -> bool:
        """Blocks until a gated throttle message has been received, or times out."""
        start = time.time()
        while self.latest_gated_throttle is None:
            if (time.time() - start) > timeout_s:
                return False
            time.sleep(0.01)
        return True

    def wait_for_predicate(self, predicate, timeout_s: float = 1.5) -> bool:
        """
        Polls a boolean predicate (a zero-argument callable returning True/False)
        until it returns True or the timeout expires. Used by startup tests to
        observe node-internal state transitions (e.g. startup_step advancing)
        without busy-waiting on a fixed sleep duration.
        """
        start = time.time()
        while not predicate():
            if (time.time() - start) > timeout_s:
                return False
            time.sleep(0.005)
        return True


@pytest.fixture(scope="module")
def rclpy_setup():
    """
    Module-scoped fixture that initialises and shuts down the rclpy client library
    once for the entire test module, rather than per test.
    """
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def startup_env(rclpy_setup):
    """
    Per-test fixture for startup sequence tests. Creates a fresh
    IntegratedVehicleMonitorNode with its startup timer running normally
    (not bypassed), so tests can drive hardware feedback signals through
    each of the 16 steps and observe the node's internal state advancing.
    """
    from gocart_control.integrated_status import IntegratedVehicleMonitorNode

    node    = IntegratedVehicleMonitorNode()
    harness = SafetyTestHarness()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(harness)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    yield harness, node

    executor.shutdown()
    spin_thread.join(timeout=1.0)
    node.destroy_node()
    harness.destroy_node()


@pytest.fixture
def test_env(rclpy_setup):
    """
    Per-test fixture for state machine and throttle gate tests. Creates a fresh
    IntegratedVehicleMonitorNode with the 16-step startup sequence bypassed so
    tests focus exclusively on AS state transitions and throttle gating logic.
    """
    from gocart_control.integrated_status import IntegratedVehicleMonitorNode

    node    = IntegratedVehicleMonitorNode()
    harness = SafetyTestHarness()

    # Reduce the AS_READY safety delay so tests don't have to wait 5 seconds.
    node.AS_READY_SAFETY_DELAY_S = 0.1

    # Skip the 16-step startup sequence — cancel its timer and mark it complete.
    node._startup_timer.cancel()
    node.startup_sequence_complete = True

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(harness)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    yield harness, node

    executor.shutdown()
    spin_thread.join(timeout=1.0)
    node.destroy_node()
    harness.destroy_node()


# ===========================================================================
# Phase 1: 16-Step Startup Sequence Tests
# ===========================================================================

def test_startup_sequence_nominal_progression(startup_env):
    """
    Drives the harness through all 16 startup steps by publishing the expected
    hardware feedback signal at each step, then verifying the node advances to
    the next step. Confirms the sequence completes with the system in AS_OFF
    (ready for normal operation, not in any fault state).
    """
    harness, node = startup_env

    # Step 1 → 2: Node starts toggle immediately; wait for it to reach Step 2.
    assert harness.wait_for_predicate(lambda: node.startup_step == 2)

    # Step 2 → 3: Acknowledge the watchdog by signalling WD_is_ready HIGH.
    harness.wd_ready_pub.publish(Bool(data=True))
    assert harness.wait_for_predicate(lambda: node.startup_step == 3)

    # Step 3 → 5: Drop WD_is_ready LOW to confirm the fail-safe drop path works.
    # (Step 4 is consolidated into Step 3's evaluation in the node.)
    harness.wd_ready_pub.publish(Bool(data=False))
    assert harness.wait_for_predicate(lambda: node.startup_step == 5)

    # Step 5 → 6: Re-engage watchdog by signalling HIGH again.
    harness.wd_ready_pub.publish(Bool(data=True))
    assert harness.wait_for_predicate(lambda: node.startup_step == 6)

    # Step 6 → 7: Report sufficient EBS accumulator pressure (>= 5.0 Bar).
    harness.accum_press_pub.publish(Float32(data=6.5))
    assert harness.wait_for_predicate(lambda: node.startup_step == 7)

    # Step 7 → 8: Report sufficient static brake line pressure (>= 3.0 Bar).
    harness.line_press_pub.publish(Float32(data=4.0))
    assert harness.wait_for_predicate(lambda: node.startup_step == 8)

    # Step 8 → 9: Node asserts AS_close_SDC automatically; wait for Step 9.
    assert harness.wait_for_predicate(lambda: node.startup_step == 9)

    # Step 9 → 10: Simulate the ASR pressing the external TS activation button.
    # ts_active now arrives via the hardware state sync message rather than a
    # dedicated topic, so send_sync_snapshot is used to deliver the signal.
    harness.send_sync_snapshot(hw_dict={'ts_active': True})
    assert harness.wait_for_predicate(lambda: node.startup_step == 10)

    # Steps 10 → 12: Node isolates Path 1 then verifies pressure via Path 2.
    # Line pressure remains published from Step 7, so the hold test passes immediately.
    assert harness.wait_for_predicate(lambda: node.startup_step == 12)

    # Steps 12 → 13: Node re-engages Path 1 then isolates Path 2.
    assert harness.wait_for_predicate(lambda: node.startup_step == 13)

    # Steps 13 → 15: Node verifies pressure via Path 1, then re-engages Path 2.
    assert harness.wait_for_predicate(lambda: node.startup_step == 15)

    # Step 16: All checks passed — sequence completes, system enters normal operation.
    assert harness.wait_for_predicate(lambda: node.startup_sequence_complete is True)
    assert node.current_assi_state == AS_OFF


def test_startup_sequence_watchdog_fail_drop_panics(startup_env):
    """
    If the watchdog does not drop LOW within the 100 ms window after toggling
    is suppressed (Step 3), the node must abort the sequence and latch into
    AS_EMERGENCY. This proves the fail-safe supervisor path is enforced.
    """
    harness, node = startup_env

    # Advance to Step 2 and acknowledge the watchdog to reach Step 3.
    assert harness.wait_for_predicate(lambda: node.startup_step == 2)
    harness.wd_ready_pub.publish(Bool(data=True))
    assert harness.wait_for_predicate(lambda: node.startup_step == 3)

    # Keep WD_is_ready HIGH — the watchdog never drops, exceeding the 100 ms deadline.
    harness.wd_ready_pub.publish(Bool(data=True))
    assert harness.wait_for_predicate(lambda: node.current_assi_state == AS_EMERGENCY)


# ===========================================================================
# Phase 2: AS State Machine and Throttle Gate Tests
# ===========================================================================

def test_layer_1_sdc_override_forces_emergency(test_env):
    """
    An open Shutdown Circuit (SDC) is a Layer 1 hard override that must
    immediately force the system into AS_EMERGENCY regardless of any other state.
    """
    harness, node = test_env

    # Set accumulator pressure directly to prevent the continuous pressure monitor
    # racing to trigger its own emergency before the SDC callback fires.
    node.brake_accumulator_pressure = 6.0

    harness.sdc_pub.publish(Bool(data=True))

    assert harness.wait_for_status(), "Timed out waiting for VehicleStatus."
    assert harness.latest_status.assi_state == AS_EMERGENCY
    assert harness.latest_status.shutdown_circuit_open is True


def test_layer_3_normal_driving_transition(test_env):
    """
    With all Layer 3 preconditions met and the 5-second AS_READY safety delay
    elapsed, the system must transition from AS_READY through to AS_DRIVING.
    """
    harness, node = test_env

    # Set asms_active directly rather than via topic publish to avoid a DDS
    # discovery race where the message arrives after the first sync callback fires.
    node.brake_accumulator_pressure = 6.0
    node.asms_active = True

    # First sync snapshot: in_gear=True starts the AS_READY safety delay clock.
    harness.send_sync_snapshot(
        mission_sel=True,
        hw_dict={
            'master_switch_on': True, 'asb_ready': True,
            'ts_active': True, 'in_gear': True, 'brakes_engaged': False,
        }
    )

    assert harness.wait_for_status(), "Timed out waiting for VehicleStatus."
    assert harness.latest_status.assi_state == AS_READY

    # Wait for the patched 0.1 s safety delay to expire, then re-send to trigger
    # the AS_READY → AS_DRIVING transition.
    time.sleep(0.2)

    harness.send_sync_snapshot(
        mission_sel=True,
        hw_dict={
            'master_switch_on': True, 'asb_ready': True,
            'ts_active': True, 'in_gear': True, 'brakes_engaged': False,
        }
    )

    time.sleep(0.05)
    assert harness.latest_status.assi_state == AS_DRIVING


def test_throttle_gating_blocks_before_driving(test_env):
    """
    Throttle commands arriving while the system is not in AS_DRIVING must be
    zeroed out by the gate, and the VehicleStatus throttle_gated flag must be True.
    """
    harness, node = test_env

    # Force an initial state evaluation so VehicleStatus is published before
    # the throttle arrives. Without this, latest_status remains None and the
    # throttle_gated assertion raises AttributeError.
    node._evaluate_as_state()
    assert harness.wait_for_status(), "Timed out waiting for initial VehicleStatus."

    harness.latest_gated_throttle = None  # Reset so wait_for_throttle blocks correctly.
    harness.raw_throttle_pub.publish(Float32(data=50.0))

    assert harness.wait_for_throttle(), "Timed out waiting for gated throttle."
    assert harness.latest_gated_throttle == 0.0
    assert harness.latest_status.throttle_gated is True


def test_throttle_gating_allows_during_driving(test_env):
    """
    In AS_DRIVING, throttle commands must pass through the gate (capped to
    max_throttle_allowance, which defaults to 100%).
    """
    harness, node = test_env

    with node._state_lock:
        node.current_assi_state = AS_DRIVING

    harness.latest_gated_throttle = None
    harness.raw_throttle_pub.publish(Float32(data=150.0))

    assert harness.wait_for_throttle(), "Timed out waiting for gated throttle."
    assert harness.latest_gated_throttle == 100.0


def test_continuous_pressure_monitor_trips_emergency(test_env):
    """
    While in AS_DRIVING, a drop in EBS accumulator pressure below the minimum
    threshold must trigger an immediate AS_EMERGENCY (T15.3.2 continuous monitoring).
    """
    harness, node = test_env

    with node._state_lock:
        node.current_assi_state = AS_DRIVING

    harness.accum_press_pub.publish(Float32(data=4.0))

    time.sleep(0.1)
    assert node.current_assi_state == AS_EMERGENCY


def test_clean_mission_finish(test_env):
    """
    When the EBS is active, the mission is finished, and the car is stopped,
    the system must transition to AS_FINISHED rather than AS_EMERGENCY.
    """
    harness, node = test_env

    harness.send_sync_snapshot(
        speed=0.0, accel=0.0, mission_sel=True, mission_fin=True,
        hw_dict={
            'ebs_active': True, 'master_switch_on': True,
            'asb_ready': True, 'ts_active': True,
        }
    )

    assert harness.wait_for_status(), "Timed out waiting for VehicleStatus."
    assert harness.latest_status.assi_state == AS_FINISHED  