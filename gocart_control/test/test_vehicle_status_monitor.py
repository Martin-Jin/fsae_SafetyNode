# Language: python | Title: Fully Hardened test_integrated.py

import threading
import time
import pytest

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Float32, UInt8
from fsae_interfaces.msg import (
    HardwareStatesStamped,
    MissionStatesStamped,
    VehicleStatus,
)
from fsae_interfaces.msg import HardwareStates 

# AS State Constants
AS_FINISHED  = VehicleStatus.AS_FINISHED
AS_EMERGENCY = VehicleStatus.AS_EMERGENCY
AS_READY     = VehicleStatus.AS_READY
AS_DRIVING   = VehicleStatus.AS_DRIVING
AS_OFF       = VehicleStatus.AS_OFF


class SafetyTestHarness(Node):
    """
    Test harness providing robust validation patterns for the vehicle monitor.
    """
    def __init__(self):
        super().__init__('safety_test_harness')
        safety_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # Stimulus Drivers
        self.vel_pub = self.create_publisher(AckermannDriveStamped, 'moa/curr_vel', 10)
        self.mission_pub = self.create_publisher(MissionStatesStamped, 'mission_status', 10)
        self.hw_pub = self.create_publisher(HardwareStatesStamped, 'moa/hardware_state', 10)
        self.sdc_pub = self.create_publisher(Bool, 'shutdown_circuit_open', safety_qos)
        self.raw_throttle_pub = self.create_publisher(Float32, 'raw_throttle', 10)
        self.wd_ready_pub = self.create_publisher(Bool, 'hardware/wd_is_ready', 10)
        self.accum_press_pub = self.create_publisher(Float32, 'hardware/ebs_accumulator_pressure', 10)
        self.line_press_pub = self.create_publisher(Float32, 'hardware/brake_line_pressure', 10)
        self.ts_hw_active_pub = self.create_publisher(Bool, 'hardware/ts_active', safety_qos)

        # Monitored Tracking Targets
        self.latest_status = None
        self.latest_gated_throttle = None

        self.create_subscription(VehicleStatus, 'vehicle_status', self._status_cb, safety_qos)
        self.create_subscription(Float32, 'gated_throttle', self._throttle_cb, 10)

    def _status_cb(self, msg: VehicleStatus):
        self.latest_status = msg

    def _throttle_cb(self, msg: Float32):
        self.latest_gated_throttle = msg.data

    def wait_for_predicate(self, predicate, timeout_s: float = 1.5) -> bool:
        """Blocks execution cleanly without race conditions until condition returns True."""
        start = time.time()
        while not predicate():
            if (time.time() - start) > timeout_s:
                return False
            time.sleep(0.005)
        return True
        
    def wait_for_discovery(self):
        """Blocks until ROS 2 DDS discovery completes to prevent initial message drops."""
        pubs = [self.sdc_pub, self.raw_throttle_pub, self.accum_press_pub]
        for pub in pubs:
            start = time.time()
            while pub.get_subscription_count() == 0:
                if (time.time() - start) > 1.0:
                    break
                time.sleep(0.01)


@pytest.fixture(scope="module")
def rclpy_setup():
    rclpy.init()
    yield
    rclpy.shutdown()


class TestLifecycleManager:
    """
    Context manager protecting multi-threaded test isolation.
    Ensures background tasks completely terminate before executing subsequent checks.
    """
    def __init__(self, node, harness):
        self.node = node
        self.harness = harness
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.harness)
        self.spin_thread = None

    def __enter__(self):
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        return self.harness, self.node

    def __exit__(self, exc_type, exc_val, exc_tb):
        for tmr in self.node.timers:
            tmr.cancel()
            
        self.executor.shutdown()
        self.spin_thread.join(timeout=1.0)
        self.node.destroy_node()
        self.harness.destroy_node()


# ===================================================================
# PHASE 1: 16-Step Startup Sequence Tests
# ===================================================================

def test_startup_sequence_nominal_progression(rclpy_setup):
    from gocart_control.integrated_status import IntegratedVehicleMonitorNode
    node = IntegratedVehicleMonitorNode()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        assert h.wait_for_predicate(lambda: n.startup_step == 2)
        h.wd_ready_pub.publish(Bool(data=True))
        assert h.wait_for_predicate(lambda: n.startup_step == 3)
        
        h.wd_ready_pub.publish(Bool(data=False))
        assert h.wait_for_predicate(lambda: n.startup_step == 5)
        
        h.wd_ready_pub.publish(Bool(data=True))
        assert h.wait_for_predicate(lambda: n.startup_step == 6)
        
        h.accum_press_pub.publish(Float32(data=6.5))
        assert h.wait_for_predicate(lambda: n.startup_step == 7)
        
        h.line_press_pub.publish(Float32(data=4.0))
        assert h.wait_for_predicate(lambda: n.startup_step == 8)
        assert h.wait_for_predicate(lambda: n.startup_step == 9)
        
        h.ts_hw_active_pub.publish(Bool(data=True))
        assert h.wait_for_predicate(lambda: n.startup_step == 10)
        assert h.wait_for_predicate(lambda: n.startup_step == 12)
        assert h.wait_for_predicate(lambda: n.startup_step == 13)
        assert h.wait_for_predicate(lambda: n.startup_step == 15)
        assert h.wait_for_predicate(lambda: n.startup_sequence_complete is True)
        assert n.current_assi_state == AS_OFF


def test_startup_sequence_watchdog_fail_drop_panics(rclpy_setup):
    from gocart_control.integrated_status import IntegratedVehicleMonitorNode
    node = IntegratedVehicleMonitorNode()
    harness = SafetyTestHarness()
    
    with TestLifecycleManager(node, harness) as (h, n):
        assert h.wait_for_predicate(lambda: n.startup_step == 2)
        h.wd_ready_pub.publish(Bool(data=True))
        assert h.wait_for_predicate(lambda: n.startup_step == 3)
        
        h.wd_ready_pub.publish(Bool(data=True))
        assert h.wait_for_predicate(lambda: n.current_assi_state == AS_EMERGENCY)


# ===================================================================
# PHASE 2: Main State Machine Operations (Bypassing Startup Sequence)
# ===================================================================

def create_operational_node():
    from gocart_control.integrated_status import IntegratedVehicleMonitorNode
    node = IntegratedVehicleMonitorNode()
    node._startup_timer.cancel()
    node.startup_sequence_complete = True
    node.current_assi_state = AS_OFF
    return node


def test_layer_1_sdc_override_forces_emergency(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        h.wait_for_discovery()
        n.brake_accumulator_pressure = 6.0
        h.sdc_pub.publish(Bool(data=True))
        
        assert h.wait_for_predicate(lambda: h.latest_status is not None)
        assert h.latest_status.assi_state == AS_EMERGENCY


def test_5_second_blocking_safety_delay_and_driving_transition(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()
    node.AS_READY_SAFETY_DELAY_S = 0.20  # Fast testing delay window

    with TestLifecycleManager(node, harness) as (h, n):
        # Directly bypass ApproximateTimeSynchronizer to unit test the raw state logic
        n.brake_accumulator_pressure = 6.0
        n.asms_active = True
        n.mission_selected = True
        n.hw_states['master_switch_on'] = True
        n.hw_states['asb_ready'] = True
        n.hw_states['ts_active'] = True
        
        # Trigger AS_READY parameters
        n.hw_states['in_gear'] = False
        n.hw_states['brakes_engaged'] = True
        n._evaluate_as_state()
        
        assert h.wait_for_predicate(lambda: h.latest_status is not None)
        assert h.latest_status.assi_state == AS_READY
        
        # Shift into gear (starts the delay constraint)
        n.hw_states['in_gear'] = True
        n.hw_states['brakes_engaged'] = False
        n._evaluate_as_state()
        
        # Verify blocked transition
        assert h.latest_status.assi_state == AS_READY
        
        # Wait for safety delay to clear
        time.sleep(0.25)
        n._evaluate_as_state()
        
        assert h.wait_for_predicate(lambda: h.latest_status.assi_state == AS_DRIVING)


def test_throttle_gating_blocks_before_driving(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        h.wait_for_discovery()
        n.brake_accumulator_pressure = 6.0
        
        # Establish baseline VehicleStatus payload to avoid NoneType errors
        n._evaluate_as_state()
        assert h.wait_for_predicate(lambda: h.latest_status is not None)
        
        h.raw_throttle_pub.publish(Float32(data=50.0))
        
        assert h.wait_for_predicate(lambda: h.latest_gated_throttle is not None)
        assert h.latest_gated_throttle == 0.0
        assert h.latest_status.throttle_gated is True


def test_throttle_gating_allows_during_driving(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        h.wait_for_discovery()
        n.brake_accumulator_pressure = 6.0
        
        with n._state_lock:
            n.current_assi_state = AS_DRIVING
            
        h.raw_throttle_pub.publish(Float32(data=120.0))
        assert h.wait_for_predicate(lambda: h.latest_gated_throttle is not None)
        assert h.latest_gated_throttle == 100.0


def test_continuous_pressure_monitor_trips_emergency(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        h.wait_for_discovery()
        n.brake_accumulator_pressure = 6.0
        
        with n._state_lock:
            n.current_assi_state = AS_DRIVING

        h.accum_press_pub.publish(Float32(data=4.2))
        assert h.wait_for_predicate(lambda: n.current_assi_state == AS_EMERGENCY)


def test_clean_mission_finish_transition(rclpy_setup):
    node = create_operational_node()
    harness = SafetyTestHarness()

    with TestLifecycleManager(node, harness) as (h, n):
        n.brake_accumulator_pressure = 6.0
        
        # Setup terminal condition logic
        n.mission_finished = True
        n.car_stopped = True
        n.hw_states['ebs_active'] = True
        
        n._evaluate_as_state()
        
        assert h.wait_for_predicate(lambda: h.latest_status is not None)
        assert h.latest_status.assi_state == AS_FINISHED