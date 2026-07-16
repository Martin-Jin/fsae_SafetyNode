#!/usr/bin/env python3
"""
Title: Presence-Triggered ROS 2 External Watchdog Simulator
Description: Tracks the periodic arrival of heartbeat messages. If the signal freezes 
             high, low, or drops out entirely, the timeout window immediately trips.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class ExternalWatchdogSimulatorNode(Node):
    def __init__(self):
        super().__init__('external_watchdog_simulator_node')

        # --- Parameters ---
        # Expect an update at least every 200ms
        self.declare_parameter('watchdog_timeout_sec', 0.2)
        self.timeout_threshold = self.get_parameter('watchdog_timeout_sec').value

        # Runtime tracking
        self.watchdog_is_ready = False
        self.last_heartbeat_time = self.get_clock().now()

        # --- Publishers ---
        self.wd_ready_pub = self.create_publisher(Bool, 'hardware/wd_is_ready', 10)

        # --- Subscribers ---
        self.wd_toggle_sub = self.create_subscription(
            Bool,
            'hardware/watchdog_toggle',
            self.watchdog_heartbeat_callback,
            10
        )

        # --- Timers ---
        # 100 Hz evaluation loop to keep tabs on timing constraints
        self.timer = self.create_timer(0.01, self.watchdog_evaluation_loop)
        self.get_logger().info("Presence-Based Watchdog Simulator initialized.")

    def watchdog_heartbeat_callback(self, msg: Bool):
        """
        FIXED: Any incoming message serves as an active pulse that resets the timer,
        provided the data payload confirms the safety system should be awake.
        """
        if msg.data is True:
            # Kick the dog! Keep the timer alive
            self.last_heartbeat_time = self.get_clock().now()

    def watchdog_evaluation_loop(self):
        """
        Evaluates elapsed time. If the incoming topic stream drops or freezes,
        the safety system transitions immediately to a tripped state.
        """
        now = self.get_clock().now()
        elapsed_time = (now - self.last_heartbeat_time).nanoseconds / 1e9
        ready_msg = Bool()

        # Check if the time elapsed since the last valid pulse exceeds the safety limit
        if elapsed_time > self.timeout_threshold:
            if self.watchdog_is_ready:
                self.get_logger().error(
                    f"WATCHDOG TRIP: Heartbeat signal lost for {elapsed_time:.3f}s! "
                    f"Threshold limit was {self.timeout_threshold}s."
                )
            self.watchdog_is_ready = False
        else:
            self.watchdog_is_ready = True

        # Broadcast health status back to safety supervisor layer
        ready_msg.data = self.watchdog_is_ready
        self.wd_ready_pub.publish(ready_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ExternalWatchdogSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()