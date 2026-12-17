import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import Twist
from semantic_nav_interfaces.msg import SemanticDetections, SemanticObject
from std_msgs.msg import Bool


@pytest.mark.launch_test
def generate_test_description():
    supervisor_node = launch_ros.actions.Node(
        package='semantic_nav_control',
        executable='semantic_safety_supervisor',
        name='semantic_safety_supervisor',
        output='screen',
    )

    return (
        launch.LaunchDescription([
            supervisor_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'supervisor_node': supervisor_node},
    )


class TestSemanticSafetyIntegration(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('vv_integration_client')
        self.estop_states = []
        self.cmd_vels = []

        self.det_pub = self.node.create_publisher(
            SemanticDetections, '/semantic_detections', 10
        )
        self.nav_pub = self.node.create_publisher(
            Twist, '/cmd_vel_nav', 10
        )
        self.estop_sub = self.node.create_subscription(
            Bool, '/emergency_stop_active',
            lambda msg: self.estop_states.append(msg.data), 10
        )
        self.cmd_sub = self.node.create_subscription(
            Twist, '/cmd_vel',
            lambda msg: self.cmd_vels.append(msg), 10
        )

    def tearDown(self):
        self.node.destroy_node()

    def test_human_proximity_triggers_emergency_stop(self):
        # Allow DDS discovery
        end_time = time.time() + 1.5
        while time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        # Inject a person inside the 0.50m emergency threshold
        det_msg = SemanticDetections()
        obj = SemanticObject()
        obj.class_name = 'person'
        obj.confidence = 0.95
        obj.distance_m = 0.35
        det_msg.detections.append(obj)

        nav_cmd = Twist()
        nav_cmd.linear.x = 0.40

        for _ in range(5):
            self.det_pub.publish(det_msg)
            self.nav_pub.publish(nav_cmd)
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertTrue(len(self.estop_states) > 0, 'No E-Stop status received')
        self.assertTrue(self.estop_states[-1], 'E-Stop must activate when person < 0.50m')
        self.assertTrue(len(self.cmd_vels) > 0, 'No gated /cmd_vel received')
        self.assertAlmostEqual(self.cmd_vels[-1].linear.x, 0.0, places=3)
