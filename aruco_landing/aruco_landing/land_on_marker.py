#!/usr/bin/env python3
"""Take off, fly to the search position, wait for the marker and land on it."""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


class LandOnMarker(Node):
    def __init__(self):
        super().__init__('land_on_marker')
        self.east = self.number('east', 2.0)
        self.north = self.number('north', 1.0)
        self.altitude = self.number('altitude', 5.0)
        self.heading = self.number('heading', 0.0)  # 0 north, 90 east
        self.search_time = self.number('search_time', 15.0)

        self.state = State()
        self.pose = None
        self.stop = False
        self.may_be_armed = False
        self.seen = []  # times of the latest marker detections
        signal.signal(signal.SIGINT, self.on_ctrl_c)

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self.on_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/marker/pose', self.on_marker, 10)
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.rate_client = self.create_client(StreamRate, '/mavros/set_stream_rate')

    def number(self, name, default):
        """Read a parameter. Accepts 5 as well as 5.0."""
        any_type = ParameterDescriptor(dynamic_typing=True)
        return float(self.declare_parameter(name, default, any_type).value)

    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        self.pose = msg.pose

    def on_marker(self, msg):
        now = time.time()
        self.seen = [t for t in self.seen if now - t < 1.0] + [now]

    def on_ctrl_c(self, signum, frame):
        self.stop = True

    def spin(self):
        """Receive data for a moment, then check for Ctrl+C."""
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.stop:
            self.stop = False
            raise RuntimeError('Ctrl+C')

    def wait_until(self, condition, timeout, what):
        end = time.time() + timeout
        while not condition():
            if time.time() > end:
                raise RuntimeError(f'Timeout: {what}')
            self.spin()

    def hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.spin()

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'{client.srv_name} not available. Is MAVROS running?')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None:
            raise RuntimeError(f'No answer from {client.srv_name}')
        return future.result()

    def set_mode(self, mode):
        self.call(self.mode_client, SetMode.Request(custom_mode=mode))
        self.wait_until(lambda: self.state.mode == mode, 5, f'mode {mode}')
        self.get_logger().info(f'Mode {mode}')

    def arm(self, timeout=90):
        """Try until ArduPilot accepts. It refuses while GPS is not ready."""
        end = time.time() + timeout
        self.get_logger().info('Waiting for ArduPilot to be ready, about 45 seconds')
        while True:
            # /mavros/state is up to a second old and an answer can get lost. So count
            # the drone as armed from the request until ArduPilot refuses.
            self.may_be_armed = True
            if self.call(self.arm_client, CommandBool.Request(value=True)).success:
                break
            self.may_be_armed = False
            if time.time() > end:
                raise RuntimeError('Arming refused. Check the ArduPilot messages')
            self.hold(2)
        self.get_logger().info('Armed')

    def takeoff(self):
        self.get_logger().info(f'Taking off to {self.altitude} m')
        request = CommandTOL.Request(altitude=float(self.altitude))
        if not self.call(self.takeoff_client, request).success:
            raise RuntimeError('Takeoff refused')
        self.wait_until(
            lambda: self.pose.position.z > self.altitude - 0.3, 30, 'takeoff')

    def goto_search_position(self):
        self.get_logger().info(f'Going to East={self.east} North={self.north}')
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'map'
        target.pose.position.x = float(self.east)
        target.pose.position.y = float(self.north)
        target.pose.position.z = float(self.altitude)
        yaw = math.radians(90 - self.heading)
        target.pose.orientation.z = math.sin(yaw / 2)
        target.pose.orientation.w = math.cos(yaw / 2)
        self.setpoint_pub.publish(target)

        def arrived():
            p, q = self.pose.position, self.pose.orientation
            distance = math.dist((p.x, p.y, p.z), (self.east, self.north, self.altitude))
            turn = abs(q.z * target.pose.orientation.w - q.w * target.pose.orientation.z)
            return distance < 0.3 and turn < 0.05

        self.wait_until(arrived, 60, 'search position')

    def marker_visible(self):
        """True after at least 5 detections in the last second."""
        now = time.time()
        return sum(now - t < 1.0 for t in self.seen) >= 5

    def land(self):
        self.set_mode('LAND')
        self.wait_until(lambda: not self.state.armed, 120, 'landing')
        self.may_be_armed = False
        self.get_logger().info('Landed and disarmed')

    def land_after_error(self):
        """Something went wrong: keep asking for LAND until the drone is down."""
        for _ in range(5):
            try:
                self.land()
                return
            except RuntimeError as error:
                self.get_logger().error(f'LAND failed: {error}. Trying again')
        self.get_logger().fatal('Could not land. Take over with MAVProxy: mode LAND')

    def fly(self):
        self.wait_until(lambda: self.state.connected, 30, 'MAVROS connection')
        self.call(self.rate_client, StreamRate.Request(message_rate=10, on_off=True))
        self.wait_until(lambda: self.pose is not None, 60, 'position data')
        self.set_mode('GUIDED')
        self.arm()
        self.takeoff()
        self.goto_search_position()
        self.hold(2)
        end = time.time() + self.search_time
        while not self.marker_visible() and time.time() < end:
            self.spin()
        if self.marker_visible():
            self.get_logger().info('Marker visible, landing on it')
        else:
            self.get_logger().warning('Marker NOT found. Normal landing here')
        self.land()


def main():
    # Keep ROS2 running after Ctrl+C, so the node can still send the LAND command
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LandOnMarker()
    try:
        node.fly()
    except RuntimeError as error:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C must not stop LAND
        node.stop = False
        node.get_logger().error(f'Stopped: {error}')
        if node.may_be_armed or node.state.armed:
            node.land_after_error()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
