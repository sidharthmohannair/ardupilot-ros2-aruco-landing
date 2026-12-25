#!/usr/bin/env python3
"""Find the ArUco marker in the camera image and send its position to ArduPilot."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import LandingTarget
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

BODY_FRD = 12  # the only frame ArduPilot accepts for a marker position


class MarkerDetector(Node):
    def __init__(self):
        super().__init__('marker_detector')
        self.marker_id = self.declare_parameter('marker_id', 0).value
        size = self.declare_parameter('marker_size', 0.5).value  # black square, metres
        h = size / 2
        self.corners_3d = np.array(
            [[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV 4.7 and newer
            options = cv2.aruco.DetectorParameters()
            options.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            detector = cv2.aruco.ArucoDetector(self.dictionary, options)
            self.detect = detector.detectMarkers
        else:
            options = cv2.aruco.DetectorParameters_create()
            options.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detect = lambda image: cv2.aruco.detectMarkers(
                image, self.dictionary, parameters=options)

        self.bridge = CvBridge()
        self.camera = None
        self.visible = False
        self.target_pub = self.create_publisher(
            LandingTarget, '/mavros/landing_target/raw', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/marker/pose', 10)
        self.image_pub = self.create_publisher(Image, '/marker/image', 1)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 1)
        self.create_subscription(Image, '/camera/image', self.on_image, 1)

    def on_info(self, msg):
        self.camera = np.array(msg.k).reshape(3, 3), np.array(msg.d)

    def on_image(self, msg):
        if self.camera is None:
            return
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        corners, ids, _ = self.detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        found = [] if ids is None else [
            c for c, i in zip(corners, ids.flatten()) if i == self.marker_id]
        if bool(found) != self.visible:
            self.visible = bool(found)
            self.get_logger().info('Marker found' if found else 'Marker not visible')
        if found:
            ok, _, position = cv2.solvePnP(
                self.corners_3d, found[0], *self.camera, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                self.send(position.flatten(), msg.header.stamp)
        if self.image_pub.get_subscription_count():
            if found:
                cv2.aruco.drawDetectedMarkers(image, found)
            out = self.bridge.cv2_to_imgmsg(image, 'bgr8')
            out.header = msg.header
            self.image_pub.publish(out)

    def send(self, position, stamp):
        right, down_image, depth = (float(v) for v in position)
        # ROS body frame: x forward, y left, z up. The image top is the drone's front.
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'camera_link'
        pose.pose.position.x = -down_image
        pose.pose.position.y = -right
        pose.pose.position.z = -depth
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)

        target = LandingTarget()  # MAVROS turns ROS axes into ArduPilot axes
        target.header.stamp = self.get_clock().now().to_msg()
        target.frame = BODY_FRD
        target.type = LandingTarget.VISION_FIDUCIAL
        target.distance = float(np.linalg.norm(position))
        target.pose = pose.pose
        self.target_pub.publish(target)


def main():
    rclpy.init()
    node = MarkerDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
