"""Detect ArUco markers on pallets/cartons from the front RGB camera for visual docking."""
import json
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

MARKER_SIZE_M = 0.12  # 150/200 of 0.16m plate


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('stacker_aruco_detector')
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None
        self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
        self.params = cv2.aruco.DetectorParameters_create()

        self.pub_targets = self.create_publisher(String, '/stacker/aruco_targets', 10)
        self.pub_debug = self.create_publisher(Image, '/stacker/aruco_debug/image', qos_profile_sensor_data)

        self.create_subscription(CameraInfo, '/stacker/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/stacker/camera/image', self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d if msg.d else [0.0] * 5, dtype=np.float64)

    def on_image(self, msg):
        if self.camera_matrix is None:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.params)

        detections = {}
        if ids is not None and len(ids) > 0:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, MARKER_SIZE_M, self.camera_matrix, self.dist_coeffs
            )
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for idx, marker_id in enumerate(ids.flatten()):
                tvec = tvecs[idx][0]
                # In camera_optical_frame: +X is right, +Y is down, +Z is forward.
                # Positive lateral_m means marker is to the LEFT of robot centerline.
                detections[str(int(marker_id))] = {
                    'dist_m': round(float(tvec[2]), 4),
                    'lateral_m': round(float(-tvec[0]), 4),
                    'stamp': round(time.monotonic(), 3),
                }
                cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvecs[idx], tvecs[idx], 0.08)

        self.pub_targets.publish(String(data=json.dumps(detections)))
        debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        debug_msg.header = msg.header
        self.pub_debug.publish(debug_msg)


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
