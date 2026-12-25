#!/usr/bin/env python3
"""YOLO detections -> /airboat/detections, /airboat/obstacles, /airboat/target_bearing.

Stock COCO weights know only person/boat; the seven project classes need
training on dataset_maritime_yolo26.yaml.
"""

import math

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Float32, Float32MultiArray
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from airboat_perception.ranging import fuse_lidar, locate


class Detector(Node):
    def __init__(self):
        super().__init__("airboat_detector")
        from ultralytics import YOLO
        model = self.declare_parameter("model", "yolo26n.pt").value
        fallback = self.declare_parameter("fallback_model", "yolo11n.pt").value
        self.conf = self.declare_parameter("confidence", 0.35).value
        self.imgsz = self.declare_parameter("imgsz", 416).value
        self.lidar = self.declare_parameter("range_mode", "monocular").value == "lidar_fusion"
        self.targets = set(self.declare_parameter("target_classes", ["Person", "person"]).value)
        try:
            self.model = YOLO(model)
        except Exception as error:  # unsupported ops or missing weights
            self.get_logger().warning(f"{model} failed ({error}); using {fallback}")
            self.model = YOLO(fallback)
        self.bridge, self.roll, self.pitch, self.scan = CvBridge(), 0.0, 0.0, None
        self.detections = self.create_publisher(Detection2DArray, "/airboat/detections", 10)
        self.obstacles = self.create_publisher(Float32MultiArray, "/airboat/obstacles", 10)
        self.target = self.create_publisher(Float32, "/airboat/target_bearing", 10)
        self.create_subscription(Image, "/airboat/camera/image_raw", self.on_image, qos_profile_sensor_data)
        attitude = self.declare_parameter("camera_attitude_topic", "/mavros/imu/data").value
        self.create_subscription(Imu, attitude, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/airboat/scan",
                                 lambda m: setattr(self, "scan", m), qos_profile_sensor_data)

    def on_imu(self, msg):
        q = msg.orientation
        self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        result = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
        out, obstacles = Detection2DArray(header=msg.header), Float32MultiArray()
        for box in result.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            name = result.names[int(box.cls)]
            det = Detection2D()
            det.bbox.center.position.x, det.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            det.bbox.size_x, det.bbox.size_y = x2 - x1, y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = name, float(box.conf)
            det.results.append(hyp)
            out.detections.append(det)
            bearing, rng, width = locate((x1, y1, x2, y2), msg.width, msg.height, self.roll, self.pitch)
            if self.lidar and self.scan is not None:
                fused = fuse_lidar(bearing, self.scan.ranges, self.scan.angle_min, self.scan.angle_increment)
                rng = fused if fused is not None else rng
            if rng is not None:
                radius = max(0.3, (width or 0.6) / 2)
                obstacles.data += [rng * math.cos(bearing), rng * math.sin(bearing), radius]
            if name in self.targets:
                self.target.publish(Float32(data=float(bearing)))
        self.detections.publish(out)
        self.obstacles.publish(obstacles)


def main():
    rclpy.init()
    rclpy.spin(Detector())


if __name__ == "__main__":
    main()
