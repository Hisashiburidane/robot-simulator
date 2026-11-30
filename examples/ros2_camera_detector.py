"""A ROS 2 example that computes a detection from camera pixels."""

import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def red_regions(image: Image) -> list[dict]:
    """Return one normalized box enclosing red pixels, or an empty list."""
    width, height, stride = image.width, image.height, image.step
    if image.encoding != "rgb8" or not width or not height or stride < width * 3:
        return []
    if len(image.data) < height * stride:
        return []
    left, top, right, bottom = width, height, 0, 0
    count = 0
    pixels = memoryview(image.data)
    for y in range(height):
        for x in range(width):
            i = y * stride + x * 3
            red, green, blue = pixels[i], pixels[i + 1], pixels[i + 2]
            if red >= 120 and red - max(green, blue) >= 60:
                left, top = min(left, x), min(top, y)
                right, bottom = max(right, x + 1), max(bottom, y + 1)
                count += 1
    if count < 12:
        return []
    return [{
        "label": "red_region", "score": count / ((right - left) * (bottom - top)),
        "bbox": [left / width, top / height, right / width, bottom / height],
    }]


class CameraDetector(Node):
    def __init__(self):
        super().__init__("learning_camera_detector")
        self.output = self.create_publisher(String, "sim/vision/model_result", 10)
        self.create_subscription(Image, "image_raw", self.receive_image, qos_profile_sensor_data)

    def receive_image(self, image):
        stamp = image.header.stamp
        report = {
            "model": "rgb_threshold", "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
            "detections": red_regions(image),
        }
        self.output.publish(String(data=json.dumps(report)))


def main():
    rclpy.init()
    detector = CameraDetector()
    try:
        rclpy.spin(detector)
    except KeyboardInterrupt:
        pass
    finally:
        detector.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
