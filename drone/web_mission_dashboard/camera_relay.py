"""Optional preview publisher. Run on the camera host, never across the slow link."""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from camera_jpeg import encode, thumbnail


class CameraRelay(Node):
    def __init__(self):
        super().__init__("dashboard_camera_relay")
        self.output = self.create_publisher(CompressedImage, "/camera/image_raw/compressed",
                                            qos_profile_sensor_data)
        self.input_sub = None
        self.next_frame = 0.
        self.create_timer(.25, self.check_demand)

    def check_demand(self):
        if self.output.get_subscription_count():
            if self.input_sub is None:
                self.input_sub = self.create_subscription(
                    Image, "/camera/image_raw", self.convert, qos_profile_sensor_data)
        elif self.input_sub is not None:
            self.destroy_subscription(self.input_sub)
            self.input_sub = None

    def convert(self, msg):
        now = time.monotonic()
        if now < self.next_frame or not self.output.get_subscription_count():
            return
        self.next_frame = now+.1
        try:
            data = encode(thumbnail(msg, (640,480)), 70)
            if len(data) > 384_000:
                raise ValueError("JPEG 超過 375 KiB")
            self.output.publish(CompressedImage(header=msg.header,format="jpeg",data=data))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5)


if __name__ == "__main__":
    rclpy.init()
    relay = CameraRelay()
    try:
        rclpy.spin(relay)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        relay.destroy_node()
        rclpy.try_shutdown()
