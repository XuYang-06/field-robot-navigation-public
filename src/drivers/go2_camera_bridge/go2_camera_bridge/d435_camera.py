"""Publish the native D435 RGB image and its measured calibration."""
import array
import math
from pathlib import Path
import cv2
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo


class D435Camera(Node):
    def __init__(self):
        super().__init__('truss_camera')
        path = self.declare_parameter('calibration', '').value
        self.c = yaml.safe_load(Path(path).read_text())
        device = self.declare_parameter('device',
            '/dev/v4l/by-id/usb-Intel_R__RealSense_TM__Depth_Camera_435_Intel_R__RealSense_TM__Depth_Camera_435-video-index0').value
        rate=float(self.declare_parameter('frame_rate',8.0).value)
        if not math.isfinite(rate) or rate<=0:
            raise ValueError('camera frame_rate must be finite and positive')
        self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.c['image_width'])
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.c['image_height'])
        self.capture.set(cv2.CAP_PROP_FPS, rate)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.capture.isOpened():
            raise RuntimeError('cannot open D435 RGB camera')
        self.images = self.create_publisher(Image, '/truss/camera/image_raw', qos_profile_sensor_data)
        self.infos = self.create_publisher(CameraInfo, '/truss/camera/camera_info', qos_profile_sensor_data)
        self.timer = self.create_timer(1/rate, self.tick)

    def tick(self):
        ok, frame = self.capture.read()
        c = self.c
        if not ok or frame.shape[:2] != (c['image_height'], c['image_width']):
            self.get_logger().error('D435 frame unavailable or calibration resolution mismatch')
            return
        stamp = self.get_clock().now().to_msg()
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = 'truss_camera_optical'
        info.height, info.width = frame.shape[:2]
        info.distortion_model = c['distortion_model']
        info.k = list(map(float, c['camera_matrix']['data']))
        info.d = list(map(float, c['distortion_coefficients']['data']))
        info.r = list(map(float, c['rectification_matrix']['data']))
        info.p = list(map(float, c['projection_matrix']['data']))
        image = Image()
        image.header = info.header
        image.height, image.width = frame.shape[:2]
        image.encoding = 'bgr8'
        image.step = image.width*3
        image.data = array.array('B', frame.tobytes())
        self.infos.publish(info)
        self.images.publish(image)


def main():
    rclpy.init()
    node = D435Camera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.capture.release()
        node.destroy_node()
        rclpy.shutdown()
