"""Publish a user-supplied Hikvision USB driver as synchronized ROS images."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from .hikvision_capture import CameraContract, open_provider


class HikvisionCameraBridge(Node):
    def __init__(self):
        super().__init__('hikvision_camera_bridge')
        defaults = dict(capture_factory='go2_camera_bridge.uvc_capture:open_camera', capture_options_json='{}',
                        publish_rate=25.0, output_width=540, output_height=720,
                        image_topic='/hikvision_camera/image_raw',
                        camera_info_topic='/hikvision_camera/camera_info',
                        frame_id='hikvision_camera_optical_frame',
                        calibration_confirmed=False, calibration_width=540,
                        calibration_height=720, camera_matrix=[0.0]*9,
                        distortion_coefficients=[0.0]*5, frame_max_age_s=0.0)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        values = {key: self.get_parameter(key).value for key in defaults}
        rate, age = values['publish_rate'], values['frame_max_age_s']
        if not math.isfinite(rate) or rate <= 0 or not math.isfinite(age) or age <= 0:
            raise ValueError('publish_rate和frame_max_age_s需明确配置为正有限数，后者待现场设置')
        for key in ('image_topic', 'camera_info_topic', 'frame_id'):
            if not values[key]:
                raise ValueError(key+'不能为空')
        self.frame_id = values['frame_id']
        self.max_age = age
        self.contract = CameraContract(values['output_width'], values['output_height'],
            values['camera_matrix'], values['distortion_coefficients'],
            values['calibration_confirmed'], values['calibration_width'], values['calibration_height'])
        self.image_pub = self.create_publisher(Image, values['image_topic'], qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, values['camera_info_topic'], qos_profile_sensor_data)
        self.provider = None
        try:
            self.provider = open_provider(values['capture_factory'], values['capture_options_json'])
            self.timer = self.create_timer(1.0/rate, self.capture_and_publish)
        except Exception:
            self.close_provider()
            raise
        if not values['calibration_confirmed']:
            self.get_logger().warning('海康内参未标定：CameraInfo.K为0，仅允许读ID，不产生有效距离/位姿')

    def close_provider(self):
        provider, self.provider = self.provider, None
        if provider is not None:
            provider.close()

    def capture_and_publish(self):
        try:
            packet = self.provider.read()
            if packet is None:
                return
            frame, encoding, elapsed = self.contract.frame(packet, self.max_age)
            # Timestamp the acquisition, not a delayed delivery. ROS /clock remains the time base.
            stamp_ns = self.get_clock().now().nanoseconds - elapsed
            if stamp_ns < 0:
                raise ValueError('采集时间无法映射到当前ROS时钟')
            message = Image()
            message.header.frame_id = self.frame_id
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1000000000)
            message.height, message.width = frame.shape[:2]
            message.encoding, message.is_bigendian = encoding, 0
            message.step = message.width * (1 if encoding == 'mono8' else 3)
            message.data = frame.tobytes()
            info = CameraInfo()
            info.header = message.header
            info.width, info.height = message.width, message.height
            info.distortion_model = 'rational_polynomial' if len(self.contract.distortion) > 5 else 'plumb_bob'
            info.k, info.d = self.contract.matrix, self.contract.distortion
            info.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
            k = info.k
            info.p = [k[0],k[1],k[2],0.,k[3],k[4],k[5],0.,k[6],k[7],k[8],0.]
            self.info_pub.publish(info)
            self.image_pub.publish(message)
        except Exception as exc:
            # A broken capture stream must terminate so process health can stop motion.
            self.get_logger().error('海康取图失败：'+str(exc))
            raise

    def destroy_node(self):
        try:
            self.close_provider()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HikvisionCameraBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
