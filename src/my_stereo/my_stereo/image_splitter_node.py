import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
from copy import deepcopy
import yaml
import numpy as np

from my_stereo.path_utils import get_config_file

LEFT_YAML_PATH = get_config_file("3m", "left")
RIGHT_YAML_PATH = get_config_file("3m", "right")

def parse_yaml_to_camerainfo(yaml_path):
    with open(yaml_path, "r") as file_handle:
        calib_data = yaml.safe_load(file_handle)
    
    c_info = CameraInfo()
    c_info.width = calib_data['image_width']
    c_info.height = calib_data['image_height']
    c_info.distortion_model = calib_data['distortion_model']
    # ROS 2에서는 대소문자 주의 (d, k, r, p 소문자!)
    c_info.d = calib_data['distortion_coefficients']['data']
    c_info.k = calib_data['camera_matrix']['data']
    c_info.r = calib_data['rectification_matrix']['data']
    c_info.p = calib_data['projection_matrix']['data']
    return c_info

class ImageSplitterNode(Node):
    def __init__(self):
        super().__init__('image_splitter_node')
        self.get_logger().info("Initializing Image Splitter Node (ROS 2)...")
        self.bridge = CvBridge()
        
        # 1. 캘리브레이션 데이터 로드
        try:
            self.left_info_msg = parse_yaml_to_camerainfo(LEFT_YAML_PATH)
            self.right_info_msg = parse_yaml_to_camerainfo(RIGHT_YAML_PATH)
            self.get_logger().info("Calibration data loaded!")
        except Exception as e:
            self.get_logger().warn(f"Failed to load YAML: {e}")
            self.left_info_msg = CameraInfo()
            self.right_info_msg = CameraInfo()

        # 2. 퍼블리셔 (QoS 10)
        self.pub_left_img = self.create_publisher(Image, "left/image_raw", 10)
        self.pub_right_img = self.create_publisher(Image, "right/image_raw", 10)
        self.pub_left_info = self.create_publisher(CameraInfo, "left/camera_info", 10)
        self.pub_right_info = self.create_publisher(CameraInfo, "right/camera_info", 10)

        # 3. 구독자 (Remap 없이 원본 토픽 구독)
        self.create_subscription(Image, "image_raw", self.image_callback, 10)

    def image_callback(self, msg):
        try:
            wide_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        except CvBridgeError as e:
            return

        (height, width) = wide_image.shape[:2]
        mid_point = width // 2

        img_left = wide_image[:, :mid_point]
        img_right = wide_image[:, mid_point:]

        try:
            # Left
            msg_left = self.bridge.cv2_to_imgmsg(img_left, encoding=msg.encoding)
            msg_left.header = deepcopy(msg.header)
            msg_left.header.frame_id = "left_camera_link"
            self.left_info_msg.header = msg_left.header
            
            # Right
            msg_right = self.bridge.cv2_to_imgmsg(img_right, encoding=msg.encoding)
            msg_right.header = deepcopy(msg.header)
            msg_right.header.frame_id = "right_camera_link"
            self.right_info_msg.header = msg_right.header

            # Publish
            self.pub_left_img.publish(msg_left)
            self.pub_left_info.publish(self.left_info_msg)
            self.pub_right_img.publish(msg_right)
            self.pub_right_info.publish(self.right_info_msg)

        except CvBridgeError:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = ImageSplitterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
