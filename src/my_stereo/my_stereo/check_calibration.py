#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import yaml
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from my_stereo.path_utils import get_config_file

LEFT_YAML = get_config_file("2.5m", "left")
RIGHT_YAML = get_config_file("2.5m", "right")

def load_camera_info(yaml_path):
    """YAML 파일에서 캘리브레이션 파라미터 로드"""
    with open(yaml_path, "r") as file_handle:
        calib_data = yaml.safe_load(file_handle)
    
    # ROS 2 YAML 포맷 파싱
    d = np.array(calib_data['distortion_coefficients']['data'])
    k = np.array(calib_data['camera_matrix']['data']).reshape(3, 3)
    r = np.array(calib_data['rectification_matrix']['data']).reshape(3, 3)
    p = np.array(calib_data['projection_matrix']['data']).reshape(3, 4)
    w = calib_data['image_width']
    h = calib_data['image_height']
    return d, k, r, p, w, h

def calculate_rectification_error(img_left_rect, img_right_rect):
    """ORB 특징점을 사용하여 수직(Y축) 오차 계산"""
    # 1. ORB 특징점 추출
    orb = cv2.ORB_create(nfeatures=500)
    kp1, des1 = orb.detectAndCompute(img_left_rect, None)
    kp2, des2 = orb.detectAndCompute(img_right_rect, None)

    if des1 is None or des2 is None:
        return None, None

    # 2. 매칭 (Hamming Distance)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = bf.match(des1, des2)

    # 3. Y축 오차 계산
    y_diffs = []
    for m in matches:
        pt1 = kp1[m.queryIdx].pt
        pt2 = kp2[m.trainIdx].pt
        # Epipolar Constraint: y좌표가 같아야 함
        diff = abs(pt1[1] - pt2[1])
        y_diffs.append(diff)

    if not y_diffs:
        return 0.0, 0.0

    return np.mean(y_diffs), np.std(y_diffs)

class StereoValidator(Node):
    def __init__(self):
        super().__init__('stereo_validator')
        self.bridge = CvBridge()
        self.get_logger().info("검증 노드 시작! YAML 파일 로드 중...")

        try:
            self.D_l, self.K_l, self.R_l, self.P_l, self.w, self.h = load_camera_info(LEFT_YAML)
            self.D_r, self.K_r, self.R_r, self.P_r, _, _ = load_camera_info(RIGHT_YAML)
            self.get_logger().info(f"Loaded YAML successfully. Width: {self.w}, Height: {self.h}")
        except Exception as e:
            self.get_logger().error(f"YAML 로드 실패: {e}")
            return

        # Rectification Map 미리 계산 (속도 최적화)
        self.map_l1, self.map_l2 = cv2.initUndistortRectifyMap(
            self.K_l, self.D_l, self.R_l, self.P_l, (self.w, self.h), cv2.CV_16SC2)
        self.map_r1, self.map_r2 = cv2.initUndistortRectifyMap(
            self.K_r, self.D_r, self.R_r, self.P_r, (self.w, self.h), cv2.CV_16SC2)

        # 이미지 구독
        self.sub_l = self.create_subscription(Image, "/left/image_raw", self.callback_left, 10)
        self.sub_r = self.create_subscription(Image, "/right/image_raw", self.callback_right, 10)
        
        self.img_l = None
        self.img_r = None

    def callback_left(self, msg):
        try:
            self.img_l = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.check_and_show()
        except Exception as e:
            pass

    def callback_right(self, msg):
        try:
            self.img_r = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            pass

    def check_and_show(self):
        if self.img_l is not None and self.img_r is not None:
            # 1. Rectification 적용 (펴기)
            rect_l = cv2.remap(self.img_l, self.map_l1, self.map_l2, cv2.INTER_LINEAR)
            rect_r = cv2.remap(self.img_r, self.map_r1, self.map_r2, cv2.INTER_LINEAR)

            # 2. 에러 계산 (GrayScale 변환 후)
            gray_l = cv2.cvtColor(rect_l, cv2.COLOR_BGR2GRAY)
            gray_r = cv2.cvtColor(rect_r, cv2.COLOR_BGR2GRAY)
            mean_err, std_err = calculate_rectification_error(gray_l, gray_r)

            # 3. 시각화 (초록색 선 그리기)
            combined = np.hstack((rect_l, rect_r))
            for i in range(0, combined.shape[0], 40):
                cv2.line(combined, (0, i), (combined.shape[1], i), (0, 255, 0), 1)

            # 4. 결과 텍스트 표시
            if mean_err is not None:
                status = "GOOD" if mean_err < 1.0 else "BAD"
                color = (0, 255, 0) if mean_err < 1.0 else (0, 0, 255)
                
                # 왼쪽 상단에 에러 수치 표시
                text = f"Error: {mean_err:.3f} px ({status})"
                cv2.putText(combined, text, (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
                
                # 1초에 한 번 정도만 로그 출력
                # self.get_logger().info(f"Epipolar Error: {mean_err:.4f}")

            # 5. 화면 출력
            cv2.imshow("Calibration Check", combined)
            cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = StereoValidator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
