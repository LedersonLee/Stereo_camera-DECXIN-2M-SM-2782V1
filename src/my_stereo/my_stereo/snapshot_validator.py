#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import yaml
import numpy as np
import os
from datetime import datetime
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from my_stereo.path_utils import get_config_file

LEFT_YAML = get_config_file("3m", "left")
RIGHT_YAML = get_config_file("3m", "right")
SAVE_DIR = os.path.expanduser("/home/rvi-1/jeongeon/stereo_ws/stereo_snapshots")

def load_camera_info(yaml_path):
    with open(yaml_path, "r") as file_handle:
        calib_data = yaml.safe_load(file_handle)
    d = np.array(calib_data['distortion_coefficients']['data'])
    k = np.array(calib_data['camera_matrix']['data']).reshape(3, 3)
    r = np.array(calib_data['rectification_matrix']['data']).reshape(3, 3)
    p = np.array(calib_data['projection_matrix']['data']).reshape(3, 4)
    w = calib_data['image_width']
    h = calib_data['image_height']
    return d, k, r, p, w, h


def calculate_robust_error(img_left_rect, img_right_rect):
    """
    1D Scanline 제약조건과 RANSAC을 적용하여 이상한 매칭(Outlier)을 
    완벽하게 제거한 뒤 순수 에러를 계산
    """
    # 1. SIFT 특징점 추출
    sift = cv2.SIFT_create()
    kp1, des1 = sift.detectAndCompute(img_left_rect, None)
    kp2, des2 = sift.detectAndCompute(img_right_rect, None)

    if des1 is None or des2 is None or len(kp1) < 10 or len(kp2) < 10:
        return None, None, None, None

    # 2. 매칭
    index_params = dict(algorithm=1, trees=5) # FLANN
    search_params = dict(checks=50)
    flann = cv2.FlannBasedMatcher(index_params, search_params)
    matches = flann.knnMatch(des1, des2, k=2)

    # 3. 1차 필터링: Lowe's Ratio Test
    good_matches = []
    for m, n in matches:
        if m.distance < 0.75 * n.distance:
            good_matches.append(m)

    # 4. 2차 필터링: Scanline Constraint (사용자 요청 반영) ★
    # Y축 차이가 너무 큰(예: 10픽셀 이상) 매칭은 "잘못된 매칭"으로 간주하고 버림
    scanline_matches = []
    MAX_Y_DIFF = 10.0 # 허용할 최대 Y축 오차 (픽셀)
    
    pts_l = []
    pts_r = []
    
    for m in good_matches:
        pt1 = kp1[m.queryIdx].pt
        pt2 = kp2[m.trainIdx].pt
        
        # Y축 차이가 허용 범위 이내인 것만 수집
        if abs(pt1[1] - pt2[1]) < MAX_Y_DIFF:
            scanline_matches.append(m)
            pts_l.append(pt1)
            pts_r.append(pt2)

    if len(scanline_matches) < 8: # RANSAC을 위한 최소 개수
        print("유효한 매칭점이 너무 적습니다.")
        return None, None, None, None

    # 5. 3차 필터링: RANSAC (기하학적 검증)
    pts_l = np.float32(pts_l).reshape(-1, 1, 2)
    pts_r = np.float32(pts_r).reshape(-1, 1, 2)
    
    # Fundamental Matrix를 구하면서 Outlier를 한 번 더 제거
    F, mask = cv2.findFundamentalMat(pts_l, pts_r, cv2.FM_RANSAC, 1.0, 0.99)
    
    if mask is None:
        return None, None, None, None

    # 최종 생존자들로만 에러 계산
    y_diffs = []
    final_matches = []
    
    mask = mask.ravel()
    for i, m in enumerate(scanline_matches):
        if mask[i] == 1: # RANSAC 통과한 점 (Inlier)
            pt1 = pts_l[i][0]
            pt2 = pts_r[i][0]
            diff = abs(pt1[1] - pt2[1])
            y_diffs.append(diff)
            final_matches.append(m)

    if not y_diffs:
        return None, None, None, None

    mean_err = np.mean(y_diffs)
    std_err = np.std(y_diffs)
    
    # 시각화 이미지 생성 (살아남은 매칭만 그림)
    match_img = cv2.drawMatches(img_left_rect, kp1, img_right_rect, kp2, final_matches, None, 
                               flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS,
                               matchColor=(0, 255, 0)) # 초록색 매칭선

    return mean_err, std_err, len(y_diffs), match_img

class SnapshotValidator(Node):
    def __init__(self):
        super().__init__('snapshot_validator')
        self.bridge = CvBridge()
        self.get_logger().info("스냅샷 검증 노드 시작! (스페이스바를 눌러 캡쳐하세요)")

        # 저장 폴더 생성
        if not os.path.exists(SAVE_DIR):
            os.makedirs(SAVE_DIR)
            self.get_logger().info(f"저장 폴더 생성됨: {SAVE_DIR}")

        # YAML 로드
        try:
            self.D_l, self.K_l, self.R_l, self.P_l, self.w, self.h = load_camera_info(LEFT_YAML)
            self.D_r, self.K_r, self.R_r, self.P_r, _, _ = load_camera_info(RIGHT_YAML)
        except Exception as e:
            self.get_logger().error(f"YAML 로드 실패: {e}")
            return

        # Rectification Map 계산
        self.map_l1, self.map_l2 = cv2.initUndistortRectifyMap(self.K_l, self.D_l, self.R_l, self.P_l, (self.w, self.h), cv2.CV_16SC2)
        self.map_r1, self.map_r2 = cv2.initUndistortRectifyMap(self.K_r, self.D_r, self.R_r, self.P_r, (self.w, self.h), cv2.CV_16SC2)

        # 구독 설정
        self.sub_l = self.create_subscription(Image, "/stereo4720/left/image_raw", self.callback_left, 10)
        self.sub_r = self.create_subscription(Image, "/stereo4720/right/image_raw", self.callback_right, 10)
        self.latest_l = None
        self.latest_r = None

        # 디스플레이 루프 타이머 (30Hz)
        self.timer = self.create_timer(0.033, self.display_loop)

    def callback_left(self, msg): self.latest_l = self.bridge.imgmsg_to_cv2(msg, "bgr8")
    def callback_right(self, msg): self.latest_r = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def display_loop(self):
        """실시간 화면 표시 및 키 입력 처리"""
        if self.latest_l is None or self.latest_r is None:
            return

        # 평소엔 그냥 라이브 영상 원본을 보여줌 (조준용)
        display_img = np.hstack((self.latest_l, self.latest_r))
        cv2.putText(display_img, "Press SPACE to capture & analyze", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
        cv2.imshow("Live View (Raw)", display_img)
        
        key = cv2.waitKey(1) & 0xFF
        if key == 32: # Spacebar
            self.process_snapshot()

    def process_snapshot(self):
        """스냅샷을 찍고 정밀 분석 수행"""
        self.get_logger().info("스냅샷 캡쳐! 분석 중...")
        img_l_raw = self.latest_l.copy()
        img_r_raw = self.latest_r.copy()

        # 1. Rectification 적용
        rect_l = cv2.remap(img_l_raw, self.map_l1, self.map_l2, cv2.INTER_LINEAR)
        rect_r = cv2.remap(img_r_raw, self.map_r1, self.map_r2, cv2.INTER_LINEAR)

        # 2. 정밀 에러 계산
        gray_l = cv2.cvtColor(rect_l, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(rect_r, cv2.COLOR_BGR2GRAY)
        mean_err, std_err, num_matches, match_img = calculate_robust_error(gray_l, gray_r)

        if mean_err is not None:
            # 결과 텍스트
            status = "PASS" if mean_err < 1.0 else "FAIL"
            result_text = f"Mean Error: {mean_err:.4f} px (Std: {std_err:.4f}, Matches: {num_matches}) - {status}"
            print("\n" + "="*50)
            print(f"  분석 결과: {status}")
            print(f"  평균 수직 오차: {mean_err:.4f} pixels")
            print(f"  표준 편차: {std_err:.4f}")
            print(f"  사용된 매칭점 수: {num_matches} 개")
            print("="*50 + "\n")

            # 이미지에 결과 표시
            color = (0, 255, 0) if mean_err < 1.0 else (0, 0, 255)
            cv2.putText(match_img, result_text, (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            
            # 초록색 가이드라인 추가
            h, w = rect_l.shape[:2]
            for i in range(0, h, 50):
                cv2.line(match_img, (0, i), (w*2, i), (0, 255, 0), 1)

            # 3. 저장
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = os.path.join(SAVE_DIR, f"stereo_analysis_{timestamp}_{status}.jpg")
            cv2.imwrite(filename, match_img)
            self.get_logger().info(f"결과 이미지 저장됨: {filename}")
            
            # 결과 확인창 띄우기
            cv2.imshow("Analysis Result (Press any key to close)", match_img)
            cv2.waitKey(0) # 키 누를 때까지 대기
            cv2.destroyWindow("Analysis Result (Press any key to close)")

def main(args=None):
    rclpy.init(args=args)
    node = SnapshotValidator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
