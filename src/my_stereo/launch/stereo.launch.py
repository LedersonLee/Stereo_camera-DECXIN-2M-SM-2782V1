import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction

def generate_launch_description():
    ROBOT_NAME = 'stereo4720'
    VIDEO_DEV = '/dev/video0'
    
    # --- 고정할 파라미터 ---
    # 아까 찾은 적절한 값으로 넣어주세요 (예: 250 / 150)
    EXPOSURE_TIME = '250'       
    GAIN_VAL = '150'            
    WB_TEMP = '4600'
    # ==========================================

    # V4L2 설정 (화질 관련 설정은 모두 제거함!)
    camera_config_cmd = ExecuteProcess(
        cmd=[
            'v4l2-ctl', '-d', VIDEO_DEV,
            # [1] 노출/게인/WB/주파수 (SLAM 필수 요소만 고정)
            '-c', 'auto_exposure=1',                
            '-c', f'exposure_time_absolute={EXPOSURE_TIME}',
            '-c', f'gain={GAIN_VAL}',
            '-c', 'white_balance_automatic=0',      
            '-c', f'white_balance_temperature={WB_TEMP}',
            '-c', 'power_line_frequency=2', # 60Hz
            '-c', 'backlight_compensation=0' # 역광보정 끄기
            
            # [삭제됨] brightness, contrast, saturation, hue, gamma, sharpness
            # -> 이제 카메라 기본값을 따르게 됩니다.
        ],
        output='screen'
    )

    return LaunchDescription([
        # --- 1. Wide Camera Node ---
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe', 
            name='wide_stereo_cam',
            namespace=ROBOT_NAME, 
            parameters=[{
                'video_device': VIDEO_DEV,
                'image_width': 2560,
                'image_height': 720,
                'pixel_format': 'mjpeg2rgb',
                'framerate': 15.0,
                'frame_id': 'wide_stereo_link',
                # 내부 파라미터도 삭제하여 기본값 사용 유도
            }]
        ),

        # --- 2. TimerAction ---
        TimerAction(
            period=5.0,
            actions=[camera_config_cmd]
        ),

        # --- 3. Splitter Node ---
        Node(
            package='my_stereo',
            executable='image_splitter_node',
            name='image_splitter_node',
            namespace=ROBOT_NAME,
            output='screen',
            remappings=[
                ('/wide_stereo_cam/image_raw', 'image_raw'),
                ('/wide_stereo_cam/camera_info', 'camera_info')
            ]
        )
    ])