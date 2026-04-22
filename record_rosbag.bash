#!/bin/bash

# ==========================================
# 1. 사용자 설정 (로봇마다 여기만 수정하세요)
# ==========================================
ROBOT_NAME="stereo4720"                 # 로봇 이름 (네임스페이스)
SAVE_DIR="/mnt/myssd1/jeongeon/rosbag_results"            # 저장할 폴더 경로
TOPICS=(                                # 저장할 토픽 리스트
    "/$ROBOT_NAME/left/image_raw/compressed"
    "/$ROBOT_NAME/right/image_raw/compressed"
    "/$ROBOT_NAME/left/camera_info"
    "/$ROBOT_NAME/right/camera_info"
    "/tf"
    "/tf_static"
)
# ==========================================

# 저장 폴더가 없으면 생성
mkdir -p $SAVE_DIR

# 종료 시그널(Ctrl+C) 처리 함수 (안전하게 종료하기 위함)
cleanup() {
    echo ""
    echo "🛑 종료 시그널 감지! 프로세스를 정리합니다..."
    
    if [ ! -z "$REC_PID" ]; then
        echo "   - 녹화 종료 중... (데이터 저장 대기)"
        kill -SIGINT $REC_PID
        wait $REC_PID 2>/dev/null
    fi
    
    if [ ! -z "$LAUNCH_PID" ]; then
        echo "   - 카메라 노드 종료 중..."
        kill -SIGINT $LAUNCH_PID
        wait $LAUNCH_PID 2>/dev/null
    fi
    
    echo "✅ 모든 프로세스가 안전하게 종료되었습니다."
    exit
}

# Ctrl+C 누르면 cleanup 함수 실행
trap cleanup SIGINT

# ------------------------------------------
# 1. 환경 설정 로드
# ------------------------------------------
echo "🚀 환경 설정 로드 중..."
source /opt/ros/humble/setup.bash
source /home/rvi-1/jeongeon/stereo_ws/install/setup.bash

# ------------------------------------------
# 2. 카메라 실행 (백그라운드)
# ------------------------------------------
echo "📸 카메라 노드를 실행합니다... (5초 대기)"
ros2 launch my_stereo stereo.launch.py &
LAUNCH_PID=$!  # 실행된 launch의 PID 저장

# 카메라 설정이 적용될 때까지 5초 대기 (TimerAction 고려)
for i in {5..1}; do echo -n "$i... "; sleep 1; done
echo ""
echo "✅ 카메라 준비 완료!"
echo "------------------------------------------------"

# ------------------------------------------
# 3. 녹화 대기 (Spacebar 입력 대기)
# ------------------------------------------
echo "👉 [SPACE] 키를 누르면 녹화를 시작합니다..."
while true; do
    read -n 1 -s key
    if [[ "$key" = "" ]]; then # Spacebar는 빈 문자열로 인식됨
        break
    fi
done

# ------------------------------------------
# 4. 녹화 시작
# ------------------------------------------
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
BAG_NAME="${SAVE_DIR}/${ROBOT_NAME}_${TIMESTAMP}"

echo "🔴 녹화 시작! (파일명: ${ROBOT_NAME}_${TIMESTAMP})"
echo "   저장 토픽: ${TOPICS[*]}"

# ros2 bag record 실행 (압축 옵션 포함)
ros2 bag record -o $BAG_NAME \
    --compression-mode file \
    --compression-format zstd \
    ${TOPICS[*]} &

REC_PID=$! # 녹화 프로세스 PID 저장

echo "------------------------------------------------"
echo "🎥 녹화 중입니다... (PID: $REC_PID)"
echo "👉 [SPACE] 키를 다시 누르면 녹화를 종료하고 저장합니다."

# ------------------------------------------
# 5. 녹화 종료 대기 (Spacebar 입력 대기)
# ------------------------------------------
while true; do
    read -n 1 -s key
    if [[ "$key" = "" ]]; then
        break
    fi
done

# ------------------------------------------
# 6. 마무리 및 종료
# ------------------------------------------
echo ""
echo "💾 녹화 종료 및 저장 중..."
kill -SIGINT $REC_PID # 녹화 프로세스에 종료 신호 전송
wait $REC_PID 2>/dev/null # 완전히 저장될 때까지 대기

echo "✅ Rosbag 저장 완료: $BAG_NAME"

echo "👋 카메라 노드를 종료합니다..."
kill -SIGINT $LAUNCH_PID
wait $LAUNCH_PID 2>/dev/null

echo "끝!"