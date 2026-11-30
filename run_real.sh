#!/usr/bin/env bash
# 실기체(Raspberry Pi 4) 구동 스크립트
# Pixhawk 6C Mini (Serial) + Micro-XRCE-DDS-Agent + RealSense D435i + Offboard Node
#
# 사용법:
#   bash run_real.sh                       # 기본: /dev/ttyACM0, 921600, mission:=interactive
#   bash run_real.sh /dev/ttyUSB0          # 포트 지정
#   bash run_real.sh /dev/ttyACM0 921600 hover   # 1차 제자리 호버링 시험
#   bash run_real.sh /dev/ttyACM0 921600 avoid   # 5m 전방 회피 시험
#
set -eo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$DRONE_DIR/setup_env.sh" >/dev/null 2>&1

SERIAL_DEV="${1:-auto}"
BAUD="${2:-921600}"
MISSION="${3:-interactive}"
ENABLE_VIO="${4:-false}"

echo "▶ 현재 연결된 시리얼 포트 목록:"
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyAMA* /dev/serial* 2>/dev/null || true

# 장치 포트 자동 감지
if [ "$SERIAL_DEV" = "auto" ] || [ ! -e "$SERIAL_DEV" ]; then
    if [ -e "/dev/ttyUSB0" ]; then
        echo "[run_real] /dev/ttyUSB0 포트를 사용합니다."
        SERIAL_DEV="/dev/ttyUSB0"
    elif [ -e "/dev/ttyACM0" ]; then
        echo "[run_real] /dev/ttyACM0 포트를 사용합니다."
        SERIAL_DEV="/dev/ttyACM0"
    elif [ -e "/dev/ttyAMA0" ]; then
        echo "[run_real] /dev/ttyAMA0 (GPIO UART) 포트를 사용합니다."
        SERIAL_DEV="/dev/ttyAMA0"
    else
        echo "경고: 픽스호크 시리얼 포트를 찾을 수 없습니다."
        echo "      케이블 연결 및 'ls /dev/ttyUSB* /dev/ttyACM*'를 확인하세요."
    fi
fi

kill_ros_procs() {
    # realsense2_camera_node 가 D435i UVC 스트림(VIDIOC_STREAMOFF)을 정상 종료할 수 있도록
    # 먼저 SIGINT 를 보내고 최대 4초 동안 정상 종료를 기다립니다.
    # (주의: MicroXRCEAgent 를 강제 종료하면 Pixhawk 의 uxrce_dds_client 세션이 끊기며 종료되므로
    #  MicroXRCEAgent 는 백그라운드에 그대로 유지합니다!)
    pkill -INT -f 'realsense2_camera' 2>/dev/null || true
    pkill -f 'offboard_depth' 2>/dev/null || true
    pkill -f 'px4_to_rviz' 2>/dev/null || true
    pkill -f 'vio_to_px4' 2>/dev/null || true
    pkill -f 'rgbd_odometry' 2>/dev/null || true
    pkill -f 'imu_filter_madgwick' 2>/dev/null || true
    pkill -f 'static_transform_publisher' 2>/dev/null || true

    for _ in 1 2 3 4 5 6 7 8; do
        if ! pgrep -f 'realsense2_camera' >/dev/null 2>&1; then
            break
        fi
        sleep 0.5
    done

    pkill -9 -f 'realsense2_camera' 2>/dev/null || true
    pkill -9 -f 'offboard_depth' 2>/dev/null || true
    pkill -9 -f 'px4_to_rviz' 2>/dev/null || true
    pkill -9 -f 'vio_to_px4' 2>/dev/null || true
    pkill -9 -f 'rgbd_odometry' 2>/dev/null || true
}

cleanup() {
    echo
    echo "[run_real] ROS 2 노드 정리 중 (Pixhawk DDS 연결은 유지)..."
    kill_ros_procs
    echo "[run_real] 안전하게 종료되었습니다."
}
trap cleanup EXIT INT TERM

echo "=================================================="
echo " AutoDrone 실기체 (라즈베리파이 4) 기동"
echo "  - 픽스호크 시리얼 : $SERIAL_DEV (Baud: $BAUD)"
echo "  - 카메라        : RealSense D435i (Depth 전용, 424x240)"
echo "  - 미션          : $MISSION"
echo "=================================================="

kill_ros_procs
sleep 1

# src/ 의 최신 코드가 build/ 및 install/ 에도 100% 반영되도록 보장 (비-심볼릭 빌드 대비)
WS_DIR="$DRONE_DIR/px4_ros2_ws"
find "$WS_DIR/install/drone_control" "$WS_DIR/build/drone_control" -name "*.pyc" -delete 2>/dev/null || true
for f in offboard_depth.py px4_to_rviz.py vio_to_px4.py; do
    src="$WS_DIR/src/drone_control/drone_control/$f"
    for dst in "$WS_DIR"/install/drone_control/lib/python*/site-packages/drone_control/"$f" \
               "$WS_DIR/build/drone_control/drone_control/$f"; do
        if [ -f "$dst" ] && [ ! "$src" -ef "$dst" ]; then
            cp -f "$src" "$dst" || true
        fi
    done
done
src_launch="$WS_DIR/src/drone_control/launch/real_drone.launch.py"
for dst in "$WS_DIR/install/drone_control/share/drone_control/launch/real_drone.launch.py" \
           "$WS_DIR/build/drone_control/launch/real_drone.launch.py"; do
    if [ -f "$dst" ] && [ ! "$src_launch" -ef "$dst" ]; then
        cp -f "$src_launch" "$dst" || true
    fi
done

# 1. MicroXRCEAgent 상태 확인 및 기동 (이미 Pixhawk 와 연결되어 토픽이 발행 중이면 끊지 않고 재사용)
if pgrep -x MicroXRCEAgent >/dev/null 2>&1 && ros2 topic info /fmu/out/vehicle_attitude 2>/dev/null | grep -q "Publisher count: [1-9]"; then
    AGENT_PID="$(pgrep -x MicroXRCEAgent | head -n 1)"
    echo "▶ 기존 uXRCE-DDS Agent 연결 유지 중 (PID=$AGENT_PID) — Pixhawk DDS 세션 정상"
else
    pkill -9 -x MicroXRCEAgent 2>/dev/null || true
    sleep 0.5
    # USB-C (/dev/ttyACM*) 직결 시 Pixhawk의 /dev/ttyACM0을 uxrce_dds_client 모드로 자동 전환
    if [[ "$SERIAL_DEV" == /dev/ttyACM* ]] && [ -f "$DRONE_DIR/switch_usb_to_dds.py" ]; then
        echo "▶ Pixhawk USB-C($SERIAL_DEV) 감지 -> uxrce_dds_client 모드로 자동 전환..."
        python3 "$DRONE_DIR/switch_usb_to_dds.py" "$SERIAL_DEV" "$BAUD" || true
    fi

    echo "▶ uXRCE-DDS Agent 신규 기동 (Serial: $SERIAL_DEV, Baud: $BAUD)"
    if command -v MicroXRCEAgent >/dev/null 2>&1; then
        AGENT_CMD="MicroXRCEAgent"
    elif [ -f "$DRONE_DIR/opt/bin/MicroXRCEAgent" ]; then
        AGENT_CMD="$DRONE_DIR/opt/bin/MicroXRCEAgent"
    else
        echo "!! MicroXRCEAgent 바이너리를 찾을 수 없습니다."
        exit 1
    fi

    nohup $AGENT_CMD serial --dev "$SERIAL_DEV" -b "$BAUD" > "$DRONE_DIR/agent_real.log" 2>&1 &
    AGENT_PID=$!
    sleep 2

    if ! kill -0 "$AGENT_PID" 2>/dev/null; then
        echo "!! Agent 기동 실패. 포트 권한(dialout) 또는 연결 상태를 확인하세요."
        echo "   로그: $DRONE_DIR/agent_real.log"
        exit 1
    fi
    echo "   Agent 정상 구동 (PID=$AGENT_PID) — 최근 로그:"
    cat "$DRONE_DIR/agent_real.log" || true
fi

# 2. 실기체 ROS 2 통합 런치 실행 (Headless)
echo "▶ ROS 2 실기체 노드 기동 (mission:=$MISSION, enable_vio:=$ENABLE_VIO)"
ros2 launch drone_control real_drone.launch.py mission:="$MISSION" enable_vio:="$ENABLE_VIO"
