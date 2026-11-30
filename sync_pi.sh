#!/usr/bin/env bash
# 개발 PC에서 실행: 수정된 파일들을 라즈베리파이로 비밀번호 1회 입력만으로 동기화
# 사용법: bash sync_pi.sh <pi-user>@<pi-ip>
set -e

if [ -z "${1:-}" ]; then
    echo "사용법: bash sync_pi.sh <pi-user>@<pi-ip>"
    exit 1
fi

PI_HOST="$1"
DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_NAME="$(basename "$DRONE_DIR")"

echo "▶ 라즈베리파이($PI_HOST)로 최신 코드 전송 중 (비밀번호 1회 입력)..."
cd "$DRONE_DIR/.."
tar -czf - \
    "$REPO_NAME/run_real.sh" \
    "$REPO_NAME/setup_env.sh" \
    "$REPO_NAME/switch_usb_to_dds.py" \
    "$REPO_NAME/reset_realsense.py" \
    "$REPO_NAME/px4_ros2_ws/src/drone_control/drone_control/offboard_depth.py" \
    "$REPO_NAME/px4_ros2_ws/src/drone_control/drone_control/px4_to_rviz.py" \
    "$REPO_NAME/px4_ros2_ws/src/drone_control/drone_control/vio_to_px4.py" \
    "$REPO_NAME/px4_ros2_ws/src/drone_control/launch/real_drone.launch.py" \
    | ssh "$PI_HOST" "tar -xzf - -C ~ && find ~/$REPO_NAME/px4_ros2_ws/install/drone_control ~/$REPO_NAME/px4_ros2_ws/build/drone_control -name '*.pyc' -delete 2>/dev/null || true"

echo "✓ 라즈베리파이 동기화 완료!"
