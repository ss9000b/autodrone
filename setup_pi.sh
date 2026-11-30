#!/usr/bin/env bash
# 라즈베리파이 4 초기 설정 및 빌드 스크립트 (라즈베리파이에서 1회 실행)
# 1) RealSense ROS 2 패키지 및 colcon 설치
# 2) 시리얼 포트(dialout) 권한 부여
# 3) ARM64 네이티브 MicroXRCEAgent 빌드
# 4) ARM64 네이티브 px4_ros2_ws 빌드
set -eo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"

echo "=================================================="
echo " 라즈베리파이 4 실기체 환경 셋업"
echo "=================================================="

# 1. ROS 2 Humble 설치 확인
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
    echo "!! 오류: /opt/ros/humble/setup.bash 를 찾을 수 없습니다."
    echo "   라즈베리파이에 먼저 ROS 2 Humble 을 설치해 주세요."
    exit 1
fi

source /opt/ros/humble/setup.bash

# 2. 필수 의존성 패키지 설치
echo "▶ [1/4] RealSense ROS 2 / VIO(RTAB-Map, Madgwick IMU) 패키지 및 빌드 도구 설치"
sudo apt update
sudo apt install -y \
    ros-humble-realsense2-camera \
    ros-humble-rtabmap-odom \
    ros-humble-rtabmap-slam \
    ros-humble-imu-filter-madgwick \
    python3-colcon-common-extensions \
    cmake \
    build-essential
sudo udevadm control --reload-rules && sudo udevadm trigger || true

# 3. dialout 권한 확인
echo "▶ [2/4] 시리얼 포트(Pixhawk) 접근 권한 설정"
if ! groups "$USER" | grep -q '\bdialout\b'; then
    sudo usermod -aG dialout "$USER"
    echo "   dialout 그룹에 추가되었습니다. (설정 완료 후 재로그인 권장)"
fi

# 4. ARM64 전용 MicroXRCEAgent 빌드 (opt 디렉터리에 설치)
echo "▶ [3/4] ARM64 MicroXRCEAgent 빌드 (약 2~3분 소요)"
cd "$DRONE_DIR/Micro-XRCE-DDS-Agent"
mkdir -p build
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$DRONE_DIR/opt" \
    -DUAGENT_BUILD_EXECUTABLE=ON
cmake --build build -j$(nproc)
cmake --install build

# 5. ARM64 전용 px4_ros2_ws 빌드
echo "▶ [4/4] ARM64 ROS 2 워크스페이스 빌드"
cd "$DRONE_DIR/px4_ros2_ws"
# 라즈베리파이 4의 램(4GB/8GB) 보호를 위해 워커 2개로 제한
colcon build --symlink-install --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

# 6. .bashrc 자동 등록 안내
if ! grep -q "$DRONE_DIR/setup_env.sh" ~/.bashrc; then
    echo "source $DRONE_DIR/setup_env.sh" >> ~/.bashrc
    echo "   ~/.bashrc 에 setup_env.sh 자동 로드가 등록되었습니다."
fi

echo
echo "=================================================="
echo "✓ 라즈베리파이 4 셋업이 완료되었습니다!"
echo "  터미널을 재로그인하거나 'source ~/.bashrc' 후"
echo "  'bash run_real.sh' 로 비행을 시작하세요."
echo "=================================================="
