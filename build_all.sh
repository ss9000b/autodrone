#!/usr/bin/env bash
# PX4 SITL + uXRCE-DDS Agent + ROS 2 워크스페이스 빌드 (sudo 불필요)
# 실행:  bash build_all.sh
# -u 는 쓰지 않습니다. ROS 의 setup.bash 가 AMENT_TRACE_SETUP_FILES 등
# 미정의 변수를 참조해서, -u 상태에서는 source 하는 순간 죽습니다.
set -eo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
JOBS=$(( $(nproc) > 1 ? $(nproc) - 1 : 1 ))

source "$DRONE_DIR/setup_env.sh"

echo "=============================================="
echo " 빌드 시작 (병렬 $JOBS 잡)"
echo "=============================================="

# ---------------------------------------------------------------
echo
echo "▶ [1/3] uXRCE-DDS Agent (PX4 <-> ROS 2 브리지)"
# ---------------------------------------------------------------
# /usr/local 대신 mydisk1 안에 설치해 루트 파티션을 아끼고 sudo도 피합니다.
cd "$DRONE_DIR/Micro-XRCE-DDS-Agent"
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$DRONE_DIR/opt" \
    -DUAGENT_BUILD_EXECUTABLE=ON
cmake --build build -j "$JOBS"
cmake --install build
echo "  => $DRONE_DIR/opt/bin/MicroXRCEAgent"

# ---------------------------------------------------------------
echo
echo "▶ [2/3] PX4 SITL (Gazebo Classic) — 첫 빌드는 10~20분 걸립니다"
# ---------------------------------------------------------------
cd "$DRONE_DIR/PX4-Autopilot"
# 주의: 'make px4_sitl gazebo-classic' 은 빌드 후 시뮬레이터를 **실행**까지 합니다.
#       빌드 스크립트에서 그 타깃을 쓰면 여기서 멈추지 않고 계속 돌면서
#       로그가 무한정 커집니다. 실행은 run_sim.sh 가 담당하므로
#       여기서는 빌드 전용 타깃만 씁니다.
make px4_sitl_default                  # PX4 SITL 바이너리
make px4_sitl_default sitl_gazebo-classic   # Gazebo Classic 플러그인

# ---------------------------------------------------------------
echo
echo "▶ [3/3] ROS 2 워크스페이스 (px4_msgs + px4_ros_com)"
# ---------------------------------------------------------------
cd "$DRONE_DIR/px4_ros2_ws"
# px4_msgs 는 메시지가 1000개 가까이 되어 메모리를 많이 씁니다.
# 램이 부족하면 아래 --parallel-workers 를 1 로 줄이세요.
colcon build --symlink-install --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

echo
echo "=============================================="
echo " 빌드 완료"
echo "=============================================="
echo " 환경 로드:  source $DRONE_DIR/setup_env.sh"
echo " 실행:       bash $DRONE_DIR/run_sim.sh"
