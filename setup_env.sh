#!/usr/bin/env bash
# 드론 개발 환경 변수 — 새 터미널마다 source 해서 씁니다.
#   source /경로/AutoDrone_2026/setup_env.sh
#
# 편하게 쓰려면 ~/.bashrc 맨 아래에 위 한 줄을 추가하세요.

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export DRONE_DIR

# --- conda 비활성화 (중요) ---
# .bashrc 가 conda base 를 자동 활성화해서 python3 가 miniconda 3.13 을 가리킵니다.
# ROS 2 Humble 은 시스템 python 3.10 을 쓰기 때문에, 이 상태로 colcon build 를 하면
# px4_msgs 의 파이썬 바인딩이 엉뚱한 인터프리터로 생성돼 import 가 깨집니다.
while [ -n "${CONDA_DEFAULT_ENV:-}" ]; do
    conda deactivate 2>/dev/null || break
done
# PATH 에 남은 miniconda 경로도 제거합니다.
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v '/miniconda3' | paste -sd: -)
export PATH

if [ "$(command -v python3)" != "/usr/bin/python3" ]; then
    echo "[drone env] 경고: python3 가 /usr/bin/python3 가 아닙니다 -> $(command -v python3)"
fi

# --- ROS 2 ---
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
source /opt/ros/humble/setup.bash
if [ -f "$DRONE_DIR/px4_ros2_ws/install/setup.bash" ]; then
    source "$DRONE_DIR/px4_ros2_ws/install/setup.bash"
fi

# --- uXRCE-DDS Agent (mydisk1 에 설치됨) ---
export PATH="$DRONE_DIR/opt/bin:$PATH"
export LD_LIBRARY_PATH="$DRONE_DIR/opt/lib:${LD_LIBRARY_PATH:-}"

# --- Pixhawk 펌웨어 빌드용 arm 크로스 컴파일러 ---
# ubuntu.sh 가 ~/.profile 에만 등록해서 재로그인 전에는 PATH 에 안 잡힙니다.
ARM_TOOLCHAIN=/opt/gcc-arm-none-eabi-9-2020-q2-update/bin
if [ -d "$ARM_TOOLCHAIN" ] && [[ ":$PATH:" != *":$ARM_TOOLCHAIN:"* ]]; then
    export PATH="$ARM_TOOLCHAIN:$PATH"
fi

# --- Gazebo 기본 경로 (반드시 PX4 경로보다 먼저) ---
# 이걸 건너뛰고 PX4 경로만 export 하면 GAZEBO_RESOURCE_PATH 에서
# /usr/share/gazebo-11 이 빠집니다. 그러면 gzclient 가 셰이더 라이브러리
# (media/rtshaderlib)를 못 찾아 "Failed to initialize scene" 후
# boost shared_ptr assertion 으로 abort 합니다.
# gzserver 는 렌더링을 안 해서 멀쩡히 돌기 때문에, 증상이
# "시뮬레이션은 도는데 Gazebo 창만 안 뜸" 으로 나타납니다.
if [ -f /usr/share/gazebo/setup.sh ]; then
    source /usr/share/gazebo/setup.sh
fi

# --- PX4 + Gazebo Classic ---
export PX4_DIR="$DRONE_DIR/PX4-Autopilot"
SITL_GZ="$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
if [ -d "$SITL_GZ" ]; then
    export GAZEBO_MODEL_PATH="$SITL_GZ/models:${GAZEBO_MODEL_PATH:-}"
    export GAZEBO_RESOURCE_PATH="$SITL_GZ/worlds:${GAZEBO_RESOURCE_PATH:-}"
    export GAZEBO_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/build_gazebo-classic:${GAZEBO_PLUGIN_PATH:-}"
fi

# --- 프로젝트 자체 Gazebo 모델 (반드시 PX4 경로보다 뒤에 = 우선순위는 앞) ---
# models/rplidar 가 PX4 의 동명 모델을 가립니다(shadow). PX4 원본은 ROS 1 전용
# 플러그인(libgazebo_ros_laser.so)을 참조해서 ROS 2 에서는 /scan 이 안 나옵니다.
# 이 export 를 위쪽 PX4 블록보다 먼저 두면 우선순위가 뒤집혀서 원본이 잡힙니다.
if [ -d "$DRONE_DIR/models" ]; then
    export GAZEBO_MODEL_PATH="$DRONE_DIR/models:${GAZEBO_MODEL_PATH:-}"
fi

# --- Gazebo Sim (gz) 경로 ---
GZ_PX4_MODELS="$PX4_DIR/Tools/simulation/gz/models"
if [ ! -d "$GZ_PX4_MODELS" ] && [ -d "$HOME/PX4-Autopilot/Tools/simulation/gz/models" ]; then
    GZ_PX4_MODELS="$HOME/PX4-Autopilot/Tools/simulation/gz/models"
fi
if [ -d "$GZ_PX4_MODELS" ]; then
    export GZ_SIM_RESOURCE_PATH="$GZ_PX4_MODELS:$HOME/.gz/models:${GZ_SIM_RESOURCE_PATH:-}"
fi

# Intel 내장 GPU 라 Gazebo 렌더링이 무겁습니다. 그림자를 끄면 체감상 훨씬 부드럽습니다.
export SVGA_VGPU10=0

echo "[drone env] ROS_DISTRO=$ROS_DISTRO | PX4=$PX4_DIR"

