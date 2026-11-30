#!/usr/bin/env bash
# PX4 SITL(Gazebo Classic) + uXRCE-DDS Agent 를 한 번에 띄웁니다.
#   bash run_sim.sh                      # iris + worlds/my.world (기본)
#   bash run_sim.sh iris_depth_camera    # 다른 기체
#   PX4_SITL_WORLD=empty bash run_sim.sh # PX4 기본 월드로
#   PX4_SITL_WORLD=/abs/path/x.world bash run_sim.sh
#
# 월드를 안 넘기면 worlds/my.world 로 뜹니다. 예전에는 항상 PX4 기본
# empty.world 로 떠서, 커스텀 월드 작업이 "날아간 것처럼" 보였습니다.
#
# -u 미사용: ROS 의 setup.bash 가 미정의 변수를 참조하기 때문입니다.
set -eo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
VEHICLE=${1:-x500_depth}
if [[ "$VEHICLE" == "iris" ]]; then
    VEHICLE="x500"
elif [[ "$VEHICLE" == "iris_depth_camera" ]]; then
    VEHICLE="x500_depth"
fi

source "$DRONE_DIR/setup_env.sh"

# 남아 있는 시뮬 프로세스를 모두 정리합니다.
kill_sim_procs() {
    pkill -x px4 2>/dev/null || true
    pkill -x MicroXRCEAgent 2>/dev/null || true
    pkill -f 'gz sim' 2>/dev/null || true
    pkill -f 'parameter_bridge' 2>/dev/null || true
    pkill -x gzserver 2>/dev/null || true
    pkill -x gzclient 2>/dev/null || true
}

cleanup() {
    echo
    echo "[run_sim] 정리 중..."
    kill_sim_procs
}
trap cleanup EXIT INT TERM

echo "▶ 이전 실행 정리"
kill_sim_procs
sleep 2

echo "▶ uXRCE-DDS Agent 기동 (UDP 8888)"
MicroXRCEAgent udp4 -p 8888 > "$DRONE_DIR/agent.log" 2>&1 &
AGENT_PID=$!
sleep 2
if ! kill -0 "$AGENT_PID" 2>/dev/null; then
    echo "!! Agent 기동 실패. $DRONE_DIR/agent.log 를 확인하세요."
    exit 1
fi
echo "   PID=$AGENT_PID (로그: $DRONE_DIR/agent.log)"

echo "▶ PX4 SITL + Gazebo Sim 기동"
echo "   기체: $VEHICLE"
echo "   종료하려면 이 터미널에서 Ctrl+C"

PX4_DIR="${PX4_DIR:-$DRONE_DIR/PX4-Autopilot}"
if [ ! -d "$PX4_DIR" ] && [ -d "$HOME/PX4-Autopilot" ]; then
    PX4_DIR="$HOME/PX4-Autopilot"
fi
export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$HOME/.gz/models"

cd "$PX4_DIR"
make px4_sitl "gz_${VEHICLE}"

