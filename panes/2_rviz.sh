#!/usr/bin/env bash
# 우상단 칸 — RViz2 시각화 (시뮬레이터가 준비되면 자동 기동)
DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "$DRONE_DIR/setup_env.sh" >/dev/null 2>&1

printf '\033]0;2. RViz2\007'
echo "┌────────────────────────────────────────┐"
echo "│  2. RViz2  (시각화)                    │"
echo "└────────────────────────────────────────┘"
echo
echo "  시뮬레이터가 뜨기를 기다리는 중..."

# PX4 가 토픽을 올릴 때까지 대기. 최대 90초.
for i in $(seq 1 45); do
    if ros2 topic list 2>/dev/null | grep -q '/fmu/out/vehicle_status'; then
        echo "  ✓ PX4 연결 확인 — RViz2 를 띄웁니다"
        echo
        ros2 launch drone_control bringup.launch.py
        break
    fi
    sleep 2
done

if ! ros2 topic list 2>/dev/null | grep -q '/fmu/out/vehicle_status'; then
    echo "  ✗ 시뮬레이터를 찾지 못했습니다 (90초 대기)."
    echo "    1번 칸에서 시뮬레이터가 떴는지 확인한 뒤 직접 실행하세요:"
    echo "      ros2 launch drone_control bringup.launch.py"
fi

echo
exec bash
