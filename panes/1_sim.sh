#!/usr/bin/env bash
# 좌상단 칸 — Gazebo + PX4 SITL + uXRCE-DDS Agent
DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"

printf '\033]0;1. 시뮬레이터\007'
echo "┌────────────────────────────────────────┐"
echo "│  1. 시뮬레이터  (Gazebo + PX4 SITL)    │"
echo "└────────────────────────────────────────┘"
echo
echo "  기체를 바꾸려면 Ctrl+C 후:"
echo "    bash $DRONE_DIR/run_sim.sh iris_depth_camera"
echo
sleep 1
bash "$DRONE_DIR/run_sim.sh"

echo
echo "── 시뮬레이터 종료됨. 다시 띄우려면: bash $DRONE_DIR/run_sim.sh ──"
exec bash
