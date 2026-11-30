#!/usr/bin/env bash
# 좌하단 칸 — 자율비행 실행 (자동 실행하지 않고 대기)
DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "$DRONE_DIR/setup_env.sh" >/dev/null 2>&1

printf '\033]0;3. 자율비행\007'
echo "┌────────────────────────────────────────┐"
echo "│  3. 자율비행  (Offboard 미션)          │"
echo "└────────────────────────────────────────┘"
echo
echo "  준비되면 실행하세요:"
echo
echo "    ros2 run drone_control offboard_depth --ros-args -p mission:=course

  또는 waypoint 기반 비행:
    ros2 run drone_control offboard_waypoint"
echo
echo "  이륙 고도 바꾸기:"
echo "    ros2 run drone_control offboard_waypoint \\"
echo "      --ros-args -p takeoff_altitude:=8.0"
echo
echo "  경로 수정: offboard_waypoint.py 의 self.waypoints"
echo "  (symlink 빌드라 재빌드 없이 바로 반영됩니다)"
echo

exec bash
