#!/usr/bin/env bash
# 우하단 칸 — 토픽 모니터링 / 디버깅
DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "$DRONE_DIR/setup_env.sh" >/dev/null 2>&1

printf '\033]0;4. 모니터\007'
echo "┌────────────────────────────────────────┐"
echo "│  4. 모니터  (토픽 / 디버깅)            │"
echo "└────────────────────────────────────────┘"
echo
echo "  자주 쓰는 명령:"
echo
echo "    ros2 topic list | grep fmu        # 브리지 연결 확인"
echo "    ros2 topic hz /fmu/out/vehicle_local_position"
echo "    ros2 topic echo /fmu/out/vehicle_status"
echo "    ros2 topic echo /drone/pose"
echo "    ros2 node list"
echo "    ros2 run tf2_tools view_frames    # TF 트리 PDF 생성"
echo
echo "  연결이 의심되면 이것부터:"
echo "    ros2 topic hz /fmu/out/vehicle_local_position"
echo
echo "  ── Claude 로 디버깅 ──"
echo "    claude          # 이 칸에서 바로 실행"
echo "    CLAUDE.md 를 자동으로 읽어서 환경/함정을 파악합니다"
echo

# Claude 를 이 디렉터리에서 실행해야 CLAUDE.md 가 읽힙니다.
cd "$DRONE_DIR"
exec bash
