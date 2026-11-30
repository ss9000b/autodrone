#!/usr/bin/env bash
# 라즈베리파이 4 배포용 압축 생성 스크립트 (PC에서 실행)
# x86_64 빌드 결과물(build, install, opt) 및 대용량 시뮬레이터(PX4-Autopilot)를 제외하고
# 라즈베리파이에 꼭 필요한 순수 소스 코드만 압축합니다.
set -eo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_NAME="$(basename "$DRONE_DIR")"
OUTPUT_FILE="$DRONE_DIR/drone_pi_deploy.tar.gz"

echo "▶ 라즈베리파이용 배포 압축 파일 생성 중..."
cd "$DRONE_DIR/.."

tar --exclude="$REPO_NAME/.git" \
    --exclude="$REPO_NAME/drone_pi_deploy.tar.gz" \
    --exclude="$REPO_NAME/PX4-Autopilot" \
    --exclude="$REPO_NAME/opt" \
    --exclude="$REPO_NAME/px4_ros2_ws/build" \
    --exclude="$REPO_NAME/px4_ros2_ws/install" \
    --exclude="$REPO_NAME/px4_ros2_ws/log" \
    --exclude="$REPO_NAME/Micro-XRCE-DDS-Agent/build" \
    --exclude="$REPO_NAME/cache" \
    --exclude="$REPO_NAME/*.log" \
    -czvf "$OUTPUT_FILE" "$REPO_NAME/"

echo
echo "✓ 생성 완료: $OUTPUT_FILE"
ls -lh "$OUTPUT_FILE"
