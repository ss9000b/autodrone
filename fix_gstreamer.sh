#!/usr/bin/env bash
# PX4 Gazebo Classic 플러그인이 링크하는 GStreamer 개발 라이브러리 설치.
# setup_sudo.sh 에서 ubuntu.sh 를 --no-sim-tools 로 돌리는 바람에 빠졌습니다.
# (--no-sim-tools 는 Gazebo 뿐 아니라 GStreamer 개발 패키지도 함께 건너뜁니다)
set -eo pipefail

echo "=============================================="
echo " GStreamer 개발 라이브러리 설치"
echo "=============================================="
sudo -v

sudo apt-get install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad

echo
echo "=== 설치 확인 ==="
pkg-config --exists gstreamer-app-1.0 \
    && echo "  ✓ gstreamer-app-1.0 = $(pkg-config --modversion gstreamer-app-1.0)" \
    || { echo "  ✗ gstreamer-app-1.0 를 찾지 못했습니다"; exit 1; }

echo
echo "=============================================="
echo " 완료 — 이제 빌드를 재개할 수 있습니다"
echo "=============================================="
df -h / | tail -1
