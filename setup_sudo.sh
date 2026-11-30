#!/usr/bin/env bash
# PX4 + Gazebo Classic 11 + ROS 2 Humble 자율주행 드론 환경 설치
# sudo 권한이 필요한 단계만 모아둔 스크립트입니다.
# 실행:  bash setup_sudo.sh
set -euo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"

echo "=============================================="
echo " PX4 + Gazebo Classic 11 환경 설치"
echo " 대상: Ubuntu 22.04 / ROS 2 Humble"
echo "=============================================="
sudo -v   # 여기서 비밀번호를 한 번만 입력합니다

# ---------------------------------------------------------------
echo
echo "▶ [1/5] 루트 파티션 공간 확보"
# ---------------------------------------------------------------
echo "  - 시스템 로그 정리 (200M만 남김)"
sudo journalctl --vacuum-size=200M >/dev/null 2>&1 || true

echo "  - 비활성 snap 리비전 제거"
snap list --all 2>/dev/null | awk '/disabled/{print $1, $3}' | while read -r name rev; do
    echo "      snap remove $name (rev $rev)"
    sudo snap remove "$name" --revision="$rev" >/dev/null 2>&1 || true
done

echo "  - apt 캐시/불용 패키지 정리"
sudo apt-get autoremove -y >/dev/null
sudo apt-get clean

AVAIL_GB=$(df --output=avail -BG / | tail -1 | tr -dc '0-9')
echo "  => 루트 여유 공간: ${AVAIL_GB}G"
if [ "$AVAIL_GB" -lt 4 ]; then
    echo "  !! 경고: 4G 미만입니다. 설치가 중간에 실패할 수 있습니다."
    echo "     ~/Downloads (1.1G) 나 ~/google-chrome-stable_current_amd64.deb (134M) 를"
    echo "     정리하거나 mydisk1로 옮긴 뒤 다시 실행하세요."
    read -r -p "     그래도 계속할까요? [y/N] " ans
    [ "$ans" = "y" ] || exit 1
fi

# ---------------------------------------------------------------
echo
echo "▶ [2/5] Gazebo Classic 11 + ROS 2 연동 패키지"
# ---------------------------------------------------------------
sudo apt-get update
sudo apt-get install -y \
    gazebo libgazebo-dev \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-xacro \
    ros-humble-joint-state-publisher-gui \
    ros-humble-tf2-tools

# PX4 의 Gazebo Classic 플러그인들이 GStreamer 를 링크합니다.
# 아래 [3/5] 에서 ubuntu.sh 를 --no-sim-tools 로 돌리면 이것들이 빠지므로
# 여기서 직접 설치해야 합니다. (빠지면 sitl_gazebo-classic 의 CMake 가
# GSTREAMER_APP_LIBRARIES=NOTFOUND 로 실패합니다)
sudo apt-get install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad

# ---------------------------------------------------------------
echo
echo "▶ [3/5] PX4 빌드 의존성 (SITL + Pixhawk 크로스 컴파일러)"
# ---------------------------------------------------------------
# --no-sim-tools : Gazebo 는 위에서 ROS 저장소 버전으로 이미 설치했으므로
#                  PX4 스크립트가 OSRF 저장소 버전을 덮어쓰지 않게 막습니다.
bash "$DRONE_DIR/PX4-Autopilot/Tools/setup/ubuntu.sh" --no-sim-tools

# ---------------------------------------------------------------
echo
echo "▶ [4/5] MAVROS + GeographicLib 데이터셋 (실기체 연동용)"
# ---------------------------------------------------------------
sudo apt-get install -y \
    ros-humble-mavros ros-humble-mavros-extras ros-humble-mavros-msgs

GEO_SCRIPT=/opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
if [ -f "$GEO_SCRIPT" ]; then
    echo "  - GeographicLib 지오이드 데이터셋 설치 (수 분 소요)"
    sudo bash "$GEO_SCRIPT"
else
    echo "  !! $GEO_SCRIPT 를 찾지 못했습니다. MAVROS 설치를 확인하세요."
fi

# ---------------------------------------------------------------
echo
echo "▶ [5/5] Pixhawk USB 연결 준비"
# ---------------------------------------------------------------
sudo usermod -a -G dialout "$USER"
# ModemManager 는 Pixhawk 시리얼 포트를 가로채므로 제거합니다 (QGC 공식 권장)
sudo apt-get remove -y modemmanager >/dev/null 2>&1 || true

echo
echo "=============================================="
echo " 완료!"
echo "=============================================="
df -h / | tail -1
echo
echo " 주의: dialout 그룹 적용을 위해 '로그아웃 후 재로그인' 이 필요합니다."
echo " 다음 단계는 sudo 없이 실행하는 build_all.sh 입니다:"
echo "     bash $DRONE_DIR/build_all.sh"
