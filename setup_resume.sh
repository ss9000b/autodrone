#!/usr/bin/env bash
# setup_sudo.sh 가 [3/5] pip 오류로 중단돼서, 3~5단계만 재개하는 스크립트입니다.
# (requirements.txt 의 'matplotlib>=3.0.*' 문법 오류는 수정 완료)
set -euo pipefail

DRONE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"

echo "=============================================="
echo " 설치 재개 — [3/5] 부터"
echo "=============================================="
sudo -v

# ---------------------------------------------------------------
# conda 비활성화 (중요)
# ---------------------------------------------------------------
# .bashrc 가 conda base 를 자동 활성화해 python3 가 miniconda 3.13 을 가리킵니다.
# 그대로 두면 PX4 의존성이 ROS 2 가 쓰지 않는 인터프리터에 설치됩니다.
while [ -n "${CONDA_DEFAULT_ENV:-}" ]; do
    conda deactivate 2>/dev/null || break
done
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v '/miniconda3' | paste -sd: -)
export PATH

echo "  python3 = $(command -v python3)  ($(python3 --version 2>&1))"
if [ "$(command -v python3)" != "/usr/bin/python3" ]; then
    echo "  !! python3 가 시스템 파이썬이 아닙니다. 중단합니다."
    exit 1
fi

# ---------------------------------------------------------------
echo
echo "▶ [3/5] PX4 빌드 의존성 (SITL + Pixhawk 크로스 컴파일러)"
# ---------------------------------------------------------------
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
    echo "  !! $GEO_SCRIPT 를 찾지 못했습니다."
fi

# ---------------------------------------------------------------
echo
echo "▶ [5/5] Pixhawk USB 연결 준비"
# ---------------------------------------------------------------
sudo usermod -a -G dialout "$USER"
sudo apt-get remove -y modemmanager >/dev/null 2>&1 || true

echo
echo "=============================================="
echo " 완료!"
echo "=============================================="
df -h / | tail -1
echo
echo " 주의: dialout 그룹 적용을 위해 '로그아웃 후 재로그인' 이 필요합니다."
echo " 다음 단계:  bash $DRONE_DIR/build_all.sh"
