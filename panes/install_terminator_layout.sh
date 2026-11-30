#!/usr/bin/env bash
# 프로젝트 경로를 반영한 Terminator 레이아웃을 사용자 설정에 설치합니다.
set -euo pipefail

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
CONFIG_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/terminator"
CONFIG_FILE="$CONFIG_DIR/config"
TEMPLATE="$PROJECT_DIR/panes/terminator-layout.conf"

mkdir -p "$CONFIG_DIR"
if [ -e "$CONFIG_FILE" ]; then
    echo "이미 $CONFIG_FILE 이 있습니다. 기존 설정을 보존하기 위해 설치하지 않습니다." >&2
    echo "템플릿의 [[drone]] 블록을 복사한 뒤 __DRONE_DIR__ 를 다음 경로로 바꾸세요:" >&2
    echo "  $PROJECT_DIR" >&2
    exit 1
fi

sed "s|__DRONE_DIR__|$PROJECT_DIR|g" "$TEMPLATE" > "$CONFIG_FILE"
echo "Terminator 레이아웃 설치 완료: $CONFIG_FILE"
