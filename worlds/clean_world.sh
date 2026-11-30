#!/usr/bin/env bash
# Gazebo 의 "Save World As" 로 저장한 월드에서 런타임 잔재를 걷어냅니다.
#
#   bash worlds/clean_world.sh                    # worlds/my.world 정리
#   bash worlds/clean_world.sh worlds/other.world
#
# 지우는 것:
#   1. 기체 모델(iris 등) — PX4 가 실행 시 따로 스폰하므로 월드에 있으면
#      드론이 두 대 뜨거나 이름 충돌로 스폰이 실패합니다.
#   2. <state> 블록 — Gazebo 가 저장 시점의 포즈를 박아넣는 것. 남아 있으면
#      다음 실행 때 물체가 저장 당시 위치/기울기로 고정됩니다.
#
# 원본은 .bak 으로 백업합니다.
# -u 미사용: CLAUDE.md "이 환경의 함정" 2번 참고.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WORLD=${1:-"$SCRIPT_DIR/my.world"}

if [ ! -f "$WORLD" ]; then
    echo "!! 월드 파일이 없습니다: $WORLD" >&2
    exit 1
fi

cp -f "$WORLD" "$WORLD.bak"

python3 - "$WORLD" <<'PY'
import re
import sys
import xml.etree.ElementTree as ET

path = sys.argv[1]

# PX4 가 런타임에 스폰하는 기체 이름들. 접두사로 판정합니다.
VEHICLE_PREFIXES = ('iris', 'plane', 'standard_vtol', 'typhoon', 'rover', 'r1_rover', 'tailsitter')

tree = ET.parse(path)
root = tree.getroot()

world = root.find('world')
if world is None:
    print('  (world 엘리먼트 없음 — 건드리지 않음)')
    sys.exit(0)

removed_models = []
for model in list(world.findall('model')):
    name = (model.get('name') or '').lower()
    if name.startswith(VEHICLE_PREFIXES):
        world.remove(model)
        removed_models.append(model.get('name'))

removed_states = 0
for state in list(world.findall('state')):
    world.remove(state)
    removed_states += 1

if not removed_models and not removed_states:
    print('  정리할 것 없음 — 이미 깨끗합니다.')
    sys.exit(0)

ET.indent(tree, space='  ')
tree.write(path, encoding='unicode', xml_declaration=False)

# ET 는 <?xml ...?> 선언을 빼먹으므로 다시 붙입니다.
body = open(path, encoding='utf-8').read()
if not body.lstrip().startswith('<?xml'):
    open(path, 'w', encoding='utf-8').write('<?xml version="1.0" ?>\n' + body.lstrip())

for n in removed_models:
    print(f'  - 기체 모델 제거: {n}')
if removed_states:
    print(f'  - <state> 블록 제거: {removed_states}개')
PY

echo "정리 완료: $WORLD  (원본: $WORLD.bak)"
