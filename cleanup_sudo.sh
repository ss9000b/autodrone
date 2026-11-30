#!/usr/bin/env bash
# 루트 파티션 정리 — sudo 필요 항목
#   bash cleanup_sudo.sh
set -eo pipefail

echo "=============================================="
echo " 루트 파티션 정리"
echo "=============================================="
df -h / | tail -1
sudo -v

CURRENT_KERNEL=$(uname -r)
echo
echo "▶ [1/4] 구버전 커널 제거 (현재 사용 중: $CURRENT_KERNEL 는 유지)"
OLD_KERNELS=$(dpkg -l 'linux-image-*' 2>/dev/null \
    | awk '/^ii/{print $2}' \
    | grep -E '^linux-image-[0-9]' \
    | grep -v "$CURRENT_KERNEL" || true)

if [ -n "$OLD_KERNELS" ]; then
    echo "  제거 대상:"; echo "$OLD_KERNELS" | sed 's/^/    /'
    # shellcheck disable=SC2086
    sudo apt-get purge -y $OLD_KERNELS
    sudo apt-get autoremove --purge -y
else
    echo "  제거할 구버전 커널 없음"
fi

echo
echo "▶ [2/4] rc 상태 패키지 정리 (제거됐지만 설정 파일이 남은 것)"
RC_PKGS=$(dpkg -l 2>/dev/null | awk '$1=="rc"{print $2}' || true)
if [ -n "$RC_PKGS" ]; then
    echo "  $(echo "$RC_PKGS" | wc -l)개 정리"
    # shellcheck disable=SC2086
    sudo dpkg --purge $RC_PKGS 2>/dev/null || true
else
    echo "  없음"
fi

echo
echo "▶ [3/4] apt 캐시 정리"
sudo apt-get clean
sudo apt-get autoremove -y

echo
echo "▶ [4/4] 시스템 로그 정리 (200M 유지)"
sudo journalctl --vacuum-size=200M 2>&1 | tail -2

echo
echo "=============================================="
echo " 정리 완료"
echo "=============================================="
df -h / | tail -1
