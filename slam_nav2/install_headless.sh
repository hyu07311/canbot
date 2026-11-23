#!/usr/bin/env bash
# 한 번만 실행: sudo ~/slam_nav2/install_headless.sh   → 부팅하면 자동으로 키보드 대기 (w 누르면 시작)
# 끄기: sudo systemctl disable --now headless-map
set -e
[ "$(id -u)" = 0 ] || { echo "sudo 로 실행하세요: sudo $0"; exit 1; }
D="$(cd "$(dirname "$0")" && pwd)"
cp "$D/headless-map.service" /etc/systemd/system/headless-map.service
systemctl daemon-reload
systemctl enable --now headless-map
sleep 2
systemctl --no-pager status headless-map | head -12
echo "설치 완료. 진행 로그: tail -f ~/slam_nav2/logs/\$(ls ~/slam_nav2/logs | tail -1)/headless.log"
