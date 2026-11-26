#!/usr/bin/env bash
# 화면 · 인터넷 없이 키보드만으로 맵핑 (systemd 서비스 headless-map 이 부팅 때 실행). 키: w 시작, s 일시정지, q 끝/저장, x 비상중단
# 부팅 직후엔 유선 IP 가 늦게 잡힐 수 있으니 최대 30초 기다린 뒤 env.sh (DDS 인터페이스 선택)
for _ in $(seq 30); do ip -4 -o addr show dev enP8p1s0 2>/dev/null | grep -q inet && break; sleep 1; done
source "$(dirname "$0")/env.sh"
echo "DDS: $ROS_LINK_MODE ($CYCLONEDDS_URI)"
D="$(cd "$(dirname "$0")" && pwd)"
exec python3 "$D/scripts/headless_map.py"
