#!/usr/bin/env bash
# 화면 · 인터넷 없이 키보드만으로 맵핑 (systemd 서비스 headless-map 이 부팅 때 실행). 키: w 시작, s 일시정지, q 끝/저장, x 비상중단
# 라즈베리파이 고장(2026-11-26)으로 ArUco 맵핑은 사용 안 함 → HEADLESS_OFF 파일이 있으면 바로 끝남 (exit 0 = systemd 재시작 안 함)
# 다시 쓰려면 rm ~/slam_nav2/HEADLESS_OFF.  완전히 끄기: sudo systemctl disable --now headless-map
[ -f "$(dirname "$0")/HEADLESS_OFF" ] && { echo "headless-map 꺼짐 (HEADLESS_OFF)"; exit 0; }
# 부팅 직후엔 유선 IP 가 늦게 잡힐 수 있으니 최대 30초 기다린 뒤 env.sh (DDS 인터페이스 선택)
for _ in $(seq 30); do ip -4 -o addr show dev enP8p1s0 2>/dev/null | grep -q inet && break; sleep 1; done
source "$(dirname "$0")/env.sh"
echo "DDS: $ROS_LINK_MODE ($CYCLONEDDS_URI)"
D="$(cd "$(dirname "$0")" && pwd)"
exec python3 "$D/scripts/headless_map.py"
