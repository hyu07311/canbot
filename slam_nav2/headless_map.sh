#!/usr/bin/env bash
# 화면 · 인터넷 없이 키보드만으로 맵핑 (systemd 서비스 headless-map 이 부팅 때 실행). 키: w 시작, s 일시정지, q 끝/저장, x 비상중단
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
exec python3 "$D/scripts/headless_map.py"
