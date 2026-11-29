#!/usr/bin/env bash
# 바탕화면에서 실행: 터틀봇 실제 시연 시작 (~/nav2_start 를 실행)
#   더블클릭(실행 허용 필요) 또는 터미널에서:  ~/Desktop/nav2_start.sh
#   다른 모드: ~/Desktop/nav2_start.sh drive | sim | list | 단계이름...
source ~/slam_nav2/env.sh >/dev/null 2>&1
if [ -t 0 ]; then
  exec ~/nav2_start "$@"
else   # 터미널 없이 실행(더블클릭)되면 터미널 창을 열어서 실행
  exec gnome-terminal --title=nav2_start -- bash -c "$HOME/nav2_start $*; echo; read -p '끝. Enter 로 창 닫기'"
fi
