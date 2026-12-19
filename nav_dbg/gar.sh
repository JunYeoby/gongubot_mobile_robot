#!/bin/bash
# 실기 기록하며 go_area 실행:  gar <자리> [true]   (true = 도킹 없이 길만)
# 끝나거나 Ctrl+C 하면 nav_dbg/<시각>_<자리>/ 에 다 저장 → Claude 가 바로 읽음
source ~/vicpinky_ws/install/setup.bash
A=${1:?자리 이름 (workspace|assembly|openarm)}; S=${2:-false}
D=~/vicpinky_ws/src/vicpinky_voice/nav_dbg/$(date +%H%M%S)_$A; mkdir -p $D
T0=$(date +%s)
# 뒤에서 기록: 바퀴 명령·위치 (0.2 s 간격으로 줄임)
ros2 topic echo /cmd_vel --csv > $D/cmd_vel.csv 2>/dev/null &
B1=$!
ros2 topic echo /cmd_vel_nav --csv > $D/cmd_vel_nav.csv 2>/dev/null &
B2=$!
ros2 topic echo /amcl_pose --csv > $D/amcl_pose.csv 2>/dev/null &
B3=$!
finish() {
  kill $B1 $B2 $B3 2>/dev/null
  sleep 1
  for n in controller_server bt_navigator planner_server behavior_server go_area_server amcl; do
    f=$(ls -t ~/.ros/log/${n}_*.log 2>/dev/null | head -1)
    [ -n "$f" ] && tail -c 200000 "$f" > $D/$n.log
  done
  ros2 topic list > $D/topics.txt 2>/dev/null
  echo "시작 $(date -d @$T0 +%T), 끝 $(date +%T), 자리 $A, skip_dock $S" > $D/info.txt
  echo "📁 기록 저장: $D"
}
trap finish EXIT
trap 'echo "취소 중..."' INT
ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: $A, skip_dock: $S}" --feedback 2>&1 \
  | grep --line-buffered -v "^$\|^Feedback:\|message: ''" | tee $D/ga.log
