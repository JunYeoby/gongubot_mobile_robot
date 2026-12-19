#!/bin/bash
# 한 번에: go_area 출발(도킹 없이) → 8초 뒤 cmd_vel 토픽 확인 → 자동 취소 → 로그 복사
source ~/vicpinky_ws/install/setup.bash
D=~/vicpinky_ws/src/vicpinky_voice/nav_dbg; mkdir -p $D; rm -f $D/*.txt $D/ga.log
ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: ${1:-openarm}, skip_dock: true}" > $D/ga.log 2>&1 &
P=$!
echo "출발 보냄. 약 40초 뒤 자동으로 멈춥니다 (위험하면 비상정지)"
sleep 8
ros2 topic list | grep -i cmd_vel > $D/topics.txt
for t in $(cat $D/topics.txt); do
  echo "== $t" >> $D/hz.txt
  timeout 3 ros2 topic hz $t >> $D/hz.txt 2>&1
done
timeout 3 ros2 topic echo /cmd_vel --once > $D/cmd_vel_once.txt 2>&1
ros2 topic info -v /cmd_vel > $D/cmd_vel_info.txt 2>&1
kill -INT $P; sleep 3
cp $(ls -t ~/.ros/log/controller_server_*.log ~/.ros/log/bt_navigator_*.log | head -2) $D/
echo "끝. 다 저장했습니다"
