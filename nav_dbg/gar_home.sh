#!/bin/bash
# 오픈암 도킹 + 성공하면 바로 그 자리를 home 으로 저장 (12-17 밤)
#   bash gar_home.sh   → gar openarm (기록 포함) → docked: true 면 save_area name:=home (2초 평균)
#   저장 뒤엔 빌드해야 go_area 가 새 값을 씀
G=~/vicpinky_ws/src/vicpinky_voice/nav_dbg
bash $G/gar.sh openarm
L=$(ls -td $G/*_openarm | head -1)
if grep -q "docked: true" $L/ga.log; then
  echo "🏠 도킹 성공 → 2초 가만히 두고 home 저장"
  sleep 2
  source ~/vicpinky_ws/install/setup.bash
  ros2 run mobile_robot_navigation save_area --ros-args -p name:=home 2>&1 | tee $L/save_home.log
  grep -n "home:" ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_navigation/config/areas.yaml
else
  echo "⛔ 도킹 안 됨 → home 저장 안 함 (기록: $L)"
fi
