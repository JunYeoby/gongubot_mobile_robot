#!/bin/bash
# 노드 켜기 (vic1 bu 는 따로):  nup b  (= bash up.sh b)   (b = 기본 Nav2 + 문 통과, a = Smac+RPP, c = Smac+RPP + 문 통과, v = 둘 다 끔)
# 도킹(mux) → Nav2(+go_area) → 현장 화면 순서로 뒤에서 켜고, 출력은 nav_dbg/run_<시각>_<b|a|v>/ 에 저장. 끄기: bash down.sh
G=~/vicpinky_ws/src/vicpinky_voice/nav_dbg
M=${1:-b}
case $M in
  b) NAV="door_transit:=true" ;;
  a) NAV="nav:=smac" ;;
  c) NAV="nav:=smac door_transit:=true" ;;
  v) NAV="" ;;
  *) echo "b | a | c | v 중 하나"; exit 1 ;;
esac
[ -f $G/.pids ] && { echo "⛔ 이미 켜져 있음 → 먼저 bash $G/down.sh"; exit 1; }
source ~/vicpinky_ws/install/setup.bash
D=$G/run_$(date +%H%M%S)_$M; mkdir -p $D; ln -sfn $D $G/run_latest
start() {  # 이름, 명령 → 자기 프로세스 묶음으로 뒤에서 (끌 때 묶음째 Ctrl+C)
  setsid bash -c "$2" > $D/$1.log 2>&1 < /dev/null &
  echo "$1 $!" >> $G/.pids
}
echo "📁 기록: $D"
CAM=$(readlink -f /dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0 2>/dev/null)   # 12-19: 아래(도킹) 카메라를 이름으로 (허브·포트 바꾸면 video 번호가 바뀜)
[ -n "$CAM" ] || { echo "⛔ 아래 카메라(Lenovo FHD Webcam) 없음 → USB 확인"; exit 1; }
echo "📷 아래 카메라: $CAM"
start docking "ros2 launch mobile_robot_docking docking.launch.xml mux:=true video_device:=$CAM"
sleep 5
start nav "ros2 launch mobile_robot_navigation navigation.launch.xml cmd_vel_out:=/cmd_vel_nav rviz:=True $NAV"
echo -n "⏳ Nav2 · go_area 기다림"
for i in $(seq 90); do ros2 action list 2>/dev/null | grep -q "^/go_area$" && break; echo -n "."; sleep 1; done; echo
ros2 action list 2>/dev/null | grep -q "^/go_area$" || echo "⚠️ 90초 지나도 /go_area 없음 → $D/nav.log 를 Claude 에게"
start hmi "ros2 run mobile_robot_hmi hmi_node"
sleep 2
grep -h "Nav2 복구\|켤 때 위치\|door_transit\|SmacPlannerHybrid\|RegulatedPurePursuit\|먼저 돌기" $D/nav.log | head -6
grep -q . $D/hmi.log && tail -2 $D/hmi.log
echo "✅ 준비 (mode $M). 화면 http://localhost:8090 · 다른 터미널에서 gar <자리> · 끄기: 여기서 Ctrl+C"
# 여기 터미널엔 중요한 줄만 계속 보여줌 (전체는 파일). Ctrl+C → down.sh (화면 → Nav2 → 도킹 순서로 끔)
trap 'trap "" INT TERM; echo; echo "⏳ 끄는 중 — 한 번만 누르면 됨 (Nav2 는 최대 15초)"; bash $G/down.sh; exit 0' INT TERM
tail -n0 -F $D/nav.log $D/docking.log $D/hmi.log 2>/dev/null | grep --line-buffered -E "↪️|🚪|⛔|✋|📍|🌳|🏠|ERROR|FATAL|Aborting|aborted|failed|Failed|process has died|succeeded|도킹|docked"
