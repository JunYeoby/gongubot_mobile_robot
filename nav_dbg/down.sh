#!/bin/bash
trap "" INT   # 끄는 도중 Ctrl+C 다시 눌러도 처음부터 다시 하지 않음
# up.sh 로 켠 것 끄기: 화면 → Nav2 → 도킹 순서 (Ctrl+C 와 같은 신호), 기록 폴더 이름 보여줌
G=~/vicpinky_ws/src/vicpinky_voice/nav_dbg
[ -f $G/.pids ] || { echo "켜진 것 없음"; exit 0; }
for n in hmi nav docking; do
  p=$(awk -v n=$n '$1==n{print $2}' $G/.pids); [ -z "$p" ] && continue
  kill -0 -- -$p 2>/dev/null || { echo "· $n 이미 꺼짐"; continue; }
  echo "⏳ $n 끄는 중..."
  kill -INT -- -$p 2>/dev/null
  for i in $(seq 15); do kill -0 -- -$p 2>/dev/null || break; sleep 1; done
  kill -0 -- -$p 2>/dev/null && { kill -TERM -- -$p 2>/dev/null; sleep 2; kill -KILL -- -$p 2>/dev/null; }
  echo "⏹ $n 끔"
done
rm -f $G/.pids
echo "📁 기록: $(readlink $G/run_latest)  (gar 기록은 nav_dbg/<시각>_<자리>/)"
