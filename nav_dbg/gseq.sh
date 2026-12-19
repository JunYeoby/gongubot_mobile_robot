#!/bin/bash
# 동선 한 번에: gseq workspace assembly [openarm ...]   (자리:true = 그 자리는 도킹 없이 길만, 예: gseq workspace assembly:true)  — 하나씩 gar 로 가고, 앞 자리가 성공해야 다음 자리로 (실패·취소면 멈춤)
G=~/vicpinky_ws/src/vicpinky_voice/nav_dbg
[ $# -ge 1 ] || { echo "쓰는 법: gseq <자리> <자리> ..."; exit 1; }
for X in "$@"; do
  A=${X%%:*}; S=false; [ "$X" != "$A" ] && S=${X#*:}
  echo "▶ $A (도킹 건너뜀 $S)"
  bash $G/gar.sh "$A" "$S"
  L=$(ls -td $G/*_"$A" | head -1)
  if ! grep -q "SUCCEEDED" "$L/ga.log"; then echo "⛔ $A 실패·취소 → 동선 멈춤 (기록 $L)"; exit 1; fi
  echo "✅ $A 끝"
done
echo "🏁 동선 끝: $*"
