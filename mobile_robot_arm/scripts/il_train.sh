#!/usr/bin/env bash
# ACT 학습 (5090 서버 ~/venv/il 또는 노트북 il_ros venv). 잡기 데이터 ~/il_data/grasp_ros → ~/il_outputs/<이름>
#   시험(1~2분):  bash il_train.sh smoke
#   본 학습:      bash il_train.sh [full 스텝수]   (기본 6만, 터미널을 닫아도 계속, 노트북 절전 막음)
#   진행 보기:    tail -f ~/il_outputs/train.log
set -e
MODE=${1:-full}
STEPS=${2:-60000}                                # 12-09: 첫 학습에서 6만이 가장 좋았음
DATA=~/il_data/grasp_ros
OUT=~/il_outputs
mkdir -p "$OUT"

ARGS=(
  --dataset.repo_id=local/gongubot_grasp_ros
  --dataset.root="$DATA"
  --dataset.image_transforms.enable=true        # 밝기·색 흔들기 → 조명 바뀌어도 덜 흔들림
  --policy.type=act
  --policy.chunk_size=30                         # 2초 앞까지 계획
  --policy.n_action_steps=15                     # 1초마다 다시 계획
  --policy.device=cuda
  --policy.push_to_hub=false
  --batch_size=8
  --num_workers=4
  --wandb.enable=false
)

if [ "$MODE" = smoke ]; then
  rm -rf "$OUT/smoke"
  lerobot-train "${ARGS[@]}" --steps=200 --save_freq=200 --log_freq=50 \
    --output_dir="$OUT/smoke" --job_name=smoke
  echo "시험 학습 OK → 본 학습: bash $0"
else
  NAME=act_grasp_$(date +%m%d_%H%M)
  INH=()                                         # 노트북이면 절전 막기 (서버처럼 권한이 없으면 그냥 실행)
  if systemd-inhibit --what=sleep:idle --why=test true 2>/dev/null; then
    INH=(systemd-inhibit --what=sleep:idle:handle-lid-switch --why="ACT 학습")
  fi
  nohup "${INH[@]}" \
    lerobot-train "${ARGS[@]}" --steps=$STEPS --save_freq=10000 --log_freq=200 \
    --output_dir="$OUT/$NAME" --job_name="$NAME" > "$OUT/train.log" 2>&1 &
  echo "학습 시작: $OUT/$NAME  (진행: tail -f $OUT/train.log)"
fi
