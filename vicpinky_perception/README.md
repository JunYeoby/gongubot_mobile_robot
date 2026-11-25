# vicpinky_perception

손 든 사람 인식. 로봇 위 노트북에서 실행합니다 (영상은 노트북에서 바로 판단, 결과만 토픽으로).

## 판단 방식
1. YOLO-pose로 사람마다 코·어깨·손목 위치를 찾고, ByteTrack으로 ID를 붙여 추적
2. 점수 s = (코 높이 − 손목 높이) ÷ 어깨 너비. 양팔 중 큰 값
   - s > 0.3 이면 그 프레임은 "손 듦"
3. 최근 1초 동안 70% 이상 "손 듦"이면 확정 (순간 동작 무시)
4. 처음 확정된 사람을 대상(TARGET)으로 잡고, 화면에서 사라질 때까지 유지
5. 방향(도) = 화면 가로 위치 + 카메라 화각. 왼쪽 +, 오른쪽 −

## 단독 테스트 (ROS 없이)
```bash
ros2 run vicpinky_perception hand_raise_test --cam 0
ros2 run vicpinky_perception hand_raise_test --cam 0 --threshold 0.5   # 더 높이 들어야 인식
ros2 run vicpinky_perception hand_raise_test --cam 0 --model yolo11s-pose.pt   # 더 정확, 조금 느림
```
키: `q` 종료, `r` 대상 초기화
