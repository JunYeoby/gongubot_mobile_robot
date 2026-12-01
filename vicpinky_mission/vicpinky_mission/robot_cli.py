"""`robot` 명령: robot.launch.xml 을 켜되, 터미널에는 사건 한 줄씩만 보이게 거른다 (2026-12-01).

  ros2 run vicpinky_mission robot hand_give:=true            # 인자는 launch 그대로
  (~/.bashrc:  alias robot='ros2 run vicpinky_mission robot')

거르는 것: launch 자체 안내([INFO] [launch]…, process started / finished cleanly), 줄 앞의 [노드-번호] 꼬리표.
보이는 것: 사건(event_console), 팔 서버의 중요한 말, 경고·오류, 노드가 죽으면 한 줄.
Ctrl+C: launch 가 노드들을 끄는 동안 기다렸다가 '종료 완료' 한 줄. 끄는 중에 나는 소음은 숨김.
전부 보고 싶으면:  ros2 launch mobile_robot_bringup robot.launch.xml verbose:=true
"""
import re
import signal
import subprocess
import sys

DROP = (re.compile(r'^\[INFO\] \[launch\]'), re.compile(r'process started with pid'),
        re.compile(r'process has finished cleanly'), re.compile(r'^\[WARNING\] \[launch\]: user interrupted'))
PREFIX = re.compile(r'^\[([A-Za-z0-9_]+)-\d+\] ?')
DIED = re.compile(r'\[ERROR\] \[([A-Za-z0-9_]+)-\d+\]: process has died')


def filter_line(line, stopping=False):
    """launch 출력 한 줄 → 터미널에 보일 글자 (안 보이면 None, 테스트 가능)."""
    line = line.rstrip('\n')
    if not line.strip():
        return None
    if any(p.search(line) for p in DROP):
        return None
    m = DIED.search(line)
    if m:
        return None if stopping else f'❌ {m.group(1)} 가 꺼졌습니다 (자세한 내용: ~/.ros/log/latest)'
    if stopping:
        return None                                  # 끄는 중의 소음은 숨김 (팔 서버 말은 아래에서 살림)
    return PREFIX.sub('', line)


def keep_when_stopping(line):
    """끄는 중에도 꼭 보여야 하는 팔 서버 말 (힘 유지·끔 등)."""
    return line.startswith('[arm_server') and ('팔' in line or 'home' in line)


def main():
    cmd = ['ros2', 'launch', 'mobile_robot_bringup', 'robot.launch.xml'] + sys.argv[1:]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    state = {'stopping': False}

    def on_int(_sig, _frm):                          # Ctrl+C 는 터미널이 launch 에도 보냄 → 여기선 표시만
        if not state['stopping']:
            state['stopping'] = True
            print('\n🛑 끄는 중… (팔이 home 이 아니면 힘은 유지)', flush=True)
    signal.signal(signal.SIGINT, on_int)
    try:
        for line in p.stdout:
            if state['stopping'] and keep_when_stopping(line):
                out = PREFIX.sub('', line.rstrip('\n'))
            else:
                out = filter_line(line, state['stopping'])
            if out:
                print(out, flush=True)
    finally:
        p.wait()
        print('✅ 종료 완료', flush=True)


if __name__ == '__main__':
    main()
