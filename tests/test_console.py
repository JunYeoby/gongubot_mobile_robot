"""터미널 한 줄 사건: 거르기·사건 문장."""
import json
import sys
import types

from vicpinky_mission import robot_cli as rc


def test_robot_cli_drops_launch_noise_and_prefix():
    assert rc.filter_line('[INFO] [launch]: All log files can be found below /x\n') is None
    assert rc.filter_line('[INFO] [mission_node-6]: process started with pid [1]\n') is None
    assert rc.filter_line('[INFO] [tts_node-4]: process has finished cleanly [pid 2]\n') is None
    assert rc.filter_line('[event_console-1] 17:55:40  🎤 "이리 와" → 손 든 분께 가기\n') == '17:55:40  🎤 "이리 와" → 손 든 분께 가기'
    died = "[ERROR] [mission_node-6]: process has died [pid 3, exit code 1, cmd 'x']"
    assert rc.filter_line(died).startswith('❌ mission_node')
    assert rc.filter_line(died, stopping=True) is None              # 끄는 중엔 숨김
    assert rc.filter_line('[approach_node-10] Traceback (most recent call last):', stopping=True) is None
    assert rc.keep_when_stopping('[arm_server-1] 팔이 home 이 아니라서 힘을 유지합니다')


def test_event_console_helpers():
    sys.modules.setdefault('rcl_interfaces', types.ModuleType('rcl_interfaces'))
    msg = types.ModuleType('rcl_interfaces.msg')
    msg.Log = type('Log', (), {'DEBUG': 10, 'INFO': 20, 'WARN': 30, 'ERROR': 40, 'FATAL': 50})
    sys.modules['rcl_interfaces.msg'] = msg
    from vicpinky_mission import event_console as ec
    assert ec.parse_event(json.dumps({'icon': '🦾', 'text': '팔 연결됨'})) == ('🦾', '팔 연결됨')
    assert ec.parse_event('그냥 글자') == ('•', '그냥 글자')
    assert ec.rosout_line(20, 'x', 'info') is None
    assert ec.rosout_line(30, 'stt_node', '마이크') == ('⚠️', '[stt_node] 마이크')
    assert ec.rosout_line(40, 'arm', '에러')[0] == '❌'
    d = ec.Dedup(5.0)
    assert d.ok('a', 0.0) and not d.ok('a', 3.0) and d.ok('a', 9.0)
