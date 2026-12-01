"""음성 명령 해석."""
import pytest

from vicpinky_voice.command_rules import parse


@pytest.mark.parametrize('text,action', [
    ('핑키야 제자리로 가', 'home'), ('홈으로 가.', 'home'), ('원래 자리로 돌아가', 'home'),
    ('대기 위치로 가', 'go'), ('됐어. 다시 돌아가.', 'done'), ('멈춰 돌아가', 'stop'),
    ('드라이버 가져와줘', 'fetch'), ('스패너 가져다줘', 'fetch'), ('이리 와', 'come'), ('받쳐줘', 'support'),
])
def test_parse(text, action):
    assert parse(text)['action'] == action
