"""다른 모듈의 함수를 부르는데 그 함수가 없어진 경우 (정리하다 지운 load_calib 같은) 를 미리 잡는다."""
import ast
import importlib
import pathlib

PKG = pathlib.Path(__file__).parent.parent / 'mobile_robot_mission' / 'mobile_robot_mission'


def test_module_attributes_exist():
    missing = []
    for f in PKG.glob('*.py'):
        tree = ast.parse(f.read_text())
        mods = {}
        for n in ast.walk(tree):
            if isinstance(n, ast.ImportFrom) and n.level == 1 and n.module is None:
                for al in n.names:
                    mods[al.asname or al.name] = f'mobile_robot_mission.{al.name}'
        for n in ast.walk(tree):
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in mods:
                m = importlib.import_module(mods[n.value.id])
                if not hasattr(m, n.attr):
                    missing.append(f'{f.name}: {n.value.id}.{n.attr}')
    assert not missing, missing
