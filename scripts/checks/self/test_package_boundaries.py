import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.checks import check_package_boundaries as gate


def test_colcon_roster_and_real_repo():
    if not shutil.which('colcon'):
        pytest.skip('colcon not installed')
    assert gate.check(ROOT) == []


def test_boundary_rejects_private_links_new_utility_users_and_cycles(tmp_path, monkeypatch):
    roster = {}
    for package in gate.PACKAGES:
        directory = tmp_path / 'src' / package
        directory.mkdir(parents=True)
        roster[package] = directory
        dependency = {
            'agc_task': '<exec_depend>agc_air</exec_depend>',
            'agc_air': '<exec_depend>agc_task</exec_depend>',
            'agc_perception': '<depend>agc_control</depend>',
        }.get(package, '')
        (directory / 'package.xml').write_text(f'<package><name>{package}</name>{dependency}</package>')
    (roster['agc_air'] / 'CMakeLists.txt').write_text('add_library(agc_air_lib STATIC sample.cpp)\n')
    (roster['agc_task'] / 'CMakeLists.txt').write_text('''
        set(DEPS)
        list(APPEND DEPS "libagc_air_lib.so")
        target_link_libraries(task_manager PRIVATE "$<LINK_ONLY:${DEPS}>")
        ament_target_dependencies(new_target agc_control)
        ament_target_dependencies(task_manager agc_control)
    ''')
    monkeypatch.setattr(gate, 'colcon_roster', lambda _: roster)
    problems = gate.check(tmp_path)
    assert any('task_manager) → 禁止链接内部库 agc_air_lib' in error for error in problems)
    assert any('new_target) → 禁止依赖 agc_control' in error for error in problems)
    assert not any('task_manager) → 禁止依赖 agc_control' in error for error in problems)
    assert any('依赖环：agc_air → agc_task → agc_air' in error for error in problems)
    del roster['px4_msgs']
    assert gate.check(tmp_path) == ['colcon 未发现规定包 px4_msgs']
