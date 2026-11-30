from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from dep_audit import audit  # noqa: E402


def _pkg(src, name, deps='', cmake=''):
    path = src / name
    path.mkdir()
    (path / 'package.xml').write_text(f'<package><name>{name}</name>{deps}</package>')
    (path / 'CMakeLists.txt').write_text(cmake)
    return path


def test_process_dependencies_and_local_libraries_are_allowed(tmp_path):
    _pkg(tmp_path, 'agc_control', cmake='add_library(agc_control INTERFACE)')
    _pkg(tmp_path, 'agc_air', '<depend>agc_control</depend>', '''
        find_package(agc_control REQUIRED)
        add_library(agc_air_lib STATIC example.cpp)
        target_link_libraries(agc_air_node PRIVATE agc_control agc_air_lib)
        # find_package(bt_navigator)
        #[=[
        find_package(nav2_bt_navigator)
        ]=]
    ''')
    _pkg(tmp_path, 'agc_task', '<exec_depend>agc_air</exec_depend>')
    assert audit(tmp_path) == (3, [])


def test_private_links_exports_forbidden_dependency_and_cycles(tmp_path):
    _pkg(tmp_path, 'agc_air', '<exec_depend>agc_task</exec_depend>', '''
        add_library(agc_air_lib STATIC example.cpp)
        install(TARGETS agc_air_lib EXPORT air-lib)
    ''')
    _pkg(tmp_path, 'agc_task', '<depend>agc_air</depend><exec_depend>nav2_bt_navigator</exec_depend>', '''
        find_package(agc_air REQUIRED)
        ament_target_dependencies(main agc_air)
        target_link_libraries(main PRIVATE agc_air::agc_air_lib "${agc_air_LIBRARIES}")
        find_package(bt_navigator REQUIRED)
    ''')
    count, problems = audit(tmp_path)
    assert count == 2
    for text in ('不允许 <depend>', 'ament_target_dependencies → 禁止业务包依赖 agc_air',
                 '禁止链接 agc_air 内部库 agc_air_lib', 'agc_air_lib 不得安装或对外导出',
                 '未声明构建/测试依赖 bt_navigator', '禁止依赖 nav2_bt_navigator',
                 '依赖环：agc_air → agc_task → agc_air'):
        assert any(text in p for p in problems), problems


def test_test_dependency_does_not_satisfy_runtime_import(tmp_path):
    path = _pkg(tmp_path, 'agc_air', '<test_depend>rclpy</test_depend>')
    (path / 'program.py').write_text('import os, rclpy\n')
    assert audit(tmp_path) == (1, ['agc_air: Python import → 未声明依赖 rclpy'])
