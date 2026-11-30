import json
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.checks import check_coverage as gate


def header(root, name, contents='// candidate\n'):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(contents)
    return path


def test_colcon_phases_are_isolated_and_use_gtest(tmp_path, monkeypatch):
    build, test = gate.commands(tmp_path, list(gate.PACKAGES), '/usr/bin/gcc', '/usr/bin/g++')
    assert set(gate.PACKAGES) <= set(build) & set(test)
    assert build[build.index('--packages-up-to') + 1] == 'agc_air'
    assert test[test.index('--ctest-args') + 1:] == ['-L', '^gtest$', ' --no-tests=error']
    assert '--return-code-on-test-failure' in test
    flags = next(arg for arg in build if arg.startswith('-DCMAKE_CXX_FLAGS_DEBUG='))
    assert '-O0 -g --coverage' in flags
    assert '-fprofile-prefix-map=' in flags
    assert '-DCMAKE_MODULE_LINKER_FLAGS=--coverage' in build
    gate.isolated_dirs(tmp_path)
    assert all((tmp_path / p / 'COLCON_IGNORE').is_file() for p in ('build_cov', 'install_cov', 'log_cov'))
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}/install/agc_task:/opt/ros/jazzy')
    assert gate.coverage_env(tmp_path)['AMENT_PREFIX_PATH'] == '/opt/ros/jazzy'


def test_gcovr_measures_header_and_marks_not_instrumented(tmp_path):
    if not all(shutil.which(tool) for tool in ('gcc', 'g++', 'gcov', 'gcovr')):
        pytest.skip('GCC/gcovr not installed')
    selected = gate.CORE_HEADERS[0]
    body = 'inline int select(int n) {\n  if (n) {\n    return 1;\n  }\n  return 0;\n}\n'
    measured = header(tmp_path, selected, body)
    uninstrumented = selected.replace('safety_policy.hpp', 'unused.hpp')
    header(tmp_path, uninstrumented)
    control = 'agc_control/shared.hpp'
    header(tmp_path, f'src/agc_control/include/{control}', 'inline int shared() { return 0; }\n')
    installed = header(tmp_path, f'install_cov/agc_control/include/{control}',
                       'inline int shared() { return 0; }\n')
    source = tmp_path / 'main.cpp'
    source.write_text(f'#include "{installed}"\n#include "{measured}"\n'
                      'int main() { return select(shared()); }\n')
    build = gate.isolated_dirs(tmp_path) / 'agc_ground'
    build.mkdir()
    build_args, _ = gate.commands(tmp_path, ['agc_ground'], '/usr/bin/gcc', '/usr/bin/g++')
    flags = next(arg.partition('=')[2] for arg in build_args if arg.startswith('-DCMAKE_CXX_FLAGS_DEBUG='))
    subprocess.run(['g++', *shlex.split(flags), str(source), '-o', 'test'], cwd=build, check=True)
    subprocess.run([build / 'test'], cwd=build, check=True)
    cmd = gate.report_command(tmp_path, 'gcovr', 'gcov', ['agc_ground'])
    data = json.loads(subprocess.check_output(cmd, cwd=tmp_path))
    report = gate.make_report(tmp_path, data, ['agc_ground'], 99)
    assert report['uninstrumented_headers'] == [uninstrumented]
    assert 0 < report['line_covered'] < report['line_total']
    assert 0 < report['branch_covered'] < report['branch_total']
    assert report['warnings'] and selected in report['warnings'][0]
    assert 'unknown executable-line denominator' in report['limitations']
