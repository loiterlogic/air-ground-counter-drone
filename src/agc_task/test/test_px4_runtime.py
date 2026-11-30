import os
from pathlib import Path
import subprocess
import tempfile

import pytest

from agc_sim.px4_runtime import instance_process, prepare_run_root


def test_private_runtime_uses_distinct_workdirs_and_preserves_shared_files(tmp_path, monkeypatch):
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    build = tmp_path / 'toolchain' / 'PX4-Autopilot' / 'build' / 'px4_sitl_default'
    etc = build / 'etc' / 'init.d-posix'
    etc.mkdir(parents=True)
    shared_params = etc / 'px4-rc.params'
    shared_params.write_text('shared configuration')
    (build / 'parameters.bson').write_bytes(b'calibration')

    first = prepare_run_root('', build, (0, 1, 3))
    second = prepare_run_root('', build, (0,))
    command, cwd = instance_process('/px4', first, 1)
    assert first != second
    assert Path(cwd).parent == first
    assert command[command.index('-w') + 1] == cwd
    assert command[-1] == str(first / 'etc')
    assert (Path(cwd) / 'parameters.bson').read_bytes() == b'calibration'

    script = Path(__file__).resolve().parents[3] / 'scripts' / 'tools' / 'lock_px4_failsafe_params.sh'
    for private, expected in ((build / 'etc', 1), (first / 'etc', 0)):
        result = subprocess.run(['bash', str(script)], capture_output=True,
                                env={**os.environ, 'AGC_PX4_ETC_DIR': str(private)})
        assert result.returncode == expected, result.stderr
    assert 'SENS_EN_MAGSIM' in (first / 'etc' / 'init.d-posix' / shared_params.name).read_text()
    assert shared_params.read_text() == 'shared configuration'
    assert (build / 'parameters.bson').read_bytes() == b'calibration'

    with pytest.raises(ValueError, match='共享构建目录'):
        prepare_run_root(str(build / 'unwanted'), build, (0,))
    alias = tmp_path / 'alias'
    alias.mkdir()
    (alias / 'etc').symlink_to(build / 'etc', target_is_directory=True)
    with pytest.raises(ValueError, match='私有目录'):
        prepare_run_root(str(alias), build, (0,))
