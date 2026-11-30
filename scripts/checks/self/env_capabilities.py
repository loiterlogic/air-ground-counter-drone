"""环境能力探测：容器验证镜像刻意不含宿主 toolchain 与 Git 历史时显式跳过。

`docker/worker.Dockerfile` 的 `verify` 阶段只编译工作区源码，不携带
`toolchain/`（外部 PX4/Agent，不入库）也不保留宿主 Git 历史。依赖它们的用例在
该镜像内**无法**成立，但跳过必须是**显式且可追溯**的，不能靠收集期报错。
"""

import os
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
PX4_SRC = ROOT / 'toolchain' / 'PX4-Autopilot'
LIGHTWEIGHT = os.environ.get('AGC_LIGHTWEIGHT_VERIFY') == '1'


def require_toolchain(*relatives):
    """外部工具链资产齐全才运行；否则在轻量验证镜像内显式跳过。"""
    missing = [str(ROOT / rel) for rel in relatives if not (ROOT / rel).exists()]
    if missing:
        if LIGHTWEIGHT:
            pytest.skip('lightweight 容器未提供外部工具链：' + ', '.join(missing))
        pytest.fail('缺少工具链资产：' + ', '.join(missing))
    return ROOT


def require_git_history(path='src/agc_sim/models/target_uav/target_uav.sdf.xacro'):
    """需要仓库历史（`git show <commit>:<path>`）的用例。"""
    import subprocess
    rc = subprocess.run(['git', '-C', str(ROOT), 'log', '--oneline', '-1'],
                        capture_output=True, text=True).returncode
    has_history = rc == 0 and subprocess.run(
        ['git', '-C', str(ROOT), 'cat-file', '-e', 'HEAD'], capture_output=True).returncode == 0
    if not has_history and LIGHTWEIGHT:
        pytest.skip('lightweight 容器未保留 Git 历史，无法比对历史版本')
    return has_history
