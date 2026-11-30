"""Resolve the PX4 toolchain and prepare private SITL working directories."""

import os
from pathlib import Path
import shutil
import tempfile


def workspace_root(value):
    return Path(value).expanduser().resolve() if value else Path.cwd()


def toolchain_root(value):
    root = workspace_root(value)
    if not (root / 'toolchain').is_dir():
        raise RuntimeError(f'找不到 {root / "toolchain"}。请设置 AGC_ROOT 或 agc_root:=<path>。')
    return root


def toolchain_paths(root):
    px4_dir = px4_source_dir(root)
    build = px4_dir / 'build' / 'px4_sitl_default'
    binary = build / 'bin' / 'px4'
    agent = Path(os.environ.get('AGC_XRCE_AGENT') or root / 'toolchain' / 'bin' / 'MicroXRCEAgent')
    missing = [str(path) for path in (binary, agent) if not path.is_file() or not os.access(path, os.X_OK)]
    if missing:
        raise RuntimeError('工具链缺失或不可执行：' + ', '.join(missing))
    return px4_dir, build, str(binary), str(agent.resolve())


def px4_source_dir(root):
    return root / 'toolchain' / 'PX4-Autopilot'


def agent_environment(binary):
    directory = Path(binary).parent
    if not (directory / 'libmicroxrcedds_agent.so').is_file():
        return {}
    previous = os.environ.get('LD_LIBRARY_PATH')
    return {'LD_LIBRARY_PATH': os.pathsep.join(part for part in (str(directory), previous) if part)}


def prepare_run_root(value, build, instances):
    """Copy boot state from the toolchain, leaving existing per-run evidence intact."""
    root = Path(value).expanduser().resolve() if value else Path(tempfile.mkdtemp(prefix='agc-px4-'))
    build = build.resolve()
    if root.is_relative_to(build):
        raise ValueError(f'PX4 运行目录必须位于共享构建目录之外：{root}')
    etc = root / 'etc'
    directories = (etc, *(root / f'instance_{index}' for index in instances))
    for directory in directories:
        if directory.is_symlink() or directory.resolve().is_relative_to(build):
            raise ValueError(f'PX4 运行目录必须是私有目录：{directory}')
    if etc.is_dir() and any(path.is_symlink() for path in etc.rglob('*')):
        raise ValueError(f'PX4 私有启动配置不能含符号链接：{etc}')
    if not etc.exists():
        shutil.copytree(build / 'etc', etc)
    for inst_dir in directories[1:]:
        inst_dir.mkdir(parents=True, exist_ok=True)
        for name in ('parameters.bson', 'parameters_backup.bson'):
            source, dest = build / name, inst_dir / name
            if dest.is_symlink():
                raise ValueError(f'PX4 参数文件不能是符号链接：{dest}')
            if source.is_file() and not dest.exists():
                shutil.copy2(source, dest)
    return root


def instance_process(binary, root, index=None):
    cwd = str(root / f'instance_{index or 0}')
    cmd = [binary]
    if index is not None:
        cmd += ['-i', str(index)]
    cmd += ['-w', cwd, '-d', '-s', 'etc/init.d-posix/rcS', str(root / 'etc')]
    return cmd, cwd


def resource_path(px4_dir):
    gz = px4_dir / 'Tools' / 'simulation' / 'gz'
    return os.pathsep.join(str(gz / path) for path in ('models', 'worlds'))


def own_model_environment(model, resources, sim_share):
    if model in ('gz_agc_x500_nadir', 'gz_agc_x500'):
        # The repository model uses the stock 4001 airframe without installing one into PX4.
        return {'GZ_SIM_RESOURCE_PATH': resources + os.pathsep + str(Path(sim_share) / 'models'),
                'PX4_SYS_AUTOSTART': '4001'}
    return {'GZ_SIM_RESOURCE_PATH': resources}
