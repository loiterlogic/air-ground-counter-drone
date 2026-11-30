#!/usr/bin/env python3
"""只读核查 toolchain/README.md 中的 agc_toolchain_pins YAML 段。

--mode source：构建前核查入库兼容头、补丁、Git 源及子模块、系统 DDS/fmt/spdlog。
--mode full（默认）：宿主机核查，再检查预编产物、sysroot 与离线 debs。
--runtime-only：检查 worker apt 锁，无需工具链源码或构建树。
--pin-hash：输出 YAML 段与入库补丁、兼容头的组合 SHA-256。
核查输出 JSON（stdout，也可 --out 落盘），存在 FAIL 时退出 1。
"""

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]

README_REL = os.path.join('toolchain', 'README.md')
DEBS_REL = os.path.join('toolchain', 'localdeps', 'debs')
SYSROOT_SPDLOG_REL = os.path.join('toolchain', 'localdeps', 'sysroot', 'usr', 'include',
                                  'spdlog', 'version.h')
SYSROOT_FMT_REL = os.path.join('toolchain', 'localdeps', 'sysroot', 'usr', 'include',
                               'fmt', 'core.h')

# 期望的 dpkg 包名（README 记录值须为实测版本号前缀）。
DDS_PKG = {
    'ros_fastrtps': 'ros-jazzy-fastrtps',
    'ros_fastcdr': 'ros-jazzy-fastcdr',
    'host_spdlog': 'libspdlog-dev',
    'host_fmt': 'libfmt-dev',
}

FENCED_YAML = re.compile(r'```yaml\n(.*?)```', re.DOTALL)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def _run(cmd, cwd=None, *, strip=True):
    """返回 (returncode, stdout)，可保留 Git 状态的前导空格。"""
    if cmd[0] == 'git':
        cmd = ['git', '--no-optional-locks', *cmd[1:]]
    try:
        r = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        out = r.stdout.decode('utf-8', 'replace')
        return r.returncode, out.strip() if strip else out
    except OSError:
        return 127, ''


def _check(checks, name, status, expected=None, actual=None, reason=''):
    checks.append({
        'check': name,
        'status': status,
        'expected': expected,
        'actual': actual,
        'reason': reason,
    })


def _pins_block(readme_text):
    blocks = [block for block in FENCED_YAML.findall(readme_text)
              if re.search(r'^agc_toolchain_pins\s*:', block, re.MULTILINE)]
    if len(blocks) != 1:
        raise ValueError('README 中须有唯一的 agc_toolchain_pins YAML 块')
    return blocks[0]


def extract_pins(readme_text):
    return yaml.safe_load(_pins_block(readme_text))


def read_pins(root):
    return extract_pins((Path(root) / README_REL).read_text(encoding='utf-8'))['agc_toolchain_pins']


def project_path(root, rel):
    """Only accept relative paths that resolve within the declared project root."""
    root = Path(root).resolve()
    path = Path(rel)
    if not path.parts or path.is_absolute() or '..' in path.parts:
        raise ValueError(f'非法的相对路径：{rel!r}')
    target = root / path
    try:
        resolved = target.resolve()
    except RuntimeError as exc:
        raise ValueError(f'路径不可解析：{rel!r}') from exc
    if not resolved.is_relative_to(root):
        raise ValueError(f'路径越过项目根：{rel!r}')
    return target


def pin_hash(root):
    """Fingerprint the verbatim pin block and the named patch/header bytes, not host outputs."""
    block = _pins_block((Path(root) / README_REL).read_text(encoding='utf-8'))
    pins = yaml.safe_load(block)['agc_toolchain_pins']
    inputs = pins['local_patches'] + pins['source_artifacts']
    records = [('', hashlib.sha256(block.encode('utf-8')).hexdigest())]
    for item in sorted(inputs, key=lambda value: value['path']):
        records.append((item['path'], sha256_file(project_path(root, item['path']))))
    return hashlib.sha256(json.dumps(records, separators=(',', ':')).encode('utf-8')).hexdigest()


def check_artifacts(pins, checks, root, *, key='artifacts'):
    for art in pins.get(key) or []:
        rel = art['path']
        exp = art['sha256']
        abspath = project_path(root, rel)
        if not os.path.isfile(abspath):
            _check(checks, 'artifact:%s' % rel, 'FAIL', exp, None, 'missing')
            continue
        got = sha256_file(abspath)
        if got == exp:
            _check(checks, 'artifact:%s' % rel, 'PASS', exp, got, '')
        else:
            _check(checks, 'artifact:%s' % rel, 'FAIL', exp, got, 'sha256_mismatch')


def check_git_repos(pins, checks, root, *, strict=False):
    for repo in pins.get('git_repos') or []:
        rid = repo.get('id', repo.get('path'))
        path = project_path(root, repo['path'])
        rc, top = _run(['git', '-C', path, 'rev-parse', '--show-toplevel'])
        if rc != 0 or Path(top).resolve() != path.resolve():
            _check(checks, 'git:%s' % rid, 'FAIL', repo.get('head'), None, 'missing')
            continue
        # HEAD
        _, head = _run(['git', '-C', path, 'rev-parse', 'HEAD'])
        if head == repo.get('head'):
            _check(checks, 'git:%s:head' % rid, 'PASS', repo.get('head'), head, '')
        else:
            _check(checks, 'git:%s:head' % rid, 'FAIL', repo.get('head'), head or None,
                   'head_mismatch')
        # tag
        _, desc = _run(['git', '-C', path, 'describe', '--tags', '--exact-match'])
        if desc != repo.get('tag'):
            _, points = _run(['git', '-C', path, 'tag', '--points-at', 'HEAD'])
            tags = points.split('\n') if points else []
            desc = repo.get('tag') if repo.get('tag') in tags else (points or None)
        if desc == repo.get('tag'):
            _check(checks, 'git:%s:tag' % rid, 'PASS', repo.get('tag'), desc, '')
        else:
            _check(checks, 'git:%s:tag' % rid, 'FAIL', repo.get('tag'), desc,
                   'tag_mismatch')
        # submodules（`git submodule status` 首字符是状态标记：空格=已初始化，`-`=未初始化）
        for sm_path, sm_sha in (repo.get('submodules') or {}).items():
            name = 'submodule:%s' % sm_path
            sm_path_abs = project_path(path, sm_path)
            options = ['--recursive'] if strict else []
            rc, raw = _run(['git', '-C', path, 'submodule', 'status', *options, '--', sm_path],
                           strip=False)
            lines = raw.splitlines()
            m = re.match(r'^([ \-+U])([0-9a-f]{40})\s', lines[0]) if lines else None
            if rc or not m:
                _check(checks, name, 'FAIL', sm_sha, None, 'missing')
                continue
            marker, got = m.group(1), m.group(2)
            if marker == '-':
                _check(checks, name, 'FAIL', sm_sha, got, 'not_initialized')
            elif got != sm_sha:
                _check(checks, name, 'FAIL', sm_sha, got, 'sha_mismatch')
            elif marker != ' ':
                _check(checks, name, 'FAIL', sm_sha, got,
                       'submodule_marker_%s' % marker)
            else:
                _check(checks, name, 'PASS', sm_sha, got, '')

            # 子模块内已跟踪文件被改动同样属于未登记 dirty，不能只看 commit。
            if strict:
                nested_bad = [line for line in lines[1:] if not line.startswith(' ')]
                _check(checks, name + ':nested', 'FAIL' if nested_bad else 'PASS', 'clean',
                       nested_bad or 'clean', 'nested_submodule_mismatch' if nested_bad else '')
            untracked = 'normal' if strict else 'no'
            rc_content, dirty = _run(['git', '-C', sm_path_abs, 'status', '--porcelain',
                                      f'--untracked-files={untracked}', '--ignore-submodules=none'])
            name_dirty = '%s:content' % name
            if rc_content != 0:
                _check(checks, name_dirty, 'FAIL', 'clean', None, 'submodule_unavailable')
            elif dirty:
                _check(checks, name_dirty, 'FAIL', 'clean', dirty, 'submodule_dirty')
            else:
                _check(checks, name_dirty, 'PASS', 'clean', 'clean', '')


def check_local_patches(pins, checks, root):
    """校验本地补丁：补丁哈希、基准可应用、当前源码=基准+补丁、无额外 dirty。

 活动外部树只读；负例由调用方在临时夹具中构造。
    """
    patches = pins.get('local_patches') or []
    if not patches:
        return
    repos = {r.get('id', r.get('path')): r for r in (pins.get('git_repos') or [])}

    for patch in patches:
        pid = patch.get('id', patch.get('path'))
        rel = patch.get('path')
        prefix = 'patch:%s' % pid
        if not rel:
            _check(checks, prefix + ':path', 'FAIL', 'path', None, 'missing_path')
            continue

        patch_path = project_path(root, rel)
        if not os.path.isfile(patch_path):
            _check(checks, prefix + ':sha256', 'FAIL', patch.get('sha256'), None, 'missing')
            continue
        got = sha256_file(patch_path)
        if got == patch.get('sha256'):
            _check(checks, prefix + ':sha256', 'PASS', patch.get('sha256'), got, '')
        else:
            _check(checks, prefix + ':sha256', 'FAIL', patch.get('sha256'), got,
                   'sha256_mismatch')

        repo = repos.get(patch.get('repo'))
        if repo is None:
            _check(checks, prefix + ':repo', 'FAIL', patch.get('repo'), None, 'unknown_repo')
            continue
        repo_path = project_path(root, repo['path'])
        if not os.path.isdir(repo_path):
            _check(checks, prefix + ':repo', 'FAIL', repo['path'], None, 'missing_repo')
            continue
        _check(checks, prefix + ':repo', 'PASS', repo['path'], repo['path'], '')

        source_files = patch.get('source_files') or {}
        if not source_files:
            _check(checks, prefix + ':source_files', 'FAIL', 'non-empty', None,
                   'missing_source_files')
        for sf, exp in source_files.items():
            name = '%s:source:%s' % (prefix, sf)
            sf_path = project_path(repo_path, sf)
            if not os.path.isfile(sf_path):
                _check(checks, name, 'FAIL', exp, None, 'missing')
                continue
            got = sha256_file(sf_path)
            if got == exp:
                _check(checks, name, 'PASS', exp, got, '')
            else:
                _check(checks, name, 'FAIL', exp, got, 'sha256_mismatch')

        # 补丁必须能应用到基准（--cached 只看 index = HEAD，不受工作区脏影响）
        rc, out = _run(['git', '-C', repo_path, 'apply', '--check', '--cached', patch_path])
        if rc == 0:
            _check(checks, prefix + ':applies_to_baseline', 'PASS', 'clean', 'clean', '')
        else:
            _check(checks, prefix + ':applies_to_baseline', 'FAIL', 'clean', None,
                   'apply_check_failed: %s' % out)

        # 当前工作区必须恰好是“基准 + 补丁”：反向应用应干净通过
        rc, out = _run(['git', '-C', repo_path, 'apply', '--check', '--reverse', patch_path])
        if rc == 0:
            _check(checks, prefix + ':worktree_equals_baseline_plus_patch', 'PASS',
                   'clean', 'clean', '')
        else:
            _check(checks, prefix + ':worktree_equals_baseline_plus_patch', 'FAIL',
                   'clean', None, 'reverse_apply_failed: %s' % out)

        # NUL records cannot be mangled by names containing quotes, ' -> ' or newlines.
        # Do not permit staging, renames or file type changes even on patched paths.
        rc, out = _run(['git', '-C', repo_path, 'status', '--porcelain=v1', '-z',
                        '--no-renames', '--untracked-files=normal', '--ignore-submodules=none'],
                       strip=False)
        if rc:
            _check(checks, prefix + ':extra_dirty', 'FAIL', 'clean', None, 'status_failed')
        else:
            extras = [record for record in out.split('\0') if record and
                      (record[:3] != ' M ' or record[3:] not in source_files)]
            _check(checks, prefix + ':extra_dirty', 'FAIL' if extras else 'PASS', 'none',
                   extras or 'none', 'unregistered_changes' if extras else '')


def _dpkg_version(pkg):
    rc, out = _run(['dpkg-query', '-W', '-f=${Version}', pkg])
    if rc == 0 and out:
        return out
    return None


def check_dds_versions(pins, checks, root, *, source=False):
    dds = pins.get('dds_versions') or {}
    dpkg_ok = _run(['dpkg-query', '--version'])[0] == 0
    missing_status = 'FAIL' if source else 'SKIP'
    for key, pkg in DDS_PKG.items():
        if key not in dds:
            if source:
                _check(checks, 'dds:%s' % key, 'FAIL', 'pin', None, 'missing_pin')
            continue
        exp = dds[key]
        if not dpkg_ok:
            _check(checks, 'dds:%s' % key, missing_status, exp, None, 'dpkg_query_unavailable')
            continue
        got = _dpkg_version(pkg)
        if got is None:
            _check(checks, 'dds:%s' % key, missing_status, exp, None, 'package_not_installed')
            continue
        # ROS package revisions contain a build stamp; Noble logger pins are exact.
        matches = got == exp or (key.startswith('ros_') and got.startswith(exp + '-'))
        if matches or (not source and got.startswith(exp)):
            _check(checks, 'dds:%s' % key, 'PASS', exp, got, '')
        else:
            _check(checks, 'dds:%s' % key, 'FAIL', exp, got, 'version_mismatch')
    if source:
        return

    # sysroot spdlog
    if 'sysroot_spdlog' in dds:
        exp = dds['sysroot_spdlog']
        p = os.path.join(root, SYSROOT_SPDLOG_REL)
        if not os.path.isfile(p):
            _check(checks, 'dds:sysroot_spdlog', 'FAIL', exp, None, 'missing')
        else:
            with open(p, encoding='utf-8', errors='replace') as f:
                txt = f.read()
            m = re.search(r'#define\s+SPDLOG_VER_MAJOR\s+(\d+)', txt)
            mi = re.search(r'#define\s+SPDLOG_VER_MINOR\s+(\d+)', txt)
            pa = re.search(r'#define\s+SPDLOG_VER_PATCH\s+(\d+)', txt)
            if m and mi and pa:
                got = '%s.%s.%s' % (m.group(1), mi.group(1), pa.group(1))
                if got == exp:
                    _check(checks, 'dds:sysroot_spdlog', 'PASS', exp, got, '')
                else:
                    _check(checks, 'dds:sysroot_spdlog', 'FAIL', exp, got,
                           'version_mismatch')
            else:
                _check(checks, 'dds:sysroot_spdlog', 'FAIL', exp, None,
                       'macro_not_found')

    # sysroot fmt
    if 'sysroot_fmt' in dds:
        exp = dds['sysroot_fmt']
        p = os.path.join(root, SYSROOT_FMT_REL)
        if not os.path.isfile(p):
            _check(checks, 'dds:sysroot_fmt', 'FAIL', exp, None, 'missing')
        else:
            with open(p, encoding='utf-8', errors='replace') as f:
                txt = f.read()
            m = re.search(r'#define\s+FMT_VERSION\s+(\d+)', txt)
            if m:
                v = int(m.group(1))
                got = '%d.%d.%d' % (v // 10000, (v // 100) % 100, v % 100)
                if got == exp:
                    _check(checks, 'dds:sysroot_fmt', 'PASS', exp, got, '')
                else:
                    _check(checks, 'dds:sysroot_fmt', 'FAIL', exp, got,
                           'version_mismatch')
            else:
                _check(checks, 'dds:sysroot_fmt', 'FAIL', exp, None, 'macro_not_found')


def check_localdeps_debs(pins, checks, root):
    recorded = pins.get('localdeps_debs') or {}
    recorded_hashes = set(recorded.values())
    debs_dir = os.path.join(root, DEBS_REL)
    if not os.path.isdir(debs_dir):
        _check(checks, 'localdeps_debs', 'FAIL', sorted(recorded_hashes), [], 'missing_dir')
        return
    measured = {}   # sha256 -> [filename]
    for fn in sorted(os.listdir(debs_dir)):
        if not fn.endswith('.deb'):
            continue
        measured.setdefault(sha256_file(os.path.join(debs_dir, fn)), []).append(fn)
    measured_hashes = set(measured)
    missing = sorted(recorded_hashes - measured_hashes)   # 记录有、磁盘无
    extra = sorted(measured_hashes - recorded_hashes)     # 磁盘有、记录无
    if not missing and not extra:
        _check(checks, 'localdeps_debs', 'PASS',
               '%d debs' % len(measured_hashes), '%d debs' % len(measured_hashes), '')
    else:
        detail = []
        if missing:
            detail.append('missing=%s' % [recorded.get(h) for h in missing])
        if extra:
            detail.append('extra=%s' % [measured[h] for h in extra])
        _check(checks, 'localdeps_debs', 'FAIL',
               sorted(recorded_hashes), sorted(measured_hashes),
               'set_mismatch; ' + '; '.join(detail))


def check_runtime(root, checks, *, check_apt=False, expected=None):
    # Execute this checkout's collector even if an older workspace overlay is sourced.
    collector = ROOT / 'src' / 'agc_task' / 'agc_task' / 'runtime_fingerprint.py'
    try:
        process = subprocess.run([sys.executable, str(collector)], capture_output=True,
                                 text=True, check=True, timeout=20)
        observed = json.loads(process.stdout)
    except (OSError, subprocess.SubprocessError, ValueError) as exc:
        _check(checks, 'runtime:inventory', 'FAIL', 'inventory', None, str(exc))
        observed = {'dpkg': None, 'python': None}
    if check_apt:
        lock = Path(root) / 'docker' / 'runtime-apt.lock'
        try:
            pins = dict(line.split('=', 1) for line in lock.read_text(encoding='utf-8').splitlines())
            if not pins or any(not name or not version for name, version in pins.items()):
                raise ValueError('empty package or version')
        except (OSError, ValueError) as exc:
            _check(checks, 'runtime:apt_lock', 'FAIL', 'package=version', None, str(exc))
        else:
            for name, version in pins.items():
                actual = _dpkg_version(name)
                _check(checks, f'runtime:apt:{name}', 'PASS' if actual == version else 'FAIL',
                       version, actual, '' if actual == version else 'version_mismatch_or_missing')
    for name, wanted in (expected or {}).items():
        if wanted is None:
            continue
        actual = (observed[name] or {}).get('sha256')
        _check(checks, f'runtime:{name}:sha256', 'PASS' if actual == wanted else 'FAIL',
               wanted, actual, '' if actual == wanted else 'sha256_mismatch_or_missing')
    return {name: (observed[name] or {}).get('sha256') for name in ('dpkg', 'python')}


def check_source(pins, checks, root, *, strict):
    check_artifacts(pins, checks, root, key='source_artifacts')
    check_local_patches(pins, checks, root)
    check_git_repos(pins, checks, root, strict=strict)
    check_dds_versions(pins, checks, root, source=strict)
    if 'local_patches' not in pins or (strict and not pins['local_patches']):
        _check(checks, 'local_patches', 'FAIL', 'present', None, 'missing_local_patches')
    if not strict:
        return
    for key in ('git_repos', 'source_artifacts'):
        if not pins.get(key):
            _check(checks, key, 'FAIL', 'non-empty', None, 'missing_pin')
    patched = {patch['repo'] for patch in pins.get('local_patches') or []}
    for repo in pins.get('git_repos', []):
        if repo['id'] in patched:
            # The patch checker allows exactly the recorded patched files.
            continue
        path = project_path(root, repo['path'])
        rc, dirty = _run(['git', '-C', path, 'status', '--porcelain=v1',
                          '--untracked-files=normal', '--ignore-submodules=none'])
        _check(checks, f"git:{repo['id']}:content", 'FAIL' if rc or dirty else 'PASS',
               'clean', dirty or None, 'status_failed' if rc else 'unregistered_changes' if dirty else '')


def _sha256_arg(value):
    if not re.fullmatch(r'[a-fA-F0-9]{64}', value):
        raise argparse.ArgumentTypeError('expected 64 hexadecimal digits')
    return value.lower()


def main():
    ap = argparse.ArgumentParser(description='toolchain pin 清单一致性核查（只读）')
    ap.add_argument('--root', default=ROOT, type=Path, help='项目根（默认 %s）' % ROOT)
    ap.add_argument('--out', default=None, help='JSON 摘要落盘路径（可选）')
    modes = ap.add_mutually_exclusive_group()
    modes.add_argument('--mode', choices=('source', 'full'), default='full',
                       help='source: 构建前核查；full: 再核查宿主 sysroot、离线包和预编产物')
    modes.add_argument('--pin-hash', action='store_true', help='仅输出镜像 tag 用的 SHA-256')
    modes.add_argument('--runtime-only', action='store_true', help='仅核查容器运行期 apt 锁，不检查 PX4')
    ap.add_argument('--expect-dpkg-sha256', type=_sha256_arg)
    ap.add_argument('--expect-python-sha256', type=_sha256_arg)
    args = ap.parse_args()

    root = args.root.resolve()
    if args.pin_hash:
        if args.out or args.expect_dpkg_sha256 or args.expect_python_sha256:
            ap.error('--pin-hash only writes the pin digest to stdout')
        try:
            print(pin_hash(root))
        except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError) as exc:
            print(f'无法计算工具链 pin hash：{exc}', file=sys.stderr)
            return 1
        return 0

    checks = []
    runtime = None
    if not args.runtime_only:
        try:
            pins = read_pins(root)
            if not isinstance(pins, dict) or pins.get('schema') != 1:
                raise ValueError('unsupported or missing pin schema')
            _check(checks, 'readme_pins_block', 'PASS', 'agc_toolchain_pins',
                   'schema=%s' % pins.get('schema'), '')
            strict = args.mode == 'source'
            check_source(pins, checks, root, strict=strict)
            if not strict:
                check_artifacts(pins, checks, root)
                check_localdeps_debs(pins, checks, root)
        except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError) as exc:
            _check(checks, 'pin_input', 'FAIL', 'readable, valid pins and paths', None, str(exc))
    if args.runtime_only or args.expect_dpkg_sha256 or args.expect_python_sha256:
        runtime = check_runtime(root, checks, check_apt=args.runtime_only, expected={
            'dpkg': args.expect_dpkg_sha256, 'python': args.expect_python_sha256})

    summary = {
        'pass': sum(1 for c in checks if c['status'] == 'PASS'),
        'fail': sum(1 for c in checks if c['status'] == 'FAIL'),
        'skip': sum(1 for c in checks if c['status'] == 'SKIP'),
    }
    result = {
        'ok': summary['fail'] == 0,
        'checks': checks,
        'summary': summary,
    }
    if runtime is not None:
        result['runtime_fingerprint'] = runtime

    text = json.dumps(result, ensure_ascii=False, indent=2, sort_keys=False)
    print(text)
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            f.write(text + '\n')

    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
