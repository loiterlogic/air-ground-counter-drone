#!/usr/bin/env python3
"""`capture_run.py` 的**收尾路径**回归（T0：不启仿真、不启 GUI）。

## 守护的缺陷（2026-10-31 实测）

一次**成功的** T2 取帧（22 帧已落盘、任务 `TRACKING_SUCCESS`）在**收尾阶段**崩溃：

```text
File "scripts/demo/capture_run.py", line 596, in main
    prefer_size = tuple(stable_detail.get('main_size')) if ...
UnboundLocalError: cannot access local variable 'stable_detail'
```

根因：`stable_median, stable_detail = stable_skyband(...)` 被写在了**使用它的那行之后**。
后果很隐蔽——**帧已经全部取到**，只是三图挑选与 manifest 没生成；如果只看"取到 22 帧"会以为成功。

**为什么这条要有回归**：这类"使用早于赋值"的错，Python 在**函数被调用前**不会报，
而 `main()` 只在真实 T2 收尾时才走到那几行 → 每轮只能靠一次昂贵运行才暴露。
本文件用**静态解析**（不执行 main）把顺序问题钉住，秒级、零副作用。

## 断言

1. `main()` 里对 `stable_detail` / `stable_median` 的**首次使用**必须晚于**赋值**；
2. `main()` 里对 `prefer_size` 的使用必须晚于赋值；
3. `stable_skyband()` 可被导入且行为符合预登记（用合成样本，不读真实帧）；
4. 模块可 `import`（无语法/顶层错误）。

运行：
  python3 -m pytest scripts/checks/self/test_capture_run_closeout.py -q
"""

import ast
import base64
import json
import os
import sys
from pathlib import Path
from subprocess import CompletedProcess, TimeoutExpired

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'demo'))

CAPTURE = os.path.join(ROOT, 'scripts', 'demo', 'capture_run.py')


def test_camera_pose_timeout_with_zero_exit_does_not_capture(tmp_path, monkeypatch):
    import capture_run

    service = '/gui/move_to/pose'
    monkeypatch.setattr(capture_run, 'gui_services', lambda **_: ([service], [service], service))
    monkeypatch.setattr(capture_run.shutil, 'which', lambda _: 'gz')
    monkeypatch.setattr(capture_run.subprocess, 'run', lambda *_, **__: CompletedProcess(
        args=[], returncode=0, stdout='Service call timed out\n', stderr=''))
    monkeypatch.setattr(capture_run.gui_capture, 'snap', lambda *_, **__: pytest.fail('pose not acknowledged'))

    result = capture_run.probe_topdown(tmp_path)['move_to_pose']
    assert result['called'] is False
    assert result['forced_topdown'] is None
    assert result['request'].startswith('pose { position {')
    assert result['response'] == 'Service call timed out'


@pytest.mark.parametrize(('pose_json', 'skyband', 'status', 'forced'), [
    ('{"position":{"z":50},"orientation":{"w":1}}\n'
     '{"position":{"z":118},"orientation":{"x":-0.5,"y":0.5,"z":0.5,"w":0.5}}',
     0.1292, 'matched', True),
    ('{"position":{"z":118},"orientation":{"x":0.5,"y":-0.5,"z":-0.5,"w":-0.5}}',
     0.1292, 'matched', True),
    ('{"position":{"z":50},"orientation":{"x":-0.5,"y":0.5,"z":0.5,"w":0.5}}',
     0.01, 'mismatch', False),
    ('{"position":{"z":118},"orientation":{"w":1}}', 0.01, 'mismatch', False),
    ('{"position":{"z":118},"orientation":{}}', 0.01, 'invalid', None),
    ('', 0.01, 'unavailable', None),
    (None, 0.01, 'unavailable', None),
])
def test_camera_pose_acknowledges_guicamera_and_captures(
        tmp_path, monkeypatch, pose_json, skyband, status, forced):
    import capture_run

    service = '/gui/move_to/pose'
    env = {'GZ_PARTITION': 'test_partition'}
    monkeypatch.setattr(capture_run, 'gui_services', lambda **_: ([service], [service], service))
    monkeypatch.setattr(capture_run.shutil, 'which', lambda _: 'gz')
    monkeypatch.setattr(capture_run.time, 'sleep', lambda _: None)
    monkeypatch.setattr(capture_run, '_skyband', lambda _: {'skyband': skyband})

    def gz_call(argv, **options):
        assert options['env'] == env
        if argv[1] == 'topic':
            assert argv[2:] == ['-e', '-t', '/gui/camera/pose', '-d', '2', '--json-output']
            if pose_json is None:
                raise TimeoutExpired(argv, options['timeout'])
            return CompletedProcess(argv, 0, pose_json, '')
        assert argv[argv.index('--reqtype') + 1] == 'gz.msgs.GUICamera'
        assert argv[-2:] == ['--req', 'pose { position { x: 0 y: 0 z: 118 } '
                                      'orientation { x: -0.5 y: 0.5 z: 0.5 w: 0.5 } }']
        return CompletedProcess(argv, 0, 'data: true\n', '')

    def snap(path, **options):
        assert options['env'] == env
        assert Path(path).parent == tmp_path
        return True, 'captured'

    monkeypatch.setattr(capture_run.subprocess, 'run', gz_call)
    monkeypatch.setattr(capture_run.gui_capture, 'snap', snap)
    result = capture_run.probe_topdown(tmp_path, env=env)['move_to_pose']
    assert result['called'] is True
    assert result['request_type'] == 'gz.msgs.GUICamera'
    assert result['camera_pose_readback']['status'] == status
    assert result['forced_topdown'] is forced
    assert result['skyband_after'] == [skyband, skyband]
    assert len(result['frames']) == 2


@pytest.mark.parametrize('complete', [False, True])
def test_snapshot_publishes_only_completed_png(monkeypatch, tmp_path, complete):
    import gui_capture

    output = tmp_path / 'shot.png'
    output.write_bytes(b'previous frame')
    payload = base64.b64decode(
        'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aWZ0AAAAASUVORK5CYII=')
    if not complete:
        payload = payload[:-12]
    env = {'GZ_PARTITION': 'test_capture'}

    def service_call(cmd, **kwargs):
        assert kwargs['env'] == env
        request = cmd[cmd.index('--req') + 1]
        staging = Path(json.loads(request.removeprefix('data: ')))
        assert staging.parent == tmp_path
        assert staging != tmp_path
        (staging / 'gazebo.png').write_bytes(payload)
        return CompletedProcess(cmd, 0, 'data: true\n', '')

    monkeypatch.setattr(gui_capture, '_gz', lambda: 'gz')
    monkeypatch.setattr(gui_capture.subprocess, 'run', service_call)
    ok, _ = gui_capture.snap(output, retries=0, wait_s=0.2, check_service=False, env=env)
    assert ok is complete
    assert output.read_bytes() == (payload if complete else b'previous frame')
    assert list(tmp_path.iterdir()) == [output]


def _main_fn():
    with open(CAPTURE, encoding='utf-8') as f:
        tree = ast.parse(f.read(), filename=CAPTURE)
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == 'main':
            return tree, node
    raise AssertionError('capture_run.py 里找不到 main()')


def _first_lineno(fn, name, *, as_store):
    """返回 `name` 在 fn 内首次**赋值**或**使用**的行号；找不到返回 None。

 - as_store=True → 找 `name = ...`（含 tuple 解包）的赋值位置；
 - as_store=False → 找 `name` 出现在**加载上下文**（读）的位置。
    """
    found = None
    for node in ast.walk(fn):
        lineno = getattr(node, 'lineno', None)
        if lineno is None:
            continue
        if as_store:
            if isinstance(node, ast.Name) and node.id == name and \
                    isinstance(node.ctx, (ast.Store, ast.Del)):
                found = lineno if found is None else min(found, lineno)
        else:
            if isinstance(node, ast.Name) and node.id == name and \
                    isinstance(node.ctx, ast.Load):
                found = lineno if found is None else min(found, lineno)
    return found


@pytest.mark.parametrize('name', ['stable_detail', 'stable_median', 'prefer_size'])
def test_used_after_assigned(name):
    """使用必须晚于赋值——这条直接对应一次实测 `UnboundLocalError`。"""
    _tree, fn = _main_fn()
    store = _first_lineno(fn, name, as_store=True)
    load = _first_lineno(fn, name, as_store=False)
    if load is None:
        pytest.skip('main() 里没有使用 %s（可能已重构）' % name)
    assert store is not None, '%s 在 main() 里从未被赋值，却被使用' % name
    assert store < load, (
        '%s 在 main() 里**先使用（第 %d 行）后赋值（第 %d 行）**——'
        '真实 T2 收尾时会抛 UnboundLocalError（已踩过）' % (name, load, store)
    )


def test_module_imports():
    """模块可导入（无语法/顶层错误）。"""
    import capture_run          # noqa: F401
    assert hasattr(capture_run, 'main')
    assert hasattr(capture_run, 'stable_skyband')
    assert hasattr(capture_run, 'pick_frames')


def test_stable_skyband_classification():
    """`stable_skyband()` 的判定符合预登记：稳定 → 中位数；全跳变 → 不可判。"""
    import capture_run as C

    # 造 5 个"同尺寸、skyband 全 0"的样本 → 中位数 0 → top_down
    items = [{'path': '/nonexistent-%d.png' % i, 'skyband': 0.0, 'size': [831, 952]}
             for i in range(5)]
    median, detail = C.stable_skyband(items)
    assert median == 0.0
    assert detail['verdict'] == 'top_down'
    assert detail['kept'] == 5

    # 混合：4 个 0.0 + 1 个 0.28 → 中位数仍是 0.0（抗单个跳变）
    items2 = list(items) + [{'path': '/nonexistent-x.png', 'skyband': 0.28,
                             'size': [831, 952]}]
    median2, detail2 = C.stable_skyband(items2)
    assert median2 == 0.0, '单个跳变帧不应改变中位数'
    assert detail2['verdict'] == 'top_down'


def test_pick_frames_returns_three_keys():
    """`pick_frames()` 必须返回 start/tracking/terminal 三个键（缺的为 None，不抛异常）。"""
    import capture_run as C
    out = C.pick_frames([], [])
    assert set(out) >= {'start', 'tracking', 'terminal', 'notes'}
    assert out['start'] is None and out['tracking'] is None and out['terminal'] is None


def test_pick_frames_keeps_terminal_frame_when_top_gray_band_changes(tmp_path):
    import capture_run as C
    from PIL import Image

    start, terminal = (tmp_path / name for name in ('start.png', 'terminal.png'))
    image = Image.new('RGB', (16, 16), (0, 0, 0))
    image.save(start)
    image.paste((218, 218, 218), (0, 0, 16, 4))
    image.save(terminal)
    frames = [(1.0, str(start)), (9.0, str(terminal))]
    timeline = [(3.0, 'AIR_SEARCH'), (8.0, 'MISSION_FAILED')]

    assert C._skyband(str(start))['skyband'] == 0.0
    assert C._skyband(str(terminal))['skyband'] == 0.25
    picked = C.pick_frames(frames, timeline, prefer_size=image.size)
    assert picked['start'] == str(start)
    assert picked['terminal'] == str(terminal)
