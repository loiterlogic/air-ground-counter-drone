#!/usr/bin/env python3
"""`gui_capture.py` —— 从 **Gazebo GUI 的 3D 视图相机**取真实帧（截图 / 逐帧录制）。

## 为什么必须带 GUI（2026-10-31 实测）

headless（`gz sim -s`）**不启动渲染客户端**，根本不会生成画面——截图必须带 GUI。
但本机抓屏这条路是**堵的**：

| 手段 | 实测结果 |
|---|---|
| `xwd` / `import` / `scrot` / `maim` / `gnome-screenshot` | **全部未安装** |
| `ffmpeg` / `gst-launch-1.0` | **未安装** |
| PyQt5 `grabWindow(0)` 抓 X root | 返回 2664×1200，**非黑像素 0**（`DISPLAY=:0` 是 Wayland，XWayland 根窗口不含窗口内容） |
| Xlib `XGetImage(root)` | `BadMatch`（合成器不暴露窗口像素） |
| `Xvfb` / `xephyr` / `x11vnc` | **未安装**，无法自建无合成器 X server |
| GNOME Shell DBus 截图 | `ServiceUnknown`（非 GNOME 会话） |

**可行路径**：Gazebo 自带的 `Screenshot` GUI 插件（服务 `/gui/screenshot`）。它用 **ogre2 从 3D 视图
的相机**直接取帧，**不经过**窗口合成器——所以 Wayland 也取得到。

**前置条件（α，2026-10-31 已落地）**：本仓 `agc_world.sdf` 的 `<gui>` 块**自带**该插件。
（该块覆盖发行版默认 `gui.config`；此前不含此插件，服务不上线 → 0 帧，见 报告。）
因此**自然运行**（`./run_demo.sh`，不带任何 `--gui-config`）即可取帧。

> ⚠ **不要**用 `--gui-config` 取交付图：gz-gui 在加载它之后**还会再加载**
> `~/.gz/sim/<ver>/gui.config` 并**覆盖** `camera_pose` → 视角被换成 3/4 斜视，
> 取到的图**不代表用户所见**（实测 skyband 0.2848 vs 俯视 0.06）。
> 该机制已在本轮移除（审查裁定），`run_demo.sh` 也不再支持。

## 与 结论的关系（必须写清，不得改写历史）

 记录"本机无可用截屏工具（xwd/import/ffmpeg/scrot 全缺），故不宣称像素级截图证据"。
那条结论**在当时成立且未被推翻**：它列的工具确实全缺。本脚本是**新增的第四条路径**
（Gazebo 内部相机取帧），不在原清单内。**不追溯改写** 的结论，只补一条可用的新手段。

## 纪律

* **只取真实帧**：本脚本不合成、不裁剪、不叠字；取到的就是 ogre2 渲染出的画面。
* **取不到就报失败**：服务不在、响应 false、文件没生成 → 非 0 退出，**不得**用旧图或示意图冒充。
* **不启停仿真**：本脚本只发服务调用，进程生命周期仍归 `run_demo.sh` / `start.py`。
* 输出目录由调用方给，本脚本不写项目内文件（`docs/conventions/assets/` 由调用方显式指定）。

## 用法

```bash
# 取一帧（GUI 已在跑；自然运行即可，无需任何额外配置）
python3 scripts/demo/gui_capture.py snap --out experiments/demo/run/shot.png

# 逐帧录（10–15 s GIF 用；每帧一个 PNG，后续由 make_gif.py 合成）
python3 scripts/demo/gui_capture.py frames --outdir experiments/demo/run/frames \
    --count 30 --interval 0.5
```

退出码：`0` 成功；`1` 取帧失败（服务缺失 / 响应 false / 文件未生成）；`2` 用法错误。
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
SCREENCAPTURE_SERVICE = '/gui/screenshot'
SCREENCAPTURE_REQ_TYPE = 'gz.msgs.StringMsg'
SCREENCAPTURE_REP_TYPE = 'gz.msgs.Boolean'
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
PNG_END_CHUNK = b'\x00\x00\x00\x00IEND\xaeB`\x82'

# 追加的插件块：只加 Screenshot，**不改**世界 SDF 里已有的任何 GUI 插件。
# 字段取自发行版默认 `gui.config` 的同一插件块（`Screenshot` 是 gz-gui 内置插件，
# 不依赖本仓代码，故此处照抄其必要属性；属性只影响工具条外观，不影响取到的画面）。


def _gz():
    exe = shutil.which('gz')
    return exe


def service_present(timeout_ms=3000, *, env=None):
    """`/gui/screenshot` 是否在线（GUI 未起或插件未加载时为 False）。"""
    gz = _gz()
    if not gz:
        return False, '找不到 `gz` 命令'
    try:
        proc = subprocess.run([gz, 'service', '-l'], capture_output=True, text=True,
                              timeout=timeout_ms / 1000.0 + 1.0, env=env)
    except subprocess.TimeoutExpired:
        return False, 'gz service -l 超时'
    if proc.returncode != 0:
        return False, 'gz service -l 失败：%s' % (proc.stderr or '').strip()[:200]
    listed = [ln.strip() for ln in (proc.stdout or '').splitlines() if ln.strip()]
    return (SCREENCAPTURE_SERVICE in listed,
            '服务清单里%s %s（共 %d 条）'
            % ('有' if SCREENCAPTURE_SERVICE in listed else '没有', SCREENCAPTURE_SERVICE, len(listed)))


def snap(out_path, timeout_ms=15000, retries=1, wait_s=6.0, check_service=True, *, env=None):
    """等待 Gazebo 异步写完一帧，再原子替换 out_path。"""
    gz = _gz()
    if not gz:
        return False, '找不到 `gz` 命令'
    out_abs = os.path.abspath(out_path)
    save_dir = os.path.dirname(out_abs)
    os.makedirs(save_dir, exist_ok=True)
    if check_service:
        # ⚠ 每次 snap 都做一次 `gz service -l`（全量服务查询）实测要 1–2 s，
        # 会把 1 Hz 节拍拖成 4–6 s（实测：8 帧 / 34 s）。批量录制时首帧后跳过。
        present, detail = service_present(env=env)
        if not present:
            return False, '取帧服务不可用：%s' % detail

    last = ''
    for attempt in range(retries + 1):
        # 服务返回时 PNG 尚未落盘。每次请求使用独立目录，隔离其它请求和重试。
        with tempfile.TemporaryDirectory(prefix='.gui-snap-', dir=save_dir) as staging:
            try:
                proc = subprocess.run(
                    [gz, 'service', '-s', SCREENCAPTURE_SERVICE,
                     '--reqtype', SCREENCAPTURE_REQ_TYPE, '--reptype', SCREENCAPTURE_REP_TYPE,
                     '--timeout', str(timeout_ms),
                     '--req', 'data: ' + json.dumps(staging, ensure_ascii=False)],
                    capture_output=True, text=True, timeout=timeout_ms / 1000.0 + 3.0, env=env)
            except subprocess.TimeoutExpired:
                last = 'gz service 调用超时'
                continue
            text = ((proc.stdout or '') + (proc.stderr or '')).strip()
            if proc.returncode != 0 or not re.search(r'\bdata:\s*true\b', text, re.I):
                last = '第 %d 次：rc=%d，响应 %r' % (attempt + 1, proc.returncode, text[:200])
                time.sleep(0.3)
                continue

            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline:
                for name in sorted(_png_files(staging)):
                    src = os.path.join(staging, name)
                    size = _completed_png_size(src)
                    if size is None:
                        continue
                    try:
                        os.replace(src, out_abs)
                    except OSError as exc:
                        return False, '新帧改名失败：%s（源 %s）' % (exc, src)
                    return True, '%s（%d 字节）' % (out_abs, size)
                time.sleep(0.1)
            last = '第 %d 次：服务返回 true，但 %.1f s 内未写完 PNG（%s）' % (
                attempt + 1, wait_s, save_dir)
    return False, last or '取帧失败'


def _completed_png_size(path):
    try:
        with open(path, 'rb') as frame:
            size = frame.seek(0, os.SEEK_END)
            if size < len(PNG_SIGNATURE) + len(PNG_END_CHUNK):
                return None
            frame.seek(0)
            if frame.read(len(PNG_SIGNATURE)) != PNG_SIGNATURE:
                return None
            frame.seek(size - len(PNG_END_CHUNK))
            if frame.read(len(PNG_END_CHUNK)) == PNG_END_CHUNK:
                return size
    except OSError:
        return None
    return None


def _png_files(directory):
    """目录内的 .png 文件名集合（不存在时返回空集）。"""
    try:
        return {n for n in os.listdir(directory) if n.lower().endswith('.png')}
    except OSError:
        return set()


def record_frames(outdir, count, interval_s, prefix='frame', timeout_ms=15000):
    """逐帧录：每 interval_s 取一帧，共 count 帧。返回 (ok, frames, detail)。"""
    os.makedirs(outdir, exist_ok=True)
    frames = []
    for i in range(count):
        path = os.path.join(outdir, '%s-%03d.png' % (prefix, i))
        ok, detail = snap(path, timeout_ms=timeout_ms)
        if not ok:
            return False, frames, '第 %d/%d 帧失败：%s' % (i + 1, count, detail)
        frames.append(path)
        if i + 1 < count:
            time.sleep(interval_s)
    return True, frames, '取到 %d 帧（间隔 %.2f s）' % (len(frames), interval_s)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(add_help=True, description='Gazebo GUI 3D 视图取帧')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('snap', help='取一帧')
    p.add_argument('--out', required=True)
    p.add_argument('--timeout-ms', type=int, default=15000)

    p = sub.add_parser('frames', help='逐帧录')
    p.add_argument('--outdir', required=True)
    p.add_argument('--count', type=int, default=30)
    p.add_argument('--interval', type=float, default=0.5)
    p.add_argument('--prefix', default='frame')
    p.add_argument('--timeout-ms', type=int, default=15000)

    p = sub.add_parser('probe', help='只查取帧服务是否在线')
    p.add_argument('--timeout-ms', type=int, default=3000)

    args = ap.parse_args(argv)

    if args.cmd == 'probe':
        present, detail = service_present(args.timeout_ms)
        print('[gui_capture] %s：%s' % ('在线' if present else '不可用', detail))
        return 0 if present else 1

    if args.cmd == 'snap':
        ok, detail = snap(args.out, timeout_ms=args.timeout_ms)
        print('[gui_capture] %s：%s' % ('取帧成功' if ok else '取帧失败', detail))
        return 0 if ok else 1

    if args.cmd == 'frames':
        ok, frames, detail = record_frames(args.outdir, args.count, args.interval,
                                           prefix=args.prefix, timeout_ms=args.timeout_ms)
        print('[gui_capture] %s：%s' % ('录制成功' if ok else '录制失败', detail))
        if frames:
            print('[gui_capture] 首帧 %s；末帧 %s' % (frames[0], frames[-1]))
        return 0 if ok else 1

    return 2


if __name__ == '__main__':
    sys.exit(main())
