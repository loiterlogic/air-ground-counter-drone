#!/usr/bin/env python3
"""Serve the local AGC simulation workbench via the existing demo entry point."""

import argparse
from html import escape
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Lock
import time
from urllib.parse import urlsplit

import yaml
from markdown_it import MarkdownIt

import common
from main import ground_algorithm_catalog, world_map_catalog
import status_map
from workbench_status import ALGORITHMS, STATUS_ENV

_LIB_DIR = os.path.join(common.ROOT, 'scripts', 'lib')
if _LIB_DIR not in sys.path:
    sys.path.insert(0, _LIB_DIR)
import perf_profile  # noqa: E402

PREFLIGHT_CACHE_TTL_S = 60.0


ENTRY = Path(common.ROOT) / 'run_demo.sh'
ASSETS = Path(common.ROOT) / 'workbench_ui'
MANUAL_ROOT = Path(common.ROOT) / 'docs' / 'manuals'
MANUALS = {
    'scenes.md': '场景说明书',
    'maps.md': '地图说明书',
    'target-motion.md': '目标运动规则说明书',
}
STATIC = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/workbench.css': ('workbench.css', 'text/css; charset=utf-8'),
    '/workbench.js': ('workbench.js', 'text/javascript; charset=utf-8'),
    '/theme.js': ('theme.js', 'text/javascript; charset=utf-8'),
}
ENTITIES = {
    'all': '己方无人机、目标和地面车',
    'target': '仅目标',
    'air': '己方无人机和目标',
}
_ALGO_CATALOG = ground_algorithm_catalog()
PLANNERS = dict(_ALGO_CATALOG['planners'])
TRAJECTORY_TRACKERS = dict(_ALGO_CATALOG['trajectory_trackers'])
# 安全层**执行开关**（ADR-0045 (k)）：不是"启用/停用安全层"——判定恒开、执行可关。
# 关闭时诊断与碰撞风险照常上报，只有命令不被改写，供评估路径规划算法本身。
SAFETY_MODES = {
    'enforce': '正常干扰（限速 / 停车）',
    'observe': '只判定不执行（评估臂）',
}
SAFETY_MODE_TO_ARG = {'enforce': 'on', 'observe': 'off'}


def _manual_link(value):
    try:
        url = urlsplit(value)
    except ValueError:
        return False
    if url.scheme:
        return url.scheme in ('https', 'http') and bool(url.netloc)
    return not url.netloc and (not url.path or url.path in MANUALS)


def _manual_page(filename):
    template = (ASSETS / 'manuals.html').read_text(encoding='utf-8')
    links = []
    for name, label in MANUALS.items():
        current = ' aria-current="page"' if name == filename else ''
        links.append(f'<li><a href="/manuals/{escape(name)}"{current}>{escape(label)}</a></li>')
    body = ''
    if filename:
        path = MANUAL_ROOT / filename
        if path.resolve().parent != MANUAL_ROOT.resolve():
            raise RequestError(HTTPStatus.NOT_FOUND, '找不到对应的说明书。')
        markdown = MarkdownIt('commonmark', {'html': False}).enable('table').disable('image')
        markdown.validateLink = _manual_link
        body = '<article class="manual-content">' + markdown.render(path.read_text(encoding='utf-8')) + '</article>'
    title = MANUALS.get(filename, '系统说明')
    return (template.replace('<!-- manual-title -->', escape(title))
            .replace('<!-- manuals-nav -->', ''.join(links))
            .replace('<!-- manual-body -->', body))


class RequestError(Exception):
    def __init__(self, status, message):
        self.status = status
        super().__init__(message)


class Workbench:
    def __init__(self, scratch):
        self.lock = Lock()
        self.process = None
        self.config = None
        self.stopping = False
        self.status_path = scratch / 'status.json'
        self.log_path = scratch / 'runner.log'
        self.preflight_cache = None
        self.preflight_checked_at = 0.0
        self.idle_profiler = perf_profile.ProcessProfiler()
        self.idle_proc_snapshot = None
        self.idle_proc_at = 0.0
        self.maps, default_map = world_map_catalog(grouped=True)
        task_config = Path(common.ROOT) / 'src' / 'agc_task' / 'config'
        records = yaml.safe_load((task_config / 'scenarios.yaml').read_text(encoding='utf-8'))['scenes']
        carriers = yaml.safe_load((task_config / 'scenario_carriers.yaml').read_text(encoding='utf-8'))['axes']
        self.target_motions = {name: motion['label'] for name, motion in carriers['target_motion'].items()
                               if motion.get('supported', True)}
        self.scenes = {
            name: {
                'label': scene['label'],
                'kind': scene['kind'],
                'map': scene.get('world_map') or default_map,
                'target_motion': scene['axes']['target_motion'],
            }
            for name, scene in records.items()
            if scene.get('support_status', 'supported') == 'supported'
        }

    def options(self):
        return {
            'scenes': self.scenes, 'maps': self.maps, 'default_scene': common.DEFAULT_SCENE,
            'target_motions': self.target_motions, 'entities': ENTITIES, 'default_entities': 'all',
            'planners': PLANNERS, 'trajectory_trackers': TRAJECTORY_TRACKERS,
            'safety_modes': SAFETY_MODES, 'default_safety_mode': 'enforce',
            'default_rviz': 'on',
            'algorithms': ALGORITHMS, 'backend': common.DEFAULT_BACKEND, 'seed': common.DEFAULT_SEED,
        }

    def start(self, data):
        scene, gui = data.get('scene', common.DEFAULT_SCENE), data.get('gui')
        # 未显式传 rviz 的旧客户端沿用原语义：RViz 与 Gazebo GUI 同向。
        rviz = data.get('rviz', gui is True)
        if not isinstance(scene, str) or scene not in self.scenes:
            raise RequestError(HTTPStatus.BAD_REQUEST, '请选择已登记的场景预设。')
        if not isinstance(gui, bool):
            raise RequestError(HTTPStatus.BAD_REQUEST, '请选择是否开启 Gazebo GUI。')
        if not isinstance(rviz, bool):
            raise RequestError(HTTPStatus.BAD_REQUEST, '请选择是否开启 RViz。')
        preset = self.scenes[scene]
        world_map = data.get('map', preset['map'])
        target_motion = data.get('target_motion', preset['target_motion'])
        entities = data.get('entities', 'all')
        planner = data.get('planner', next(iter(PLANNERS)))
        tracker = data.get('trajectory_tracker', next(iter(TRAJECTORY_TRACKERS)))
        safety_mode = data.get('safety_mode', 'enforce')
        for value, allowed, field in (
            (world_map, {*self.maps['main'], *self.maps['validation']}, '地图'),
            (target_motion, self.target_motions, '目标运动规则'),
            (entities, ENTITIES, '实体组合'),
            (planner, PLANNERS, '路径规划算法'),
            (tracker, TRAJECTORY_TRACKERS, '轨迹跟踪算法'),
            (safety_mode, SAFETY_MODES, '安全层执行方式'),
        ):
            if not isinstance(value, str) or value not in allowed:
                raise RequestError(HTTPStatus.BAD_REQUEST, f'请选择有效的{field}。')
        argv = [str(ENTRY), '--scene', scene, '--entities', entities,
                '--gui' if gui else '--headless']
        # RViz 的隐式缺省与 Gazebo GUI 同向（GUI 开=开）；只有显式选到相反状态时才多传参数，
        # 让历史默认运行的 argv 保持逐字不变。
        if rviz != gui:
            argv.append('--viz' if rviz else '--no-viz')
        # 只在**选到观察臂**时才传：执行臂保持既有命令行逐字不变（默认不传 = 沿用 yaml 的 true）。
        if safety_mode == 'observe':
            argv.extend(('--safety-enforce', SAFETY_MODE_TO_ARG[safety_mode]))
        if entities == 'all':
            argv.extend(('--planner', planner, '--trajectory-tracker', tracker))
        if world_map != preset['map']:
            argv.extend(('--map', world_map))
        if target_motion != preset['target_motion']:
            argv.extend(('--target-motion', target_motion))
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                raise RequestError(HTTPStatus.CONFLICT, '已有工作台运行，请等待本次收尾。')
            self.status_path.unlink(missing_ok=True)
            env = dict(os.environ, **{STATUS_ENV: str(self.status_path)})
            with self.log_path.open('wb') as log:
                self.process = subprocess.Popen(
                    argv,
                    env=env, cwd=common.ROOT, stdin=subprocess.DEVNULL, stdout=log,
                    stderr=subprocess.STDOUT, start_new_session=True)
            self.config = {'scene': scene, 'map': world_map,
                           'target_motion': target_motion, 'entities': entities,
                           'planner': planner, 'trajectory_tracker': tracker,
                           'safety_mode': safety_mode, 'rviz': rviz,
                           'mode': 'gui' if gui else 'headless',
                           'backend': common.DEFAULT_BACKEND, 'seed': common.DEFAULT_SEED}
            self.stopping = False
        return self.status()

    def _result(self, live):
        if not live.get('run_dir'):
            return None
        run_dir = Path(live['run_dir']).resolve()
        if run_dir.parent != Path(common.DEMO_ROOT).resolve():
            return None
        result = common.read_json(run_dir / 'result.json')
        if not result or result.get('run_dir') != str(run_dir):
            return None
        run_id = result.get('run_id') or result.get('logger_run_id')
        return result if run_id and run_id == live.get('run_id') else None

    def _startup_error(self):
        with self.log_path.open('rb') as log:
            log.seek(max(0, self.log_path.stat().st_size - 4096))
            lines = log.read().decode('utf-8', errors='replace').splitlines()
        return next((line for line in reversed(lines) if line.startswith('[preflight]')
                     and 'OK' not in line), '演示入口退出，未能归档本次运行。')

    def status(self):
        with self.lock:
            if self.process is None:
                return {'stage': 'idle'}
            exit_code = self.process.poll()
            live = common.read_json(self.status_path, {})
            info = {k: v for k, v in live.items() if k != 'run_dir'}
            info.update(config=self.config, active=exit_code is None)
            if exit_code is None:
                info['stage'] = 'stopping' if self.stopping else live.get('stage', 'preflight')
                return info
            result = self._result(live)
            reason = (result or {}).get('exit_reason') or ''
            stopped = reason == 'stopped' or reason.startswith('interrupted') or (self.stopping and not result)
            completed = reason == 'terminal' or (reason == 'duration_limit' and self.config['entities'] != 'all')
            info.update(exit_code=exit_code,
                        stage='stopped' if stopped else 'completed' if completed else 'failed')
            if result is None:
                if info['stage'] == 'failed':
                    info['error'] = self._startup_error()
                return info
            terminal = result.get('terminal_state')
            if terminal in status_map.TERMINAL_NAMES:
                info['terminal'] = status_map.state_by_name(terminal)['text']
                info['terminal_reason'] = status_map.reason_text(result.get('terminal_reason_code'))
            info['error'] = (result.get('error') or {}).get('message')
            return info

    def dashboard(self, force_preflight=False):
        now = time.monotonic()
        with self.lock:
            cache_valid = (
                not force_preflight
                and self.preflight_cache is not None
                and (now - self.preflight_checked_at) < PREFLIGHT_CACHE_TTL_S
            )
            cached_preflight = self.preflight_cache if cache_valid else None
            config = dict(self.config) if self.config else None

        if cached_preflight is None:
            # RViz 也是图形客户端：即使 Gazebo 走 headless，只要 RViz 开启就要按 GUI 预检显示/渲染。
            want_gui = True if config is None else (
                config.get('mode') == 'gui' or config.get('rviz') is True)
            preflight = perf_profile.run_preflight_checks(
                common.ROOT, want_gui=want_gui)
            with self.lock:
                self.preflight_cache = preflight
                self.preflight_checked_at = time.monotonic()
        else:
            preflight = cached_preflight

        status = self.status()
        live_perf = status.get('perf')
        if not isinstance(live_perf, dict) or not live_perf.get('processes'):
            with self.lock:
                if self.idle_proc_snapshot is None or (now - self.idle_proc_at) >= 1.5:
                    self.idle_proc_snapshot = self.idle_profiler.sample()
                    self.idle_proc_at = now
                proc_snap = self.idle_proc_snapshot
            live_perf = {
                'clock': (live_perf or {}).get('clock') if isinstance(live_perf, dict) else None,
                'processes': proc_snap,
                'dds': (live_perf or {}).get('dds') if isinstance(live_perf, dict) else None,
                'renderer': (live_perf or {}).get('renderer') if isinstance(live_perf, dict) else None,
            }

        return {
            'preflight': preflight,
            'perf': live_perf,
            'baselines': perf_profile.load_perf_baselines(common.ROOT, limit=8),
            'active': bool(status.get('active')),
            'mode': (config or {}).get('mode'),
        }

    def stop(self):
        with self.lock:
            if self.process is not None and self.process.poll() is None and not self.stopping:
                self.stopping = True
                self.process.send_signal(signal.SIGINT)

    def close(self):
        self.stop()
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.wait(timeout=35)
            except subprocess.TimeoutExpired:
                if common.current_instance().get('supervisor_pid') == self.process.pid:
                    subprocess.run([str(ENTRY), 'stop'], check=False)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, _format, *args):
        return

    def _respond(self, status, payload, content_type):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def _json(self, payload, status=HTTPStatus.OK):
        self._respond(status, json.dumps(payload, ensure_ascii=False).encode(),
                      'application/json; charset=utf-8')

    def _body(self):
        if self.headers.get('Origin') != f'http://{self.headers.get("Host")}':
            raise RequestError(HTTPStatus.FORBIDDEN, '请求须来自本地工作台页面。')
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 4096 or self.headers.get_content_type() != 'application/json':
                raise ValueError
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError
        except ValueError as exc:
            raise RequestError(HTTPStatus.BAD_REQUEST, '无法读取请求。') from exc
        return data

    def _dispatch(self, method):
        host = self.headers.get('Host')
        port = self.server.server_port
        try:
            if host not in (f'127.0.0.1:{port}', f'localhost:{port}'):
                raise RequestError(HTTPStatus.FORBIDDEN, '工作台仅监听本机。')
            url = urlsplit(self.path)
            app = self.server.workbench
            if method == 'GET':
                if url.path in STATIC:
                    name, kind = STATIC[url.path]
                    return self._respond(HTTPStatus.OK, (ASSETS / name).read_bytes(), kind)
                if url.path == '/manuals':
                    return self._respond(HTTPStatus.OK, _manual_page('').encode(), 'text/html; charset=utf-8')
                if url.path.startswith('/manuals/') and url.path.removeprefix('/manuals/') in MANUALS:
                    page = _manual_page(url.path.removeprefix('/manuals/'))
                    return self._respond(HTTPStatus.OK, page.encode(), 'text/html; charset=utf-8')
                if url.path == '/api/options':
                    return self._json(app.options())
                if url.path == '/api/status':
                    return self._json(app.status())
                if url.path == '/api/dashboard':
                    return self._json(app.dashboard(force_preflight=False))
            else:
                data = self._body()
                if url.path == '/api/run':
                    return self._json(app.start(data), HTTPStatus.ACCEPTED)
                if url.path == '/api/stop':
                    app.stop()
                    return self._json(app.status())
                if url.path == '/api/dashboard/refresh':
                    return self._json(app.dashboard(force_preflight=True))
            raise RequestError(HTTPStatus.NOT_FOUND, '页面或接口不存在。')
        except RequestError as exc:
            self._json({'error': str(exc)}, exc.status)
        except (BrokenPipeError, ConnectionResetError):
            return
        except OSError as exc:
            print(f'[workbench] {exc}', flush=True)
            self._json({'error': '操作未完成，请查看工作台终端。'}, HTTPStatus.INTERNAL_SERVER_ERROR)

    def do_GET(self):
        self._dispatch('GET')

    def do_POST(self):
        self._dispatch('POST')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8787)
    args = parser.parse_args()
    with TemporaryDirectory(prefix='agc-workbench-') as temp:
        app = Workbench(Path(temp))
        with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
            server.workbench = app
            print(f'AGC 工作台 http://127.0.0.1:{server.server_port}', flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                app.close()


if __name__ == '__main__':
    main()
