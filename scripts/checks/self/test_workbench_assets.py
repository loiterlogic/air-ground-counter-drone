"""网页前端脚本的语法闸门：不需要 JS 引擎。

**为什么需要**：`workbench_ui/workbench.js` 解析失败时**不会**报错——浏览器只是整份脚本
一行都不执行，于是页面渲染出一个**所有下拉框都空着**的表单。这看起来像"配置读失败"，
实则一个悬空三元（`... ? (a ? b : c) :]`）就让整个工作台瘫掉，而 546 条离线自检全绿：
没有任何一条读过这些静态资源。

本检查做两件事：

1. **结构闸**：逐字扫描（正确跳过注释 / 字符串 / 模板串 / 正则字面量），维护括号栈与
   每层的三元待配对数。括号闭合时若三元仍欠账 → 报错。这类错误正是上面那次事故的形态。
2. **真解析闸**：机器上若有 JS 引擎（node / 别的可执行），用它再解析一遍；没有则**显式跳过**
   并说明原因，不静默当作通过。

运行：
  python3 -m pytest scripts/checks/self/test_workbench_assets.py -q
"""

import os
import shutil
import subprocess
import tempfile

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
ASSETS = os.path.join(ROOT, 'workbench_ui')
SCRIPTS = ('workbench.js', 'theme.js')
# 工作台服务实际会发出的静态资源（见 scripts/demo/workbench.py 的 STATIC）。
SERVED = ('index.html', 'workbench.css', 'workbench.js', 'theme.js')


class JsSyntaxError(Exception):
    pass


def _tokenize(src):
    """产出 `(token, 行号)`：跳过注释 / 字符串 / 模板串 / 正则字面量。

    字符串与正则一律折成占位 token `'a'`（"有操作数"），这样后续只关心标点。
    """
    out = []
    i, n, line = 0, len(src), 1
    prev_sig = ''

    def emit(tok, ln):
        out.append((tok, ln))

    while i < n:
        ch = src[i]
        if ch == '\n':
            line += 1
            i += 1
            continue
        if src.startswith('//', i):
            j = src.find('\n', i)
            if j < 0:
                break
            i = j
            continue
        if src.startswith('/*', i):
            j = src.find('*/', i + 2)
            if j < 0:
                emit(('ERROR', '第 %d 行：块注释未闭合' % line))
                break
            line += src.count('\n', i, j + 2)
            i = j + 2
            continue
        if ch in ('"', "'", '`'):
            quote, start_line = ch, line
            i += 1
            closed = False
            while i < n:
                c = src[i]
                if c == '\\':
                    i += 2
                    continue
                if c == '\n':
                    line += 1
                    if quote != '`':
                        break
                if c == quote:
                    closed = True
                    i += 1
                    break
                i += 1
            if not closed:
                emit(('ERROR', '第 %d 行：%r 字符串未闭合' % (start_line, quote)))
            emit('LIT', start_line)
            prev_sig = 'a'
            continue
        if ch == '/' and prev_sig in ('', '=', '(', '[', '{', ',', ':', ';', '!', '&', '|',
                                      '?', '+', '-', '*', '%', '<', '>', '~', '^'):
            i += 1
            in_class = closed = False
            start_line = line
            while i < n:
                c = src[i]
                if c == '\\':
                    i += 2
                    continue
                if c == '\n':
                    break
                if c == '[':
                    in_class = True
                elif c == ']':
                    in_class = False
                elif c == '/' and not in_class:
                    closed = True
                    i += 1
                    break
                i += 1
            if closed:
                emit('LIT', start_line)
                prev_sig = 'a'
                continue
            emit(('ERROR', '第 %d 行：正则字面量未闭合' % start_line))
            break
        if not ch.isspace():
            emit(ch, line)
            prev_sig = ch
        i += 1
    return out


def _scan(src):
    """结构闸：括号配平 + **空操作数**检测。

    ★ 空操作数是那次事故的真实形态：`cond ? a : ]` —— `?`/`:` 的**数量是平的**
    （两个 `?` 对两个 `:`），所以任何"数三元个数"的判据都抓不到它；抓到它的只能是
    "这个 `:` 后面紧跟 `]`，即 else 分支没有操作数"。
    """
    problems = []
    toks = _tokenize(src)
    CLOSERS = (']', ')', '}')
    SEPS = (',', ';')
    for idx, (tok, ln) in enumerate(toks):
        if tok == 'ERROR':
            problems.append(ln)
            continue
        if tok not in ('?', ':', ']', ')', '}'):
            continue
        if tok in ('?', ':'):
            nxt = toks[idx + 1][0] if idx + 1 < len(toks) else None
            if nxt is None:
                problems.append('第 %d 行：`%s` 之后文件结束，缺少操作数' % (ln, tok))
            elif nxt in CLOSERS or nxt in SEPS or nxt == ':':
                problems.append(
                    '第 %d 行：`%s` 之后紧跟 %r —— 缺少操作数'
                    '（条件表达式缺 else 分支的典型形态）' % (ln, tok, nxt))
    # 括号配平
    stack = []
    pairs = {')': '(', ']': '[', '}': '{'}
    for tok, ln in toks:
        if tok in ('(', '[', '{'):
            stack.append((tok, ln))
        elif tok in pairs:
            if not stack:
                problems.append('第 %d 行：多余的 %r' % (ln, tok))
            elif stack[-1][0] != pairs[tok]:
                problems.append('第 %d 行：%r 与第 %d 行的 %r 不匹配'
                                % (ln, tok, stack[-1][1], stack[-1][0]))
                stack.pop()
            else:
                stack.pop()
    for tok, ln in stack:
        problems.append('第 %d 行：%r 未闭合' % (ln, tok))
    return problems


def _find_js_engine():
    for name in ('node', 'nodejs', 'bun', 'deno'):
        path = shutil.which(name)
        if path:
            return path
    # DSH 桌面端自带 Node（ELECTRON_RUN_AS_NODE 下等同 node）——本机可用但不是仓库依赖。
    for candidate in ('/opt/DSH NEXT/dsh-desktop-next',):
        if os.path.isfile(candidate):
            return candidate
    return None


@pytest.mark.parametrize('name', SCRIPTS)
def test_served_scripts_are_structurally_sound(name):
    src = open(os.path.join(ASSETS, name), encoding='utf-8').read()
    problems = _scan(src)
    assert not problems, '%s 结构错误（浏览器会整份不执行，页面表现为全空）：\n  %s' % (
        name, '\n  '.join(problems))


def test_scan_catches_the_dangling_ternary_that_broke_the_form():
    """回归：`... ? (a ? b : c) :]` —— 外层三元缺 else，曾让整页表单空白。"""
    # 事故原文：`?`/`:` 数量是平的，只有"冒号后紧跟 ]"能抓。
    broken = ("const detail = [observing ? `判定：${judged}` : '',\n"
              "    data.reason ? (observing ? '命令未改写' : data.reason) :]"
              ".filter(Boolean).join(' ');\n")
    problems = _scan(broken)
    assert problems, '悬空三元必须被抓到，否则本闸门对那次事故无效'
    assert any('缺少操作数' in p for p in problems), problems


def test_scan_accepts_valid_constructs():
    """合法但容易误判的写法必须通过：模板串、正则、对象字面量、嵌套三元。"""
    ok = (
        "const a = `x${y ? 'p' : 'q'}z`;\n"
        "const r = /[/]?a:b/g;\n"
        "const o = {k: 1, 'k2': 2};\n"
        "const t = c ? (d ? 1 : 2) : (e ? 3 : 4);\n"
        "// 注释里的 ? 和 ] 不算\n"
        "/* 块注释 ] ? } */\n"
    )
    assert _scan(ok) == []


def test_static_asset_manifest_matches_directory():
    """`STATIC` 登记的文件必须真实存在——否则页面会 404 且只表现为空白。"""
    for name in SERVED:
        assert os.path.isfile(os.path.join(ASSETS, name)), '工作台静态资源缺失：%s' % name


def test_engine_parses_when_available():
    """有引擎时做真解析；没有则**显式跳过**并说明原因，不静默放过。"""
    engine = _find_js_engine()
    if not engine:
        pytest.skip('本机无 JS 引擎（node/bun/deno），只做了结构闸；'
                    '真解析需要引擎，不得据此认为已完整验证')
    for name in SCRIPTS:
        path = os.path.join(ASSETS, name)
        script = ('const fs=require("fs"),vm=require("vm");'
                  'new vm.Script(fs.readFileSync(process.argv[1],"utf8"),'
                  '{filename:process.argv[1]});')
        with tempfile.NamedTemporaryFile('w', suffix='.js', delete=False) as fh:
            fh.write(script)
            helper = fh.name
        try:
            env = dict(os.environ, ELECTRON_RUN_AS_NODE='1')
            proc = subprocess.run([engine, helper, path], capture_output=True, text=True,
                                  timeout=60, env=env)
        finally:
            os.unlink(helper)
        assert proc.returncode == 0, '%s 无法解析：\n%s' % (name, proc.stderr[:800])
