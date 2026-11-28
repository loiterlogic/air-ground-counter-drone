#!/usr/bin/env python3
"""`scripts/` 索引自动核对 —— 索引漂移即测试失败。

**为什么存在**：`scripts/` 的问题从来不是"脚本太多"，而是**索引与实际不一致**。
靠纪律不可持续，故用测试拦：`scripts/README.md` 登记的角色表必须与目录实况一致。

**核对的是三方，不是镜像**：

 1. **文件系统** —— `scripts/` 下每个目录里的执行脚本；
 2. **README 索引** —— 从 markdown 表格里解析出被登记的文件名（不是硬编码清单）；
 3. **角色白名单** —— 每个子目录的**精确集合**，新增必须显式登记。

第 3 点是"防漏记"的关键：只比对"README 表 == 目录内容"会漏掉一种漂移——
**新脚本被加进目录、同时也加了 README 行，但没人问过它该不该在那儿**。
白名单是人工判定过的第二配置文件，多一个即失败，逼迫新增者先分类（[ADR-0052](../../../docs/adr/0052-script-single-tree-and-base-lib.md#top)）。

**失败时的输出**：打印缺失 / 多余 / 未登记的完整差异清单，说明该改哪里，
而不是只报一句 assert 失败。

不启动外部进程、不读 ROS、不联网，纯静态。

运行：
  python3 -m pytest scripts/checks/self/test_scripts_index.py -q
"""

from __future__ import annotations

import re
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[2]
README = SCRIPTS / 'README.md'

# --------------------------------------------------------------------------------------
# 第二配置文件：每个角色目录允许的执行脚本（精确集合）
# --------------------------------------------------------------------------------------
# 判定依据见 ADR-0052(b)：lib 是库、checks 是判据、run 是入口、tools 是人工工具。
ROLE_DIRS = {
    'lib': frozenset({
        'checklib.py',              # 断言/读取/分类/落盘（唯一共享实现）
        'grid_geometry.py',         # 栅格几何度量
        'map_stability_recompute.py',  # 地图稳定性重算
        'perception_quality.py',    # 感知质量集合级诊断
        'planning_metrics.py',
    }),
    'run': frozenset({
        'run_all.py',
        'run_evidence_checks.py',
        'run_full_regression.py',
        'run_regression_matrix.py',
        'run_smoke.py',
    }),
    'tools': frozenset({
        'adr_index.py',
        'dep_audit.py',
        'episode_runner.py',
        'evidence_archive.py',
        'gen_dense_map.py',
        'gui_renderer_evidence.py',
        'lock_px4_failsafe_params.sh',
        'p1_confirmation.py',
        'p1_mode_equivalence.py',
        'p1_sigma_pilot.py',
        'planner_replay_grid.py',
        'planning_metrics_report.py',
        'reclaim_evidence.py',
        'target_driver.py',
        'third_party_asset_check.py',
        'toolchain_pin_check.py',
        'toolchain_root_check.py',
    }),
    'checks': frozenset({
        'check_action_direction_escape.py',
        'check_adr_self_containment.py',
        'check_build_type_consistency.py',
        'check_config_orphans.py',
        'check_contact_channel_live.py',
        'check_conventions_normative.py',
        'check_dds_contract.py',
        'check_dense_map_layout.py',
        'check_doc_counts.py',
        'check_docs_current_state.py',
        'check_entry_syntax.py',
        'check_experiments_layout.py',
        'check_plan_dir.py',
        'check_pursuit_closed_loop.py',
        'check_scene_geometry.py',
        'check_lifecycle_bond_stop.py',
        'check_safety_calibration.py',
        'check_safety_layer_live.py',
        'check_safety_tiers_escape.py',
        'check_sparse_map_layout.py',
    }),
    'checks/docs': frozenset({
        'docs_link_check.py',
        'docs_tooling_check.py',
    }),
    'tools/maps': frozenset({
        'gen_sparse_map.py',
    }),
    'tracking': frozenset({
        'alpha_beta_mc.py',
        'track_err_probe.py',
    }),
    'checks/self': frozenset({
        'test_branch_ledger.py',
        'test_planner_param_mapping.py',
        'test_recovery_criteria_parity.py',
        'test_capture_run_closeout.py',
        'test_campaign_naming_source.py',
        'test_comment_headers.py',
        'test_composition_facade.py',
        'test_dds_contract_guard.py',
        'test_dds_transport.py',
        'test_demo_entry.py',
        'test_demo_observability.py',
        'test_episode_runner_labels.py',
        'test_evidence_archive.py',
        'test_full_chain_seed_protocol.py',
        'test_gui_render_backend.py',
        'test_gui_renderer_evidence.py',
        'test_gazebo_vehicle_visuals.py',
        'test_grid_geometry.py',
        'test_guard_bypasses.py',
        'test_ground_margin_consistency.py',
        'test_map_stability_recompute.py',
        'test_nadir_camera_contract.py',
        'test_p1_confirmation.py',
        'test_p1_mode_equivalence.py',
        'test_p1_sigma_pilot.py',
        'test_perception_map_consistency.py',
        'test_perception_quality_diagnostics.py',
        'test_planning_metrics.py',
        'test_reference_discipline.py',
        'test_retirement_ledger.py',
        'test_root_self_location.py',
        'test_rviz_config_contract.py',
        'test_scripts_index.py',
        'test_startup_readiness_gates.py',
        'test_structure_diagram.py',
        'test_target_motion_epicycle.py',
        'test_target_motion_irregular.py',
        'test_toolchain_pin_check.py',
        'test_track_err_probe.py',
        'test_workbench_assets.py',
        'test_workbench_modules.py',
        'test_workbench_run_meta_copy.py',
        'test_workbench_safety_mode.py',
        'test_workbench_speed.py',
        'test_viz_markers_style.py',
        'test_viz_registration.py',
    }),
    # demo/ 是运行编排，不是脚本索引的对象（ADR-0052(b)）。
}

TOP_LEVEL_LIMIT = 20
CHECKS_LIMIT = 22
LIB_LIMIT = 5

EXEC_SUFFIXES = ('.py', '.sh')
# markdown 表格单元格里的脚本引用：`name.py` / [`name.py`](name.py) / `scripts/x/name.sh`
CELL_SCRIPT_RE = re.compile(r'`([A-Za-z0-9_][A-Za-z0-9_.-]*\.(?:py|sh))`')
LINK_SCRIPT_RE = re.compile(r'\]\(([A-Za-z0-9_./-]+\.(?:py|sh))\)')


# --------------------------------------------------------------------------------------
# 解析助手
# --------------------------------------------------------------------------------------

def _scripts_in(rel: str) -> set[str]:
    """目录**顶层**的执行脚本文件名集合（不递归、跳过 __pycache__）。"""
    directory = SCRIPTS / rel
    if not directory.is_dir():
        return set()
    return {p.name for p in directory.iterdir() if p.is_file() and p.suffix in EXEC_SUFFIXES}


def _fail(msg: str) -> None:
    raise AssertionError(msg)


def _fmt(names) -> str:
    names = sorted(names)
    return '（空）' if not names else '\n'.join('  - %s' % n for n in names)


# --------------------------------------------------------------------------------------
# 1. 顶层只留 README 与角色目录
# --------------------------------------------------------------------------------------

def test_top_level_has_no_loose_scripts():
    """`scripts/` 顶层不得再平铺执行脚本；一律按角色入子目录。"""
    stray = _scripts_in('')
    assert not stray, (
        'scripts/ 顶层出现未分类的脚本（按 ADR-0052 归入 checks/run/tools/lib）：\n%s'
        % _fmt(stray))


def test_top_level_dir_count_under_limit():
    """顶层目录数量受控（新增顶层目录需要 ADR，见 ADR-0052(i)）。"""
    dirs = sorted(p.name for p in SCRIPTS.iterdir()
                  if p.is_dir() and not p.name.startswith(('__', '.')))
    assert len(dirs) <= TOP_LEVEL_LIMIT, (
        'scripts/ 顶层目录 %d 个，超过 %d：%s' % (len(dirs), TOP_LEVEL_LIMIT, dirs))


# --------------------------------------------------------------------------------------
# 2. 每个角色目录：精确集合
# --------------------------------------------------------------------------------------

def test_role_dirs_match_curated_sets():
    """每个角色目录的执行脚本必须**恰好**等于登记集合（多一个/少一个都失败）。"""
    problems = []
    for rel, expected in sorted(ROLE_DIRS.items()):
        actual = _scripts_in(rel)
        missing = expected - actual
        extra = actual - expected
        if missing:
            problems.append('%s/ 缺少已登记文件：\n%s' % (rel, _fmt(missing)))
        if extra:
            problems.append('%s/ 出现未分类文件（先定角色，再改本白名单）：\n%s'
                            % (rel, _fmt(extra)))
    assert not problems, '\n\n'.join(problems)


def test_lib_and_checks_limits():
    """`lib/` ≤5 个模块、`checks/` ≤22 个判据（ADR-0052(d)(i)）。"""
    libs = [p for p in (SCRIPTS / 'lib').iterdir()
            if p.is_file() and p.suffix == '.py' and not p.name.startswith('__')]
    assert len(libs) <= LIB_LIMIT, 'scripts/lib %d 个模块，超过上限 %d' % (len(libs), LIB_LIMIT)
    checks = _scripts_in('checks')
    assert len(checks) <= CHECKS_LIMIT, (
        'scripts/checks %d 个判据，超过上限 %d' % (len(checks), CHECKS_LIMIT))


# --------------------------------------------------------------------------------------
# 3. README 索引：登记集合 == 实际集合
# --------------------------------------------------------------------------------------

def test_readme_documents_every_role_dir():
    """`scripts/README.md` 必须为每个顶层角色目录给出一句话职责。"""
    text = README.read_text(encoding='utf-8')
    top = ('lib', 'checks', 'run', 'tools', 'demo', 'tracking')
    missing = [rel for rel in top
               if '`%s/`' % rel not in text and '(%s/)' % rel not in text]
    assert not missing, 'scripts/README.md 未登记这些目录：\n%s' % _fmt(missing)


def test_readme_documents_every_script_with_purpose():
    """README 表里出现的每个脚本名，都必须能在文件系统里找到；反之亦然。"""
    text = README.read_text(encoding='utf-8')
    documented = set()
    for m in CELL_SCRIPT_RE.finditer(text):
        documented.add(Path(m.group(1)).name)
    for m in LINK_SCRIPT_RE.finditer(text):
        documented.add(Path(m.group(1)).name)
    # 逐文件登记的是角色脚本；`checks/self/` 是按目录登记的单测集合（31 个逐个列无信息量）。
    actual = set()
    for rel in ROLE_DIRS:
        if rel == 'checks/self':
            continue
        actual |= _scripts_in(rel)
    # 豁免：仓库根入口 `run_demo.sh`，以及 `checks/self/` 里的单测（按目录登记，逐文件豁免）。
    exempt = {'run_demo.sh'} | _scripts_in('checks/self')
    phantom = documented - actual - exempt
    assert not phantom, (
        'scripts/README.md 登记了不存在的脚本（索引漂移）：\n%s' % _fmt(phantom))
    undocumented = actual - documented
    assert not undocumented, (
        'scripts/README.md 漏记了脚本：\n%s' % _fmt(undocumented))
