import re
import subprocess
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
GOLDEN_DIR = PACKAGE / 'test' / 'golden'

# ADR-0020: field types, names, order, defaults and constants are frozen.
FROZEN = (
    'AgcTaskState', 'AirObservationArray', 'ObstacleObservation', 'ObstacleTrack',
    'ObstacleTrackArray', 'SensorObservation', 'TargetObservation', 'TargetTrack',
    'TargetTrackArray',
)
# Keep old snapshots; changing a versioned contract requires a new VERSION and
# a new golden, not editing the snapshot for an already released version.
VERSIONED = (
    'AirControlPermit', 'AirTrajectoryCommand', 'AirVehicleStatus', 'GroundGoalStatus',
    'GroundNavigationMap', 'GroundOdomState', 'GroundSafetyStatus', 'MapEvidenceSnapshot',
    'SceneResetCommit',
)
UNVERSIONED = (
    'GroundMapSnapshot', 'GroundSafetyThresholds', 'MapSelfOcclusion', 'MapSourceStatus',
    'ObstacleFootprintArray', 'PerceptionCellMeta',
)
INTERFACES = (
    [('msg', name) for name in FROZEN + VERSIONED + UNVERSIONED]
    + [('action', 'RunMission'), ('srv', 'ResetScene'), ('srv', 'SimStep')]
)


def _declarations(text):
    # ros2 interface show uses tab-indented declarations for embedded types.
    # Preserve quoted default values (including '#'); ignore non-ABI comments.
    return [line.strip() for raw in text.splitlines() if not raw.startswith('\t')
            if (line := re.sub(r'''\s*#(?=(?:[^"']|"[^"]*"|'[^']*')*$).*''', '', raw)).strip()]


def _version(declarations):
    versions = [line for line in declarations if re.match(r'\w+\s+VERSION\s*=', line)]
    fields = [line for line in declarations if re.match(r'\w+\s+schema_version\b', line)]
    if not (versions or fields):
        return None
    assert len(versions) == len(fields) == 1, 'VERSION and schema_version must be paired'
    match = re.fullmatch(r'(uint(?:8|16|32|64))\s+VERSION\s*=\s*([1-9]\d*)', versions[0])
    assert match and fields[0].split() == [match[1], 'schema_version'], (
        'VERSION and schema_version must have the same unsigned integer type')
    return int(match[2])


def _golden(kind, name, declarations):
    version = _version(declarations) if kind == 'msg' else None
    if name in VERSIONED:
        assert version is not None, f'{name} must keep its version header'
        assert (GOLDEN_DIR / f'{name}.v1.txt').is_file(), f'{name} must keep its v1 snapshot'
        revisions = [int(p.name.split('.')[-2][1:])
                     for p in GOLDEN_DIR.glob(f'{name}.v[0-9]*.txt')]
        assert version == max(revisions), f'{name}: publish the latest VERSION with a golden'
        return GOLDEN_DIR / f'{name}.v{version}.txt'
    assert version is None, f'{name} must be explicitly classified as VERSIONED'
    suffix = '' if kind == 'msg' else f'.{kind}'
    return GOLDEN_DIR / f'{name}{suffix}.txt'


def test_interface_inventory():
    sources = {(kind, path.stem) for kind in ('msg', 'srv', 'action')
               for path in (PACKAGE / kind).glob(f'*.{kind}')}
    cmake = (PACKAGE / 'CMakeLists.txt').read_text(encoding='utf-8')
    registered = set(re.findall(r'^\s*"(msg|srv|action)/(\w+)\.\1"', cmake, re.MULTILINE))
    assert sources == set(INTERFACES) == registered


def test_versioned_interface_changes_need_a_new_snapshot(tmp_path, monkeypatch):
    monkeypatch.setitem(globals(), 'GOLDEN_DIR', tmp_path)
    (tmp_path / 'AirControlPermit.v1.txt').write_text('uint16 VERSION=1\nuint16 schema_version\n')
    updated = ['uint16 VERSION=2', 'uint16 schema_version']
    with pytest.raises(AssertionError, match='publish the latest VERSION with a golden'):
        _golden('msg', 'AirControlPermit', updated)
    v2 = tmp_path / 'AirControlPermit.v2.txt'
    v2.write_text('\n'.join(updated))
    assert _golden('msg', 'AirControlPermit', updated) == v2


@pytest.mark.parametrize('kind,name', INTERFACES)
def test_source_contract(kind, name):
    """Offline guard of the literal source declarations, independent of the ROS overlay."""
    source = (PACKAGE / kind / f'{name}.{kind}').read_text(encoding='utf-8')
    declarations = _declarations(source)
    golden = _golden(kind, name, declarations)
    assert declarations == _declarations(golden.read_text(encoding='utf-8')), golden


@pytest.mark.parametrize('kind,name', INTERFACES)
def test_installed_contract(kind, name):
    """CMake test: also check emitted ROS interfaces, including embedded fields."""
    result = subprocess.run(
        ['ros2', 'interface', 'show', f'agc_msgs/{kind}/{name}'],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    golden = _golden(kind, name, _declarations(result.stdout))
    assert result.stdout.strip() == golden.read_text(encoding='utf-8').strip(), golden
