import shutil
import subprocess
import sys
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/tools/evidence_archive.py'


def test_archive_stays_in_the_script_checkout(tmp_path):
    checkout, neighbor = tmp_path / 'checkout', tmp_path / 'neighbor'
    script = checkout / 'scripts/tools/evidence_archive.py'
    script.parent.mkdir(parents=True)
    shutil.copyfile(SCRIPT, script)

    for root in (checkout, neighbor):
        metrics = root / 'experiments/campaign/run/metrics'
        metrics.mkdir(parents=True)
        (metrics / 'summary.json').write_text('{}\n')

    (checkout / 'experiments/linked-campaign').symlink_to(
        neighbor / 'experiments/campaign', target_is_directory=True)
    (checkout / 'experiments/campaign/linked-run').symlink_to(
        neighbor / 'experiments/campaign/run', target_is_directory=True)

    result = subprocess.run([sys.executable, str(script)], cwd=neighbor,
                            text=True, capture_output=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'archived=1' in result.stdout
    assert (checkout / 'experiments/campaign/run/config/evidence_manifest.json').is_file()
    assert (checkout / 'experiments/_archive/campaign/run.tar').is_file()
    assert not (neighbor / 'experiments/_archive').exists()
    assert not (neighbor / 'experiments/campaign/run/config').exists()


def test_archive_refuses_redirected_manifest(tmp_path):
    checkout = tmp_path / 'checkout'
    script = checkout / 'scripts/tools/evidence_archive.py'
    script.parent.mkdir(parents=True)
    shutil.copyfile(SCRIPT, script)
    run = checkout / 'experiments/campaign/run'
    run.mkdir(parents=True)
    outside = tmp_path / 'outside'
    outside.mkdir()
    (run / 'config').symlink_to(outside, target_is_directory=True)

    result = subprocess.run([sys.executable, str(script)], text=True, capture_output=True)
    assert result.returncode == 1
    assert '归档写入路径包含符号链接' in result.stdout
    assert not list(outside.iterdir())
    assert not (checkout / 'experiments/_archive').exists()
