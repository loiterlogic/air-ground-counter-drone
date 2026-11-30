"""Regression for the retired live calibration entry point (ADR-0020)."""
from pathlib import Path


def test_unsafe_live_calibration_is_not_executable_from_checks():
    entry = Path(__file__).resolve().parents[1] / 'check_safety_calibration.py'
    # Being hidden from run_all is insufficient: the script was directly runnable.
    assert not entry.exists() and not entry.is_symlink()
