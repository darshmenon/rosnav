"""compare_trackers.py rejects unknown path/controller names with a usage error, not a KeyError traceback."""
import os
import subprocess
import sys

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'compare_trackers.py')


def _run(*args):
    return subprocess.run([sys.executable, _S, *args], capture_output=True, text=True, timeout=60)


def test_unknown_path_is_a_usage_error():
    r = _run('--paths', 'nonexistent', '--runs', '1')
    assert r.returncode == 2 and 'unknown' in r.stderr and 'KeyError' not in r.stderr


def test_unknown_controller_and_bad_runs_are_usage_errors():
    assert _run('--controllers', 'foo').returncode == 2
    assert _run('--runs', '0').returncode == 2
