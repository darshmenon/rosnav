"""tool_report summaries and the tool_checks.sh on/off and missing-tool paths (no ROS, no sim)."""
import json
import os
import subprocess
import sys

SCRIPTS = os.path.join(os.path.dirname(__file__), '..', 'scripts')
sys.path.insert(0, SCRIPTS)
import tool_report as tr  # noqa: E402


def test_counts_reports_per_code_and_ignores_ok_and_garbage():
    rep = json.dumps({'findings': [{'level': 'WARN', 'code': 'A'}, {'level': 'WARN', 'code': 'A'},
                                   {'level': 'OK', 'code': 'HEALTHY'}, {'level': 'ERROR', 'code': 'B'}]})
    n, codes = tr.summarize([rep, 'noise', '{}', rep])
    assert n == 2 and codes == {('WARN', 'A'): 2, ('ERROR', 'B'): 2}


def test_no_reports_is_not_called_healthy():
    assert 'no reports' in tr.line_for('nav2_doctor', 0, {})
    assert 'no WARN/ERROR' in tr.line_for('nav2_doctor', 3, {})


def _bash(cmd, **env):
    return subprocess.run(['bash', '-c', f'set -u; source {SCRIPTS}/tool_checks.sh; {cmd}'], capture_output=True,
                          text=True, env=dict(os.environ, **env), timeout=30)


def test_disabled_and_missing_tool_do_not_fail_the_run(tmp_path):
    off = _bash(f'tool_checks_start {tmp_path}/a; tool_checks_stop; echo done', TOOLS='0')
    assert off.returncode == 0 and off.stdout.strip() == 'done' and not (tmp_path / 'a').exists()
    gone = _bash(f'tool_checks_start {tmp_path}/b; tool_checks_stop; echo done', NAV2_DOCTOR_SRC=str(tmp_path / 'no'))
    assert gone.returncode == 0 and 'skipped' in gone.stdout and 'done' in gone.stdout
