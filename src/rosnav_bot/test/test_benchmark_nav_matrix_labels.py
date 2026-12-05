"""benchmark_nav_matrix.sh: a combo listed twice must get a distinct label (BUGS.md bug 5), else run 2 deletes run 1's logs."""
import os
import subprocess
import unittest

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'benchmark_nav_matrix.sh')


def labels(*combos):
    r = subprocess.run(['bash', SCRIPT, 'cafe', *combos], env={**os.environ, 'LABELS_ONLY': '1'},
                       capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return r.stdout.split()


class TestLabels(unittest.TestCase):
    def test_unique_when_repeated(self):
        out = labels('navfn:dwb', 'navfn:dwb', 'smac2d:dwb', 'navfn:dwb')
        self.assertEqual(out, ['navfn_dwb', 'navfn_dwb_run2', 'smac2d_dwb', 'navfn_dwb_run3'])
        self.assertEqual(len(set(out)), len(out))

    def test_single_runs_keep_old_label(self):
        self.assertEqual(labels('navfn:mppi', 'navfn:rpp'), ['navfn_mppi', 'navfn_rpp'])


if __name__ == '__main__':
    unittest.main()
