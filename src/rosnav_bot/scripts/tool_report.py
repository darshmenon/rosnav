#!/usr/bin/env python3
"""Summarise the doctor JSON lines recorded beside a trial: WARN/ERROR codes and how many reports carried each."""
import collections
import glob
import json
import os
import sys


def summarize(lines):
    """-> (number of reports, {(level, code): reports carrying it}). Unparsable lines are ignored."""
    reports, codes = 0, collections.Counter()
    for line in lines:
        try:
            found = json.loads(line)['findings']
        except (ValueError, KeyError, TypeError):
            continue
        reports += 1
        codes.update({(f.get('level'), f.get('code')) for f in found if f.get('level') in ('WARN', 'ERROR')})
    return reports, dict(codes)


def line_for(name, reports, codes):
    if not reports:
        return f'[tools] {name}: no reports (did not run, or stopped before its first report)'
    body = ', '.join(f'{lvl} {code} x{n}' for (lvl, code), n in sorted(codes.items())) or 'no WARN/ERROR'
    return f'[tools] {name}: {reports} reports; {body}'


def main(argv=None):
    directory = (argv or sys.argv[1:])[0]
    for path in sorted(glob.glob(os.path.join(directory, '*.jsonl'))):
        with open(path, errors='replace') as f:
            print(line_for(os.path.basename(path)[:-6], *summarize(f)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
