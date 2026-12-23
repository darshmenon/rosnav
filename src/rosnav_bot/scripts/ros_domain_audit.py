#!/usr/bin/env python3
"""ros_domain_audit: list running processes grouped by ROS_DOMAIN_ID (read-only, never kills anything).

Why: leftover sim/nav nodes from earlier runs on other domains ate CPU and made every benchmark look ~10x slower
(todo.md, 'Machine hygiene'). Run this before a benchmark; stop a stale domain by hand with local/devtools/stop_domain.sh.

  python3 ros_domain_audit.py [--mine DOMAIN]
Prints one line per domain: process count, resident MB, and the first few command names.
Processes with no ROS_DOMAIN_ID in their environment count as domain 0 (the ROS default) only if they look like ROS
(ros2 / gz / rviz / nav2 / ruby gz / *_node); everything else is ignored. Exit code 1 if --mine is given and any other
domain has processes, so a bench script can refuse to start.
Only processes whose /proc/PID/environ you can read (your own) are seen."""
from __future__ import annotations

import argparse
import os
import re
import sys

ROS_HINT = re.compile(r'(ros2|/opt/ros/|\bgz\b|gzserver|gzclient|ruby.*gz|rviz|nav2|slam_toolbox|rtabmap|_node\b|component_container)')

SHELLS = {'bash', 'sh', 'zsh', 'dash', 'fish', 'tmux', 'ssh', 'sudo'}


def parse_environ(raw: bytes) -> dict:
    """Split a /proc/PID/environ blob (NUL separated KEY=VALUE) into a dict; malformed entries are skipped."""
    out = {}
    for item in raw.split(b'\0'):
        if b'=' in item:
            k, v = item.split(b'=', 1)
            out[k.decode('utf-8', 'replace')] = v.decode('utf-8', 'replace')
    return out


def domain_of(env: dict, cmdline: str):
    """ROS domain of a process: its ROS_DOMAIN_ID, else 0 if it looks like a ROS process, else None (ignore)."""
    d = env.get('ROS_DOMAIN_ID')
    if d is not None and d.strip().lstrip('-').isdigit():
        return int(d)
    if os.path.basename(cmdline.split(' ')[0]) in SHELLS:
        return None  # a shell whose command text merely mentions ros2 is not a ROS process
    return 0 if ROS_HINT.search(cmdline) else None


def group_by_domain(procs):
    """procs: iterable of dicts {pid, domain, cmd, rss_mb}. Returns {domain: {'n', 'rss_mb', 'cmds': [...], 'pids': [...]}}."""
    g = {}
    for p in procs:
        if p['domain'] is None:
            continue
        e = g.setdefault(p['domain'], dict(n=0, rss_mb=0.0, cmds=[], pids=[]))
        e['n'] += 1
        e['rss_mb'] += p.get('rss_mb', 0.0)
        e['pids'].append(p['pid'])
        name = os.path.basename(p['cmd'].split(' ')[0]) if p['cmd'] else '?'
        if name not in e['cmds']:
            e['cmds'].append(name)
    return g


def scan(proc='/proc', skip_pid=None):
    skip_pid = os.getpid() if skip_pid is None else skip_pid
    page_mb = os.sysconf('SC_PAGE_SIZE') / 1048576.0
    for name in os.listdir(proc):
        if not name.isdigit() or int(name) == skip_pid:
            continue
        try:
            env = parse_environ(open(f'{proc}/{name}/environ', 'rb').read())
            cmd = open(f'{proc}/{name}/cmdline', 'rb').read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()
            rss = int(open(f'{proc}/{name}/statm').read().split()[1]) * page_mb
        except (OSError, ValueError, IndexError):
            continue
        if 'ros_domain_audit' in cmd:
            continue
        yield dict(pid=int(name), domain=domain_of(env, cmd), cmd=cmd, rss_mb=rss)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mine', type=int, default=None, help='the domain you are about to use; others are reported as stale')
    a = ap.parse_args(argv)
    g = group_by_domain(scan())
    if not g:
        print('no ROS processes visible')
        return 0
    for d in sorted(g):
        e = g[d]
        tag = '  <- yours' if d == a.mine else ''
        print(f"domain {d:>3}: {e['n']:>3} procs  {e['rss_mb']:>7.0f} MB  {', '.join(e['cmds'][:5])}{tag}")
    stale = [d for d in g if a.mine is not None and d != a.mine]
    if stale:
        print(f'stale domains: {sorted(stale)} (stop one with: local/devtools/stop_domain.sh <domain>)', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
