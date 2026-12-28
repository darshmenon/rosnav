#!/usr/bin/env python3
"""Print the spawn pose of a world as `x y yaw`, from the table slam_nav.launch.py uses.

    world_spawn.py cafe          -> 0.0 -2.0 -1.57

Reads _WORLD_SPAWN_DEFAULTS / _GENERIC_SPAWN_DEFAULT from launch/slam_nav.launch.py, so the
benchmark scripts cannot drift from the launch file. Refuses (exit 3) a name with no
worlds/<name>.world, so a typo never silently gets the generic spawn. A world not in the table
gets the generic spawn and the source is printed on stderr, because that is the case that
bit the hospital run: benchmark.py's own defaults are the cafe pose.
"""
import importlib.util
import os
import sys

PKG = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')


def _launch_module():
    path = os.path.join(PKG, 'launch', 'slam_nav.launch.py')
    sys.path.insert(0, os.path.join(PKG, 'launch'))
    spec = importlib.util.spec_from_file_location('slam_nav_launch_for_spawn', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def spawn_for(world, worlds_dir=None):
    """(x, y, yaw, source) with source 'table' or 'generic'. ValueError if no such world."""
    worlds_dir = worlds_dir or os.path.join(PKG, 'worlds')
    if not os.path.isfile(os.path.join(worlds_dir, f'{world}.world')):
        raise ValueError(f'no worlds/{world}.world: cannot look up a spawn')
    mod = _launch_module()
    entry = mod._WORLD_SPAWN_DEFAULTS.get(world)
    src = 'table' if entry else 'generic'
    entry = entry or mod._GENERIC_SPAWN_DEFAULT
    return float(entry['x']), float(entry['y']), float(entry['yaw']), src


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print('usage: world_spawn.py WORLD', file=sys.stderr)
        return 2
    try:
        x, y, yaw, src = spawn_for(argv[0])
    except ValueError as e:
        print(f'error: {e}', file=sys.stderr)
        return 3
    if src == 'generic':
        print(f'note: {argv[0]} has no entry in the spawn table; using the generic spawn', file=sys.stderr)
    print(x, y, yaw)
    return 0


if __name__ == '__main__':
    sys.exit(main())
