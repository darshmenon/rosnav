#!/usr/bin/env python3
"""Read-only preflight before a sim/benchmark run. Never kills or starts anything.

Prints PASS/WARN/FAIL lines, exits 1 on any FAIL.
Checks: free disk, MemAvailable, load average (same 8 limit as bench_load_guard.sh),
rosbag2_py import, ROS_DOMAIN_ID, leftover sim/ROS processes on this domain.
"""
import os
import re
import shutil
import sys

DISK_FAIL_GB, DISK_WARN_GB = 15.0, 25.0
MEM_FAIL_GB, MEM_WARN_GB = 3.0, 5.0
LOAD_WARN = float(os.environ.get("BENCH_MAX_LOAD", "8"))
# installed ROS executables: apt (/opt/ros/<distro>/lib|bin) and colcon (install[/<pkg>]/lib/<pkg>/<exe>)
ROS_EXE = re.compile(r"^/opt/ros/[^/]+/(lib|bin)/|/install/(?:[^/]+/)?lib/[^/]+/[^/]+$")
SIM_NAMES = ("rviz2", "ros2", "gzserver", "gzclient")


def parse_meminfo(text):
    """Return {key: kB int} from /proc/meminfo text."""
    out = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        parts = v.split()
        if parts and parts[0].isdigit():
            out[k.strip()] = int(parts[0])
    return out


def classify_disk(free_gb):
    if free_gb < DISK_FAIL_GB:
        return "FAIL"
    return "WARN" if free_gb < DISK_WARN_GB else "PASS"


def classify_mem(avail_gb):
    if avail_gb < MEM_FAIL_GB:
        return "FAIL"
    return "WARN" if avail_gb < MEM_WARN_GB else "PASS"


def classify_load(load1, limit=LOAD_WARN):
    return "WARN" if load1 > limit else "PASS"


def classify_domain(value):
    if value is None or value == "":
        return "FAIL"
    return "WARN" if value.strip() == "0" else "PASS"


def is_sim_cmdline(args):
    """True for gz sim / ign gazebo / rviz2 / ros2 commands and for installed ROS nodes (nav2, slam_toolbox,
    bridges, workspace scripts). The program is argv[0], or the script behind a python/ruby interpreter; other
    arguments are not searched, so a shell or editor that only mentions ros2 does not match."""
    if not args:
        return False
    i = 0
    if os.path.basename(args[0]).startswith(("python", "ruby")):
        i = 1
        while i < len(args) and args[i].startswith("-"):
            if args[i] in ("-c", "-m"):
                return False
            i += 1
    if i >= len(args):
        return False
    exe, name = args[i], os.path.basename(args[i])
    if name in SIM_NAMES or ROS_EXE.search(exe):
        return True
    return (name, args[i + 1:i + 2]) in (("gz", ["sim"]), ("ign", ["gazebo"]))


def parse_environ_domain(raw):
    for item in raw.split(b"\0"):
        if item.startswith(b"ROS_DOMAIN_ID="):
            return item.split(b"=", 1)[1].decode(errors="replace")
    return None


def find_leftovers(domain, proc="/proc"):
    found = []
    for pid in os.listdir(proc):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            with open(f"{proc}/{pid}/cmdline", "rb") as f:
                args = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
            if not is_sim_cmdline(args):
                continue
            with open(f"{proc}/{pid}/environ", "rb") as f:
                d = parse_environ_domain(f.read())
        except OSError:
            continue  # other user / vanished
        if d == domain:
            found.append((pid, " ".join(args)[:100]))
    return found


def run():
    res = []
    ws = os.path.dirname(os.path.abspath(__file__))
    free = shutil.disk_usage(ws).free / 1e9
    res.append((classify_disk(free), f"disk free {free:.1f} GB (FAIL<{DISK_FAIL_GB:g}, WARN<{DISK_WARN_GB:g})"))
    try:
        with open("/proc/meminfo") as f:
            kb = parse_meminfo(f.read()).get("MemAvailable", 0)
        av = kb / 1048576
        res.append((classify_mem(av), f"MemAvailable {av:.1f} GB (FAIL<{MEM_FAIL_GB:g}, WARN<{MEM_WARN_GB:g})"))
    except OSError as e:
        res.append(("WARN", f"cannot read /proc/meminfo: {e}"))
    l1 = os.getloadavg()[0]
    res.append((classify_load(l1), f"load1 {l1:.2f} (WARN>{LOAD_WARN:g}, one sim adds ~10)"))
    try:
        import rosbag2_py  # noqa: F401
        res.append(("PASS", f"rosbag2_py imports with {sys.executable}"))
    except Exception:
        distro = os.environ.get("ROS_DISTRO", "<distro>")
        res.append(("WARN", f"rosbag2_py not importable with {sys.executable}; "
                    f"source /opt/ros/{distro}/setup.bash and use /usr/bin/python3"))
    dom = os.environ.get("ROS_DOMAIN_ID")
    st = classify_domain(dom)
    msg = {"FAIL": "ROS_DOMAIN_ID not set (pick a unique one, shared machine)",
           "WARN": "ROS_DOMAIN_ID=0 (shared machine, use your own)",
           "PASS": f"ROS_DOMAIN_ID={dom}"}[st]
    res.append((st, msg))
    if dom:
        left = find_leftovers(dom)
        if left:
            res.append(("WARN", f"{len(left)} sim/ROS process(es) already on domain {dom} (not killed):"))
            res.extend(("WARN", f"  pid {p}: {c}") for p, c in left)
        else:
            res.append(("PASS", f"no sim/ROS processes on domain {dom}"))
    return res


def main():
    res = run()
    for st, msg in res:
        print(f"{st:4} {msg}")
    return 1 if any(s == "FAIL" for s, _ in res) else 0


if __name__ == "__main__":
    sys.exit(main())
