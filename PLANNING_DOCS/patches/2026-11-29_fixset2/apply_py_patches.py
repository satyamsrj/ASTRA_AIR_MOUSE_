#!/usr/bin/env python3
"""apply_py_patches.py <mirror> <fix-dir>...: apply the python-tree parts of each patch.diff (in
order, with `patch -p1`) to the scratch mirror. Hunks for other paths (fuel C++, yaml of
symlinked packages) are skipped on purpose: those are symlinks into the repo."""
import re, subprocess, sys
ok = ('catkin_ws/src/nidar_mission_bt/', 'catkin_ws/src/nidar_config/', 'catkin_ws/src/nidar_perception/',
      'catkin_ws/src/nidar_safety/', 'tools/',
      'catkin_ws/src/fuel/fuel_planner/exploration_manager/', 'catkin_ws/src/fuel/fuel_planner/active_perception/')
mirror, fixes = sys.argv[1], sys.argv[2:]
for d in fixes:
    txt = open(d + '/patch.diff').read()
    parts = re.split(r'(?m)^(?=--- )', txt)
    for part in parts:
        m = re.match(r'--- (?:a/|/dev/null)(\S*)\n\+\+\+ b/(\S+)', part)
        if not m:
            continue
        path = m.group(2)
        if not path.startswith(ok):
            continue
        r = subprocess.run(['patch', '-p1', '--no-backup-if-mismatch', '-d', mirror], input=part,
                           universal_newlines=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if r.returncode:
            print('PATCH FAIL', d, path, r.stdout); sys.exit(1)
print('applied', fixes)
