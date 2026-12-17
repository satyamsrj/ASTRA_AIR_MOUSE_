#!/bin/bash
# mkpatch.sh <dir>: regenerate patch.diff (apply with `git apply` / `patch -p1` from the repo root)
d=$1; cd $d; : > patch.diff
for f in $(cd new && find . -type f | sed 's|^\./||' | sort); do
  if [ -e orig/$f ]; then diff -u --label a/$f --label b/$f orig/$f new/$f >> patch.diff
  else diff -u --label /dev/null --label b/$f /dev/null new/$f >> patch.diff; fi; done
true
