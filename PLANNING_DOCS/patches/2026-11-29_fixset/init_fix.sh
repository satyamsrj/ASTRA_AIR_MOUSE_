#!/bin/bash
# init_fix.sh <dir> <repo-relative files...>: copy originals into orig/ and new/
R=/home/developer/NIDAR; d=$1; shift
for f in "$@"; do mkdir -p $d/orig/$(dirname $f) $d/new/$(dirname $f); cp $R/$f $d/orig/$f; [ -e $d/new/$f ] || cp $R/$f $d/new/$f; done
