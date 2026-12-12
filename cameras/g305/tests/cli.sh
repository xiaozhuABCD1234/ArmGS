#!/bin/sh
set -eu
"$1" --help
rc=0
"$1" --capture "$TEST_TMPDIR/unused" --count 0 2>"$TEST_TMPDIR/err" || rc=$?
test "$rc" -eq 1
grep -q "Expected positive integer" "$TEST_TMPDIR/err"
