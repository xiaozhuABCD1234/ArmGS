#!/bin/sh
set -eu
"$1" --preview > "$TEST_TMPDIR/views.csv"
test "$(wc -l < "$TEST_TMPDIR/views.csv")" -eq 145
test "$(head -1 "$TEST_TMPDIR/views.csv")" = "azimuth_deg,elevation_deg"
rc=0
"$1" --invalid || rc=$?
test "$rc" -eq 2
