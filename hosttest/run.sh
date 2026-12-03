#!/bin/sh
# Host-side test runner. Needs a POSIX picoruby build that includes
# picoruby-pono_tsd (parser test) and picoruby-dsp (pipeline test).
#
#   PICORUBY=../picoruby/bin/picoruby hosttest/run.sh
set -e

DIR=$(cd "$(dirname "$0")" && pwd)
PICORUBY=${PICORUBY:-$DIR/../../picoruby/bin/picoruby}

run() {
  echo "--- $1"
  out=$("$PICORUBY" "$2")
  echo "$out"
  echo "$out" | grep -q "ALL OK" || exit 1
}

run "parser_check" "$DIR/parser_check.rb"

# Each pipeline check reads SIM_META / SIM_BYTES from the fixture pasted in
# front of it.
with_fixture() {
  TMP=$(mktemp "${TMPDIR:-/tmp}/pono_tsd_pipeline.XXXXXX")
  cat "$DIR/$1" "$DIR/$2" > "$TMP"
  run "$2 ($1)" "$TMP"
  rm -f "$TMP"
}

with_fixture fixture_fan.rb pipeline_check.rb
with_fixture fixture_pendulum.rb pendulum_check.rb
with_fixture fixture_fall.rb fall_check.rb

echo "--- all suites passed"
