#!/bin/sh
# Plain mruby: the parser check, example/device_check.rb on the simulator,
# then hosttest/mruby_check.rb with the fan fixture and the simulator, on a
# mruby built with hosttest/build_config.rb. The simulator is CRuby
# (sim/tsd_sim.rb), serving a pty in real time.
#
#   MRUBY=<mruby>/build/host/bin/mruby hosttest/run_mruby.sh
#
# Exits 0 when everything passed; the last line is then "ALL TESTS PASSED".
set -e

DIR=$(cd "$(dirname "$0")" && pwd)
MRUBY=${MRUBY:?set MRUBY to a mruby built with hosttest/build_config.rb}
RUBY=${RUBY:-ruby}
TMP=$(mktemp -d "${TMPDIR:-/tmp}/pono_tsd_mruby.XXXXXX")
SIM=
cleanup() {
  if [ -n "$SIM" ]; then
    kill "$SIM" 2>/dev/null || true
    # Reap it here, so that no "Terminated" line follows the result.
    wait "$SIM" 2>/dev/null || true
  fi
  rm -rf "$TMP"
}
trap cleanup EXIT

echo "--- parser_check"
out=$("$MRUBY" "$DIR/parser_check.rb")
echo "$out"
echo "$out" | grep -q "ALL OK"

# The simulator prints the path of its pty, then serves it until killed.
"$RUBY" "$DIR/../sim/tsd_sim.rb" pty --rate 200 > "$TMP/sim.out" 2>&1 &
SIM=$!
i=0
while [ ! -s "$TMP/sim.out" ] && [ "$i" -lt 100 ]; do
  sleep 0.1
  i=$((i + 1))
done
PTY=$(head -n 1 "$TMP/sim.out")
case "$PTY" in
  /dev/*) ;;
  *) echo "the simulator did not start: $(cat "$TMP/sim.out")"; exit 1 ;;
esac

echo "--- example/device_check.rb (the simulator on $PTY)"
"$MRUBY" "$DIR/../example/device_check.rb" "$PTY" 1 > "$TMP/device.log" 2>&1 || true
cat "$TMP/device.log"
[ "$(tail -n 1 "$TMP/device.log")" = "DEVICE CHECK OK" ]

echo "--- mruby_check (fixture_fan.rb; the simulator on $PTY)"
cat "$DIR/fixture_fan.rb" "$DIR/mruby_check.rb" > "$TMP/check.rb"
"$MRUBY" "$TMP/check.rb" "$PTY" > "$TMP/check.log" 2>&1 || true
cat "$TMP/check.log"
[ "$(tail -n 1 "$TMP/check.log")" = "ALL TESTS PASSED" ]
