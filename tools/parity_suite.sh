#!/usr/bin/env bash
# Flies a set of missions in the C++ simulator and checks that the browser
# engine (web/engine.js) produces the same flight for each one: truth,
# navigation estimate, event log and outcome. Used by CI.
#
# Usage: tools/parity_suite.sh [path/to/lettuce]
set -euo pipefail

BIN=${1:-./build/lettuce}
DIR=$(mktemp -d)
trap 'rm -rf "$DIR"' EXIT

scenarios=(
  ""
  "--wind 6 -3"
  "--wind -4 7 --euler"
  "--no-sensors"
  "--direct --wind 6 -3"
  "--gusts 2 --wind 5 2"
  "--seed 7 --gusts 3"
  "--fault gpsLoss 60 15"
  "--fault gpsLoss 60 0"
  "--wind 6 -3 --fault gpsLoss 60 0"
  "--wind 6 -3 --fault gpsLoss 50 20"
  "--fault linkLoss 80 0"
  "--fault engineOut 100 0"
  "--fault engineOut 30 0 --gusts 1.5"
  "--energy 20 --wind 5 2"
  "--energy 8"
  "--fault engineOut 60 15"
)

failed=0
i=0
for args in "${scenarios[@]}"; do
  i=$((i + 1))
  # shellcheck disable=SC2086
  "$BIN" $args --dump-mission > "$DIR/m$i.json"
  # Exit code 2 just means the mission didn't complete (e.g. a failsafe RTL).
  "$BIN" --mission "$DIR/m$i.json" --replay "$DIR/r$i.json" > /dev/null || [ $? -eq 2 ]
  if ! node "$(dirname "$0")/parity.js" "$DIR/m$i.json" "$DIR/r$i.json"; then
    failed=$((failed + 1))
  fi
done

# Feed-forward off, from a mission file edit rather than a flag.
"$BIN" --dump-mission | sed 's/"throttleFeedForward": true/"throttleFeedForward": false/' > "$DIR/noff.json"
"$BIN" --mission "$DIR/noff.json" --replay "$DIR/noff_r.json" > /dev/null
node "$(dirname "$0")/parity.js" "$DIR/noff.json" "$DIR/noff_r.json" || failed=$((failed + 1))

# Team missions: every aircraft, plus the shared result.
team_scenarios=(
  "--team 3"
  "--team 3 --drop 0.5"
  "--team 4 --on 2 --fault engineOut 60 0"
  "--team 4 --on 1 --fault linkLoss 50 0 --wind 5 2"
  "--team 5 --gusts 1.5 --on 3 --fault gpsLoss 40 20"
)
for args in "${team_scenarios[@]}"; do
  i=$((i + 1))
  # shellcheck disable=SC2086
  "$BIN" $args --dump-mission > "$DIR/t$i.json"
  "$BIN" --mission "$DIR/t$i.json" --replay "$DIR/tr$i.json" > /dev/null || [ $? -eq 2 ]
  node "$(dirname "$0")/team_parity.js" "$DIR/t$i.json" "$DIR/tr$i.json" || failed=$((failed + 1))
done
# Search and supply drop. These also check that it works: a run that doesn't
# get supplies to the hiker exits non-zero and fails the suite. The last two
# lose the aircraft that found them, or one that is still searching.
search_scenarios=(
  "--search 1 --seed 8"
  "--search 3 --seed 4 --wind 0 0"
  "--search 3 --seed 12 --on 3 --fault engineOut 246 0"
  "--search 4 --drop 0.5 --on 2 --fault engineOut 60 0"
)
for args in "${search_scenarios[@]}"; do
  i=$((i + 1))
  # shellcheck disable=SC2086
  "$BIN" $args --dump-mission > "$DIR/t$i.json"
  if ! "$BIN" --mission "$DIR/t$i.json" --replay "$DIR/tr$i.json" > "$DIR/out.txt"; then
    cat "$DIR/out.txt"
    echo "  FAIL  no supplies delivered: $args"
    failed=$((failed + 1))
  fi
  node "$(dirname "$0")/team_parity.js" "$DIR/t$i.json" "$DIR/tr$i.json" || failed=$((failed + 1))
done
i=$((i + 1))
"$BIN" --mission "$(dirname "$0")/../examples/crowded-team.json" --replay "$DIR/crowd.json" > /dev/null || [ $? -eq 2 ]
node "$(dirname "$0")/team_parity.js" "$(dirname "$0")/../examples/crowded-team.json" "$DIR/crowd.json" || failed=$((failed + 1))
"$BIN" --mission "$(dirname "$0")/../examples/out-of-range-team.json" --replay "$DIR/oor.json" > /dev/null || [ $? -eq 2 ]
node "$(dirname "$0")/team_parity.js" "$(dirname "$0")/../examples/out-of-range-team.json" "$DIR/oor.json" || failed=$((failed + 1))

# A two-hour, 200 km flight: long-range energy use and replay thinning.
"$BIN" --mission "$(dirname "$0")/../examples/long-range.json" --replay "$DIR/long.json" > /dev/null
node "$(dirname "$0")/parity.js" "$(dirname "$0")/../examples/long-range.json" "$DIR/long.json" || failed=$((failed + 1))

echo
if [ "$failed" -ne 0 ]; then
  echo "$failed scenario(s) differ between the C++ and browser engines"
  exit 1
fi
echo "All $((i + 3)) scenarios match between the C++ and browser engines"
