#!/usr/bin/env bash
# Deploys to the Control Hub and records what was deployed in .last-deploy-sha.
#
# Usage: tools/deploy/deploy.sh auto|full|hot [GRADLE] [HUB_IP] [HUB_PORT]
#   auto  full install or Sloth hot reload, whichever classify-deploy.sh picks
#   full  always a full install
#   hot   always a hot reload

set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

MODE="$1"
GRADLE="${2:-./gradlew}"
HUB_IP="${3:-192.168.43.1}"
HUB_PORT="${4:-5555}"

report="$(bash tools/deploy/classify-deploy.sh)"
needs_full=0
if grep -q '^RECOMMENDATION: FULL' <<<"$report"; then needs_full=1; fi

if [[ "$MODE" == auto ]]; then
  echo "$report"
  echo
  if grep -q '^REASON: no changes detected' <<<"$report"; then
    echo "Nothing to deploy."
    exit 0
  fi
  if [[ $needs_full -eq 1 ]]; then MODE=full; else MODE=hot; fi
fi

status=/tmp/ftc_deploy
echo building > "$status"
trap 'if grep -qx building "$status"; then echo failed > "$status"; fi' EXIT

tools/hub-connect.sh "$HUB_IP" "$HUB_PORT"

# Taken before the build, so an edit made while it runs counts as not deployed.
deployed="$(bash tools/deploy/snapshot.sh)"

if [[ "$MODE" == full ]]; then
  "$GRADLE" :TeamCode:installDebug
else
  "$GRADLE" deploySloth
fi

if [[ "$MODE" == hot && $needs_full -eq 1 ]]; then
  # The hot reload left something out: the next `make deploy` is a full install.
  rm -f .last-deploy-sha
else
  echo "$deployed" > .last-deploy-sha
fi
echo ok > "$status"
