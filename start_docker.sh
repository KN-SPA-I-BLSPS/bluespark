#!/usr/bin/env bash
# =============================================================================
# start_docker.sh: start BlueSpark on this Pi, with the image it already has
#
# This script never downloads anything, so it works the same with or without
# internet (and costs nothing over a phone hotspot). To get a newer image, run
# ./update_docker.sh first, when you want to.
#
# It:
#   1. checks that this Pi knows its role (WHICH_RPI in .env) and that the
#      bench stack is not running. If the governer is already running, it
#      stops here: replacing its container would kill a running mission
#   2. starts the container in the background; if ./update_docker.sh got a new
#      image since the last start, Docker switches to it now
#   3. shows the logs, when run from a terminal. Ctrl+C closes only the log
#      view, the robot keeps running.
#
# Usage, on the Pi (works from any folder):
#   ./start_docker.sh
#
# At boot, deploy/bluespark.service runs this script. Your code is not in the
# image (it is mounted from this folder), so code changes only need `git pull`
# and a restart.
# =============================================================================
set -euo pipefail

# Work in the repo folder (where this script is), wherever it was started from:
# docker compose looks for its files and for .env in the current folder.
cd "$(dirname "$(realpath "$0")")"

COMPOSE=(docker compose --profile prod)   # compose.yaml, service bluespark

# --- 1. Checks ---------------------------------------------------------------
ROLE="$(sed -n 's/^WHICH_RPI=//p' .env 2>/dev/null || true)"
if [ -z "$ROLE" ]; then
    echo "This Pi does not know its role: no WHICH_RPI in .env."
    echo "Set it, e.g.:  echo \"WHICH_RPI=front\" > .env   (front | down | side | governer)"
    exit 1
fi
echo "Role of this Pi: $ROLE"

# The bench stack drives the same Pixhawk and thrusters as prod: never both at once.
if [ "$(docker inspect -f '{{.State.Running}}' bluespark_bench 2>/dev/null)" = "true" ]; then
    echo "The bench stack (bluespark_bench) is running. Stop it first:"
    echo "  docker compose --profile bench down"
    exit 1
fi

# A running governer may be in the middle of a mission: if a new image was
# downloaded, `up -d` would replace its container and kill the mission. This
# also happens after a power cut: Docker restarts the container by itself
# (restart: unless-stopped) before the boot service runs this script. So leave
# a running governer alone. (Checked by container name, not by .env, so quotes
# or spaces there cannot switch this check off.)
if [ "$(docker inspect -f '{{.State.Running}}' bluespark_governer 2>/dev/null)" = "true" ]; then
    echo "bluespark_governer is already running (maybe mid-mission): leaving it alone."
    echo "To restart it (e.g. with a new image), when it is safe:"
    echo "  docker compose --profile prod down && ./start_docker.sh"
    if [ -t 1 ]; then
        echo "Showing logs: Ctrl+C closes this view, the robot keeps running."
        "${COMPOSE[@]}" logs -f
    fi
    exit 0
fi

# --- 2. Start ------------------------------------------------------------------
if ! "${COMPOSE[@]}" up -d --pull never; then
    echo "Could not start the container. If this Pi has no image yet, run"
    echo "./update_docker.sh, or without internet copy the image from a laptop"
    echo "(RASPBERRY_PI.md: \"No internet\")."
    exit 1
fi

# --- 3. Logs (only when someone is watching) ------------------------------------
if [ -t 1 ]; then
    echo "Started. Showing logs: Ctrl+C closes this view, the robot keeps running."
    "${COMPOSE[@]}" logs -f
else
    echo "Started."
fi
