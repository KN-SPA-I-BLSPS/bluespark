#!/usr/bin/env bash
# =============================================================================
# update_docker.sh: download the newest BlueSpark Docker image to this Pi (or laptop)
#
# The image is NOT built on the Pi. GitHub builds it (.github/workflows/
# docker-image.yml) and publishes it as ghcr.io/kn-spa-i-blsps/bluespark.
# This script only downloads it (a few GB the first time, later only what
# changed) and deletes old BlueSpark images. The image exists for ARM (Pis)
# and x86 (laptops, e.g. for ./bs sim); Docker picks the right one. It starts and stops nothing:
# a running container keeps its image until it is restarted.
#
# It is separate from start_docker.sh on purpose, so a download only happens
# when you ask for it (not over a phone hotspot, not before every start).
#
# Usage, on a Pi or a laptop (works from any folder), for prod and bench alike:
#   ./update_docker.sh
#
# IMAGE_TAG in .env picks another image than `latest` (see env.example).
# =============================================================================
set -euo pipefail

# Work in the repo folder (where this script is), wherever it was started from:
# docker compose looks for its files and for .env in the current folder.
cd "$(dirname "$(realpath "$0")")"

# Prod and bench use the same image (IMAGE_TAG in .env, compose.yaml). The bench
# service is used here because it does not need WHICH_RPI, so this works on any
# Pi, with or without a role.
COMPOSE=(docker compose --profile bench)
PULL_TIMEOUT=900 # s; a first download over slow Wi-Fi can take minutes

# IMAGE is only used for the messages below, so failing to read it (e.g. an
# older docker compose) must not stop the download.
IMAGE="$("${COMPOSE[@]}" config --images 2>/dev/null || true)"
image_id() {
    [ -n "$IMAGE" ] && docker image inspect -f '{{.Id}}' "$IMAGE" 2>/dev/null || true
}
OLD_ID="$(image_id)"

# --- 1. Download -----------------------------------------------------------------
echo "Downloading the newest image${IMAGE:+ ($IMAGE)}..."
# The output is shown live and also kept, to tell apart why a download failed.
PULL_LOG="$(mktemp)"
trap 'rm -f "$PULL_LOG"' EXIT
PULL_RC=0
timeout "$PULL_TIMEOUT" "${COMPOSE[@]}" pull 2>&1 | tee "$PULL_LOG" || PULL_RC=${PIPESTATUS[0]}

if [ "$PULL_RC" -ne 0 ]; then
    if [ "$PULL_RC" -eq 124 ]; then
        echo "Could not download the image: gave up after $((PULL_TIMEOUT / 60)) min (slow or no internet)."
    elif grep -qiE 'manifest unknown|not found' "$PULL_LOG"; then
        echo "Could not download the image: there is no image ${IMAGE:-with this tag}."
        echo "Check IMAGE_TAG in .env; the available tags are listed under Packages on GitHub."
    elif grep -qiE 'denied|unauthorized|forbidden' "$PULL_LOG"; then
        echo "Could not download the image: access denied. Is the package still public on GitHub?"
    elif grep -qiE 'no such host|dial tcp|network is unreachable|i/o timeout|connection refused|tls handshake' "$PULL_LOG"; then
        echo "Could not download the image: no internet."
    else
        echo "Could not download the image (see the error above)."
    fi
    echo "Nothing changed: this Pi keeps the image it has."
    exit 1
fi

if [ -z "$IMAGE" ]; then
    echo "Image checked."
elif [ "$(image_id)" = "$OLD_ID" ]; then
    echo "Image is already up to date. Nothing to do."
    exit 0
else
    echo "Downloaded a new image."
fi

# --- 2. Clean up -------------------------------------------------------------------
# The previous image is no longer needed; each is several GB. Only old BlueSpark
# images from GitHub (they carry this label), never other images on the Pi.
# Docker keeps any image a container still uses, so this never breaks a robot.
docker image prune -f \
    --filter "label=org.opencontainers.image.source=https://github.com/kn-spa-i-blsps/bluespark" \
    >/dev/null || echo "Could not delete old images (not a problem)."

# --- 3. What next ------------------------------------------------------------------
# Only containers started from THIS image name (prod / bench) still run the old
# version. Others are left out: e.g. the Dev Container runs bluespark:dev, built
# locally, which this download does not change.
NEW_ID="$(image_id)"
RUNNING=""
if [ -n "$IMAGE" ]; then
    for c in $(docker ps --format '{{.Names}}'); do
        read -r c_image c_id < <(docker inspect -f '{{.Config.Image}} {{.Image}}' "$c" 2>/dev/null) || continue
        [ "$c_image" = "$IMAGE" ] && [ "$c_id" != "$NEW_ID" ] && RUNNING+="$c "
    done
fi
if [ -n "$RUNNING" ]; then
    echo "Still running with the old image: $RUNNING"
    echo "It switches to the new image when restarted. When it is safe:"
    if [[ " $RUNNING" == *" bluespark_bench "* ]]; then
        echo "  ./bs restart"
    else
        echo "  docker compose --profile prod down && ./start_docker.sh"
    fi
else
    echo "Done. Start with ./start_docker.sh (robot) or ./bs start / ./bs sim (bench)."
fi
