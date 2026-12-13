#!/bin/bash
# Laptop: a shell in the dev container with X11 (OpenCV / matplotlib windows).
# The image is built here on first use (compose.yaml, service bluespark_dev).
xhost +local:
docker compose --profile dev run --rm bluespark_dev
