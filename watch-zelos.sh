#!/usr/bin/env bash
# Run from a laptop. SSH checks the host even when ROS and Docker are down.
set -u
target=${1:?Usage: ./watch-zelos.sh user@pi [relative-repo-path]}
repo=${2:-bluespark}
[[ "$repo" =~ ^[a-zA-Z0-9_./-]+$ ]] || exit 2
previous=""
while true; do
    date -u '+%FT%TZ'
    if result=$(ssh -o BatchMode=yes -o ConnectTimeout=3 -o ServerAliveInterval=2 \
        -o ServerAliveCountMax=2 "$target" "python3 - '$repo'" <<'PY'
import json
from pathlib import Path
import sys
import time

boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
print(boot)
print("uptime", Path("/proc/uptime").read_text().split()[0], "s")
path = Path(sys.argv[1]) / "traces/heartbeat.jsonl"
try:
    with path.open("rb") as stream:
        stream.seek(max(0, path.stat().st_size - 8192))
        row = json.loads(stream.readlines()[-1])
except (OSError, ValueError, IndexError) as exc:
    print("NO HEARTBEAT", exc)
else:
    age = time.time() - row["time"]
    if boot != row["boot_id"] or not 0 <= age < 5:
        print("STALE HEARTBEAT", round(age, 1), "s")
    else:
        print(row)
PY
    ); then
        boot=${result%%$'\n'*}
        if [[ -n "$previous" && "$boot" != "$previous" ]]; then echo "RPi REBOOT"; fi
        previous=$boot
        echo "$result"
    else
        echo "SSH or remote check failed. Verify link and login."
    fi
    sleep 2
done
