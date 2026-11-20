#!/usr/bin/env bash
# Pi side: restart the camera container whenever the USB camera drops off ("No such device"), which it
# does on most big arm moves (cable slack at the wrist). Run detached: nohup ./camera-watchdog.sh &
# Stop: pkill -f "[c]amera-watchdog".
cd "$(dirname "$0")"
while true; do
  sleep 3
  if docker logs --since 4s camera 2>&1 | grep -q "No such device\|Failed stream start"; then
    echo "$(date +%T) camera dropped: restarting"
    ./run-camera.sh --stop >/dev/null 2>&1
    sleep 2
    ./run-camera.sh --detach >/dev/null 2>&1
    sleep 8
  fi
done
