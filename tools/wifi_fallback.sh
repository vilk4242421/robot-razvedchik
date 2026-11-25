#!/bin/bash
for _ in $(seq 1 30); do
  if nmcli -t -f DEVICE,STATE device 2>/dev/null | grep -q '^wlan0:connected'; then
    exit 0
  fi
  sleep 2
done

echo "Знакомая Wi-Fi-сеть не найдена — включаю свою сеть робота"
nmcli connection up robot-hotspot
