#!/bin/bash
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Запустите через sudo:  sudo bash tools/setup_hotspot.sh"
  exit 1
fi

if [ "$1" = "--remove" ]; then
  systemctl disable --now robot-wifi-fallback.service 2>/dev/null || true
  rm -f /etc/systemd/system/robot-wifi-fallback.service /usr/local/bin/robot-wifi-fallback
  nmcli connection delete robot-hotspot 2>/dev/null || true
  systemctl daemon-reload
  echo "Своя сеть робота удалена."
  exit 0
fi

SSID="${1:-Robot}"
PASS="${2:-robot12345}"
if [ ${#PASS} -lt 8 ]; then
  echo "Пароль должен быть не короче 8 символов."
  exit 1
fi

if ! command -v nmcli >/dev/null; then
  echo "Не найден NetworkManager (nmcli). Нужна Raspberry Pi OS Bookworm или новее."
  exit 1
fi

if ! command -v dnsmasq >/dev/null; then
  echo "Ставлю dnsmasq-base…"
  apt-get install -y dnsmasq-base
fi

DIR="$(cd "$(dirname "$0")" && pwd)"

nmcli connection delete robot-hotspot >/dev/null 2>&1 || true
nmcli connection add type wifi ifname wlan0 con-name robot-hotspot autoconnect no \
  ssid "$SSID" 802-11-wireless.mode ap 802-11-wireless.band bg \
  ipv4.method shared ipv6.method disabled \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" >/dev/null

install -m 755 "$DIR/wifi_fallback.sh" /usr/local/bin/robot-wifi-fallback

cat > /etc/systemd/system/robot-wifi-fallback.service <<'EOF'
[Unit]
Description=Robot: своя Wi-Fi-сеть, если знакомой нет
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/bin/robot-wifi-fallback

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable robot-wifi-fallback.service >/dev/null

echo
echo "Готово."
echo "  Своя сеть робота: $SSID   пароль: $PASS"
echo "  Включится сама, если через минуту после включения робот не нашёл знакомую сеть."
echo "  Сайт в этой сети:  http://10.42.0.1:8000"
echo
echo "Включить прямо сейчас (ssh по Wi-Fi оборвётся!):  sudo nmcli connection up robot-hotspot"
