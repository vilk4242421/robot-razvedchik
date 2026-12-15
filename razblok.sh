#!/bin/bash
echo "Снимаю защиту карты, чтобы обновить код робота"
sudo -v || exit 1
if ! grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null; then
  echo "Защита и так выключена. Можно обновлять."
  exit 0
fi
sudo raspi-config nonint do_overlayfs 1 || { echo "Не получилось. Пришлите фото этого окна."; exit 1; }
echo "Защита снята. Через 10 секунд перезагрузка."
echo "После неё обновите код, а потом включите защиту: bash ~/Desktop/robot/zablok.sh"
sleep 10
sudo reboot
