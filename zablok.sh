#!/bin/bash
echo "Включаю защиту карты"
sudo -v || exit 1
if grep -q "boot=overlay" /boot/firmware/cmdline.txt 2>/dev/null; then
  echo "Защита уже включена."
  exit 0
fi
sudo raspi-config nonint do_overlayfs 0 || { echo "Не получилось. Пришлите фото этого окна."; exit 1; }
grep -q "boot=overlay" /boot/firmware/cmdline.txt 2>/dev/null || { echo "Защита не включилась. Пришлите фото этого окна."; exit 1; }
echo "Защита включена. Через 10 секунд перезагрузка."
sleep 10
sudo reboot
