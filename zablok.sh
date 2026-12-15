#!/bin/bash
echo "Включаю защиту карты"
sudo -v || exit 1
if grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null; then
  echo "Защита уже включена."
  exit 0
fi
if ! dpkg -s overlayroot >/dev/null 2>&1; then
  echo "Скачиваю программу для защиты (нужен интернет)"
  if ! { sudo apt-get update -qq && sudo apt-get install -y overlayroot; }; then
    echo
    echo "Нет интернета, программа не скачалась."
    echo "Подключите Raspberry к интернету (кабель от роутера или домашний Wi-Fi)"
    echo "и запустите этот скрипт ещё раз."
    sudo systemctl start robot 2>/dev/null
    exit 1
  fi
fi
sudo raspi-config nonint do_overlayfs 0 || { echo "Не получилось. Пришлите фото этого окна."; exit 1; }
grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null || { echo "Защита не включилась. Пришлите фото этого окна."; exit 1; }
echo "Защита включена. Через 10 секунд перезагрузка."
sleep 10
sudo reboot
