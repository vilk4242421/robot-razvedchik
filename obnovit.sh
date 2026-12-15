#!/bin/bash
D="$HOME/Desktop/robot"
HERE="$(cd "$(dirname "$0")" && pwd)"
echo "Обновление робота и защита карты"
echo "================================"
if [ "$(whoami)" = "root" ]; then echo "Запускайте без sudo: bash obnovit.sh"; exit 1; fi
if [ ! -d "$D" ]; then echo "Не нашёл папку робота $D"; exit 1; fi
sudo -v || exit 1

OV() { grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null; }

wifi_back() {
  if ! nmcli -t -f NAME connection show 2>/dev/null | grep -qx robot-hotspot; then
    echo "Сети робота (robot-hotspot) нет. Её создаёт установщик robot_ustanovka.zip."
    return
  fi
  if ! systemctl is-enabled robot-wifi-fallback.service >/dev/null 2>&1; then
    sudo nmcli connection modify robot-hotspot connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null 2>&1
  fi
  if sudo nmcli connection up robot-hotspot >/dev/null 2>&1; then
    echo "Сеть робота снова раздаётся."
  else
    echo "Сеть робота сейчас не включилась, она включится после перезагрузки."
  fi
}

if [ "$(findmnt -no FSTYPE /)" = "overlay" ]; then
  echo
  echo "Сейчас включена защита карты, при ней обновление пропадёт."
  echo "Снимаю защиту и перезагружаюсь."
  sudo raspi-config nonint do_overlayfs 1 || { echo "Не получилось снять защиту. Пришлите фото этого окна."; exit 1; }
  echo
  echo "После перезагрузки запустите этот же скрипт ещё раз:"
  echo "  bash $HERE/$(basename "$0")"
  echo "Перезагрузка через 15 секунд."
  sleep 15
  sudo reboot
  exit 0
fi

echo
echo "1/4 Ищу robot_vse.zip"
Z=$(ls -t "$HERE"/robot_vse*.zip "$HOME"/Загрузки/robot_vse*.zip "$HOME"/Downloads/robot_vse*.zip /mnt/robot-data/robot_vse*.zip /mnt/robot-data/*/robot_vse*.zip 2>/dev/null | head -n 1)

echo
echo "2/4 Обновляю код робота"
if [ -z "$Z" ]; then
  echo "robot_vse.zip не нашёл, код не трогаю."
else
  echo "Нашёл: $Z"
  python3 -m zipfile -e "$Z" "$D" || { echo "Не получилось распаковать. Пришлите фото этого окна."; exit 1; }
fi
sudo mkdir -p /etc/systemd/system/robot.service.d
printf '[Service]\nTimeoutStopSec=15\n' | sudo tee /etc/systemd/system/robot.service.d/stop.conf >/dev/null
sudo systemctl daemon-reload
sudo systemctl restart robot
echo "Код обновлён, сайт перезапущен."
wifi_back

if [ ! -f /etc/robot-usb.conf ]; then
  echo
  echo "Флешка для записей ещё не настроена."
  echo "Вставьте флешку и запустите: bash $D/zaschita.sh"
  exit 0
fi

echo
echo "3/4 Скачиваю программу для защиты карты (нужен интернет)"
sudo mount -o remount,rw /boot/firmware 2>/dev/null
sudo dpkg --configure -a
if ! dpkg -s overlayroot 2>/dev/null | grep -q "install ok installed"; then
  if ! { sudo apt-get update -qq && sudo apt-get install -y overlayroot && sudo dpkg --configure -a; }; then
    echo
    if getent hosts raspbian.raspberrypi.com >/dev/null 2>&1; then
      echo "Интернет есть, но установка не прошла. Пришлите фото этого окна."
      exit 1
    fi
    echo "Нет интернета, программа не скачалась."
    echo "Код уже обновлён. Чтобы включить защиту:"
    echo "  подключите Raspberry к интернету (кабель от роутера или домашний Wi-Fi)"
    echo "  и запустите этот скрипт ещё раз."
    echo "Для домашнего Wi-Fi сначала выключите сеть робота:"
    echo "  sudo nmcli connection down robot-hotspot"
    exit 1
  fi
fi
echo "Программа на месте."

echo
echo "4/4 Включаю защиту карты"
sudo raspi-config nonint do_overlayfs 1 >/dev/null 2>&1
sudo mount -o remount,rw /boot/firmware 2>/dev/null
sudo raspi-config nonint do_overlayfs 0 || { echo "Не получилось включить защиту. Пришлите фото этого окна."; exit 1; }
if ! OV; then
  echo "Защита не включилась. Пришлите фото этого окна."
  exit 1
fi
echo
echo "=========================================="
echo "Всё готово. Через 10 секунд перезагрузка."
echo "После неё проверьте защиту командой:"
echo "  findmnt /"
echo "там должно быть слово overlay."
echo "=========================================="
sleep 10
sudo reboot
