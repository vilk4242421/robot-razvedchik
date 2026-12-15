#!/bin/bash
D="$HOME/Desktop/robot"
U="$(whoami)"
echo "Защита карты памяти робота"
echo "=========================="
if [ "$U" = "root" ]; then echo "Запускайте без sudo: bash zaschita.sh"; exit 1; fi
if ! grep -q "USB_DIR" "$D/server.py" 2>/dev/null; then
  echo "Сначала обновите код робота (robot_vse.zip), потом запускайте этот скрипт."
  exit 1
fi
if grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null; then
  if [ "$(findmnt -no FSTYPE /)" = "overlay" ]; then
    echo "Защита уже включена. Чтобы что-то поменять, сначала: bash ~/Desktop/robot/razblok.sh"
    exit 1
  fi
  echo "Защита уже настроена, осталось перезагрузить Raspberry. Перезагрузка через 10 секунд."
  sleep 10
  sudo reboot
  exit 0
fi
sudo -v || exit 1

echo
echo "1/4 Ищу флешку"
mapfile -t PARTS < <(lsblk -rpno NAME,TYPE,FSTYPE,UUID,SIZE,PKNAME | awk '$2=="part" && $3!="" && $4!=""' | while read -r n t f u s p; do
  tr=$(lsblk -rdno TRAN "$p" 2>/dev/null)
  case "$f" in vfat|exfat|ntfs|ext4) [ "$tr" = "usb" ] && echo "$n $f $u $s";; esac
done)
if [ ${#PARTS[@]} -eq 0 ]; then
  echo "Флешка не найдена. Вставьте флешку и запустите скрипт снова."
  exit 1
fi
SEL=0
if [ ${#PARTS[@]} -gt 1 ]; then
  echo "Нашёл несколько флешек:"
  for i in "${!PARTS[@]}"; do echo "  $((i+1)) - ${PARTS[$i]}"; done
  read -rp "Какую взять? Номер: " k
  SEL=$((k-1))
fi
read -r DEV FS UUID SIZE <<< "${PARTS[$SEL]}"
echo "Флешка: $DEV, $SIZE, $FS"

echo
echo "2/4 Настраиваю, чтобы флешка подключалась сама"
UID_N=$(id -u); GID_N=$(id -g)
sudo tee /etc/robot-usb.conf >/dev/null <<CONF
UUID=$UUID
FS=$FS
UID_N=$UID_N
GID_N=$GID_N
CONF
sudo tee /usr/local/bin/robot-usb-mount >/dev/null <<'MNT'
#!/bin/bash
. /etc/robot-usb.conf
P=/mnt/robot-data
mkdir -p "$P"
mountpoint -q "$P" && exit 0
find_usb() {
  [ -e "/dev/disk/by-uuid/$UUID" ] && { echo "/dev/disk/by-uuid/$UUID $FS"; return; }
  lsblk -rpno NAME,TYPE,FSTYPE,PKNAME | while read -r n t f p; do
    [ "$t" = "part" ] || continue
    [ "$(lsblk -rdno TRAN "$p" 2>/dev/null)" = "usb" ] || continue
    case "$f" in vfat|exfat|ntfs|ext4) echo "$n $f"; break;; esac
  done
}
for i in $(seq 1 20); do R=$(find_usb); [ -n "$R" ] && break; sleep 1; done
[ -n "$R" ] || { echo "флешка не вставлена"; exit 0; }
read -r DEV F <<< "$R"
case "$F" in
  vfat)  mount -t vfat  -o "uid=$UID_N,gid=$GID_N,umask=022,flush,noatime" "$DEV" "$P" ;;
  exfat) mount -t exfat -o "uid=$UID_N,gid=$GID_N,umask=022,noatime" "$DEV" "$P" ;;
  ntfs)  mount -t ntfs3 -o "uid=$UID_N,gid=$GID_N,umask=022,noatime" "$DEV" "$P" ;;
  ext4)  mount -t ext4  -o noatime "$DEV" "$P" && chown "$UID_N:$GID_N" "$P" ;;
esac
exit 0
MNT
sudo chmod 755 /usr/local/bin/robot-usb-mount
sudo tee /etc/systemd/system/robot-usb.service >/dev/null <<'UNIT'
[Unit]
Description=Robot USB data
Before=robot.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/bin/robot-usb-mount

[Install]
WantedBy=multi-user.target
UNIT
sudo mkdir -p /etc/systemd/system/robot.service.d
printf '[Unit]\nWants=robot-usb.service\nAfter=robot-usb.service\n' | sudo tee /etc/systemd/system/robot.service.d/usb.conf >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable robot-usb.service >/dev/null 2>&1
sudo /usr/local/bin/robot-usb-mount
if ! mountpoint -q /mnt/robot-data; then
  echo "Не получилось подключить флешку. Пришлите фото этого окна."
  exit 1
fi
echo "Флешка подключена в /mnt/robot-data"

echo
echo "3/4 Переношу снимки, видео, донесения и настройки на флешку"
sudo systemctl stop robot 2>/dev/null
mkdir -p /mnt/robot-data/robot
for f in photos recordings reports compass.json base_geo.json settings.json auth_secret.txt; do
  [ -e "$D/$f" ] && cp -rn "$D/$f" /mnt/robot-data/robot/ 2>/dev/null
done
sync
echo "Готово. На карте копии тоже остались."

echo
echo "4/4 Включаю защиту карты"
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
if ! sudo raspi-config nonint do_overlayfs 0; then
  echo "Не получилось включить защиту. Пришлите фото этого окна."
  echo "Флешка при этом уже работает, робот будет сохранять всё на неё."
  sudo systemctl start robot
  exit 1
fi
if ! grep -qE "boot=overlay|overlayroot=" /boot/firmware/cmdline.txt 2>/dev/null; then
  echo "Защита не включилась. Пришлите фото этого окна."
  sudo systemctl start robot
  exit 1
fi
echo
echo "=========================================="
echo "Всё готово. Через 10 секунд перезагрузка."
echo "После неё откройте на сайте «Архив»: там должно быть"
echo "  «Всё хранится на флешке робота»"
echo "=========================================="
sleep 10
sudo reboot
