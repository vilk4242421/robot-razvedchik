import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import config
import motors_megapi as mp

TEST_SPEED = 40
STEP_S = 1.5


def main() -> int:
    if not mp._HAS_SERIAL:
        print("Нет pyserial:  pip install pyserial")
        return 1

    print("USB-устройства:")
    for p in mp.serial.tools.list_ports.comports():
        vid = f"{p.vid:04x}" if p.vid else "----"
        print(f"  {p.device}  VID={vid}  {p.description}")
    print()

    drv = mp.MegaPiDriver()
    time.sleep(0.5)
    if drv._ser is None:
        print("MegaPi НЕ найдена. Проверьте USB-кабель (USB-B) между Pi и MegaPi,")
        print("команду  ls /dev/ttyUSB*  и права:  sudo usermod -aG dialout $USER  (и перелогиниться).")
        drv.cleanup()
        return 1

    print(f"Прошивка: {drv.firmware}")
    print("Включён ли аккумулятор MegaPi и выключатель на ней? Колёса подняты?")
    input("Enter — начать (Ctrl+C — прервать)... ")

    steps = [
        ("ЛЕВАЯ гусеница вперёд", TEST_SPEED, 0),
        ("ПРАВАЯ гусеница вперёд", 0, TEST_SPEED),
        ("обе вперёд (должны ехать в одну сторону!)", TEST_SPEED, TEST_SPEED),
        ("разворот влево на месте", -TEST_SPEED, TEST_SPEED),
    ]
    try:
        for text, left, right in steps:
            print(f"-> {text}")
            drv.set_speeds(left, right)
            time.sleep(STEP_S)
            drv.stop()
            time.sleep(0.7)
    except KeyboardInterrupt:
        pass
    finally:
        drv.stop()
        drv.cleanup()
    print("Готово.")
    print("Левая/правая перепутаны — поменяйте местами моторы в модулях или скажите об этом.")
    print("Гусеница едет назад при 'вперёд' — LEFT_INVERTED / RIGHT_INVERTED в config.py.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
