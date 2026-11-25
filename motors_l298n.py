import logging
import threading

import config
from motors import BaseMotorDriver

log = logging.getLogger("motors")

try:
    import RPi.GPIO as GPIO
    _HAS_GPIO = True
except (ImportError, RuntimeError):
    GPIO = None
    _HAS_GPIO = False


class Motor:

    def __init__(self, name: str, in_a: int, in_b: int, en: int, inverted: bool = False):
        self.name = name
        self.in_a = in_a
        self.in_b = in_b
        self.en = en
        self.inverted = inverted
        self._pwm = None

        if _HAS_GPIO:
            GPIO.setup(self.in_a, GPIO.OUT, initial=GPIO.LOW)
            GPIO.setup(self.in_b, GPIO.OUT, initial=GPIO.LOW)
            GPIO.setup(self.en, GPIO.OUT, initial=GPIO.LOW)
            self._pwm = GPIO.PWM(self.en, config.PWM_FREQUENCY)
            self._pwm.start(0)

    def set(self, speed: float) -> None:
        speed = max(-100.0, min(100.0, float(speed)))
        if self.inverted:
            speed = -speed

        if not _HAS_GPIO:
            log.debug("[MOCK] %s -> %+.0f%%", self.name, speed)
            return

        if speed > 0:
            GPIO.output(self.in_a, GPIO.HIGH)
            GPIO.output(self.in_b, GPIO.LOW)
        elif speed < 0:
            GPIO.output(self.in_a, GPIO.LOW)
            GPIO.output(self.in_b, GPIO.HIGH)
        else:
            GPIO.output(self.in_a, GPIO.LOW)
            GPIO.output(self.in_b, GPIO.LOW)
        self._pwm.ChangeDutyCycle(abs(speed))

    def close(self) -> None:
        self.set(0)
        if self._pwm is not None:
            self._pwm.stop()


class L298NDriver(BaseMotorDriver):

    def __init__(self):
        if _HAS_GPIO:
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BCM)
            log.info("RPi.GPIO найдена — работаем с реальными моторами")
        else:
            log.warning("RPi.GPIO не найдена — MOCK-режим (моторы не крутятся)")

        self._lock = threading.Lock()
        self.left = Motor("left", config.LEFT_IN1, config.LEFT_IN2,
                          config.LEFT_EN, config.LEFT_INVERTED)
        self.right = Motor("right", config.RIGHT_IN3, config.RIGHT_IN4,
                           config.RIGHT_EN, config.RIGHT_INVERTED)

    def set_speeds(self, left: float, right: float) -> None:
        with self._lock:
            self.left.set(left)
            self.right.set(right)

    def status(self) -> dict:
        return {"ok": _HAS_GPIO, "info": "L298N, GPIO" if _HAS_GPIO else "нет RPi.GPIO (MOCK)"}

    def cleanup(self) -> None:
        with self._lock:
            self.left.close()
            self.right.close()
            if _HAS_GPIO:
                GPIO.cleanup()
