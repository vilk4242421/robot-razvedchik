import config


class BaseMotorDriver:

    def set_speeds(self, left: float, right: float) -> None:
        raise NotImplementedError

    def cleanup(self) -> None:
        pass

    def status(self) -> dict:
        return {"ok": True, "info": ""}

    def move_forward(self, speed: float = config.DRIVE_SPEED) -> None:
        self.set_speeds(speed, speed)

    def move_backward(self, speed: float = config.DRIVE_SPEED) -> None:
        self.set_speeds(-speed, -speed)

    def turn_left(self, speed: float = config.TURN_SPEED) -> None:
        self.set_speeds(-speed, speed)

    def turn_right(self, speed: float = config.TURN_SPEED) -> None:
        self.set_speeds(speed, -speed)

    def stop(self) -> None:
        self.set_speeds(0, 0)


def create_motor_driver() -> BaseMotorDriver:
    backend = config.MOTOR_BACKEND.lower()
    if backend == "megapi":
        from motors_megapi import MegaPiDriver
        return MegaPiDriver()
    if backend == "l298n":
        from motors_l298n import L298NDriver
        return L298NDriver()
    raise ValueError(f"Неизвестный MOTOR_BACKEND: {config.MOTOR_BACKEND!r}")
