import asyncio
import logging
import threading
from typing import Optional


class RobotModule:
    name = "module"

    def __init__(self, drive):
        self.drive = drive
        self.log = logging.getLogger(self.name)
        self._task: Optional[asyncio.Task] = None
        self._thread: Optional[threading.Thread] = None
        self._running = threading.Event()

    async def run_async(self) -> None:
        raise NotImplementedError

    def run_thread(self) -> None:
        raise NotImplementedError

    use_thread = False

    @property
    def running(self) -> bool:
        return self._running.is_set()

    async def start(self) -> None:
        if self.use_thread and self._thread is not None and self._thread.is_alive():
            await asyncio.get_running_loop().run_in_executor(None, self._thread.join, 5)
            if self._thread.is_alive():
                self._running.set()
                self.log.info("Модуль снова работает")
                return
        self._running.set()
        if self.use_thread:
            self._thread = threading.Thread(target=self.run_thread, name=self.name, daemon=True)
            self._thread.start()
        else:
            self._task = asyncio.create_task(self.run_async())
        self.log.info("Модуль запущен")

    async def stop(self) -> None:
        self._running.clear()
        if self._task:
            self._task.cancel()
        if self._thread:
            self._thread.join(timeout=2)
        self.log.info("Модуль остановлен")

    def status(self) -> dict:
        return {}
