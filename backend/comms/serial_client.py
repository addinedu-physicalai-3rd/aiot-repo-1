"""Node 1(Arduino Uno: 4축 로봇팔)용 USB 시리얼 통신 모듈.

단일 시리얼 포트 (ARM_SERIAL_PORT, 115200 bps, 줄바꿈 '\\n' 구분):
  PC -> Uno:
    HB                              (500ms 주기 하트비트)
    UNLOCK
    LOCK
    MOVE,<base>,<shoulder>,<elbow>,<gripper>
    ESTOP
    RESET

  Uno -> PC:
    STAT,<state>,<temp>
    DONE
    EVT,ESTOP,<reason>
    EVT,RESET_OK
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import threading
from abc import ABC, abstractmethod
from collections.abc import Awaitable, Callable

import serial

logger = logging.getLogger(__name__)

StatCallback = Callable[[str, float], Awaitable[None]]
EstopCallback = Callable[[str], Awaitable[None]]
ResetOkCallback = Callable[[], Awaitable[None]]


class BaseArmSerialClient(ABC):
    """Node 1(로봇팔) 시리얼 프로토콜용 추상 인터페이스."""

    def __init__(self, heartbeat_interval_sec: float = 0.5) -> None:
        self._heartbeat_interval_sec = heartbeat_interval_sec
        self._hb_task: asyncio.Task[None] | None = None
        self._on_stat: StatCallback | None = None
        self._on_estop: EstopCallback | None = None
        self._on_reset_ok: ResetOkCallback | None = None

    def set_callbacks(
        self,
        *,
        on_stat: StatCallback | None = None,
        on_estop: EstopCallback | None = None,
        on_reset_ok: ResetOkCallback | None = None,
    ) -> None:
        self._on_stat = on_stat
        self._on_estop = on_estop
        self._on_reset_ok = on_reset_ok

    async def start(self) -> None:
        await self._open()
        if self._hb_task is None:
            self._hb_task = asyncio.create_task(self._heartbeat_loop(), name="uno-heartbeat")

    async def stop(self) -> None:
        if self._hb_task is not None:
            self._hb_task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._hb_task
            self._hb_task = None
        await self._close()

    async def _heartbeat_loop(self) -> None:
        while True:
            try:
                await self.send_heartbeat()
            except Exception as exc:  # pragma: no cover - defensive log
                logger.warning("Heartbeat send failed: %s", exc)
            await asyncio.sleep(self._heartbeat_interval_sec)

    async def _dispatch_incoming_line(self, line: str) -> None:
        """Arduino Uno에서 수신한 줄바꿈 제거 문자열 1줄을 파싱해 콜백으로 전달합니다."""
        cleaned = line.strip()
        if not cleaned:
            return

        parts = cleaned.split(",")
        cmd = parts[0].upper()

        if cmd == "STAT" and len(parts) >= 3:
            state = parts[1].strip().upper()
            try:
                temp = float(parts[2])
            except ValueError:
                temp = 0.0
            if self._on_stat is not None:
                await self._on_stat(state, temp)
        elif cmd == "DONE":
            self._notify_move_done()
        elif cmd == "EVT" and len(parts) >= 2:
            evt_type = parts[1].strip().upper()
            if evt_type == "ESTOP":
                reason = parts[2].strip() if len(parts) >= 3 else "HW_ESTOP"
                self._notify_move_aborted()
                if self._on_estop is not None:
                    await self._on_estop(reason)
            elif evt_type == "RESET_OK":
                if self._on_reset_ok is not None:
                    await self._on_reset_ok()
        else:
            logger.debug("Unhandled Uno serial line: %s", cleaned)

    @abstractmethod
    async def _open(self) -> None:
        ...

    @abstractmethod
    async def _close(self) -> None:
        ...

    @abstractmethod
    def _notify_move_done(self) -> None:
        ...

    @abstractmethod
    def _notify_move_aborted(self) -> None:
        ...

    @abstractmethod
    async def send_heartbeat(self) -> None:
        ...

    @abstractmethod
    async def send_unlock(self) -> None:
        ...

    @abstractmethod
    async def send_lock(self) -> None:
        ...

    @abstractmethod
    async def send_move(
        self,
        base: int,
        shoulder: int,
        elbow: int,
        gripper: int,
        timeout: float = 10.0,
    ) -> bool:
        ...

    @abstractmethod
    async def send_estop(self) -> None:
        ...

    @abstractmethod
    async def send_reset(self) -> None:
        ...


class MockArmSerialClient(BaseArmSerialClient):
    """MOCK_SERIAL=true일 때 활성화되는 하드웨어 없는 목업 시리얼 클라이언트."""

    def __init__(
        self,
        heartbeat_interval_sec: float = 0.5,
        move_delay_sec: float = 0.15,
    ) -> None:
        super().__init__(heartbeat_interval_sec=heartbeat_interval_sec)
        self._move_delay_sec = move_delay_sec
        self._state: str = "LOCKED"
        self._temp: float = 26.5
        self._aborted: bool = False
        self.sent_commands: list[str] = []

    async def _open(self) -> None:
        logger.info("MockArmSerialClient started (MOCK_SERIAL=true, delay=%.2fs)", self._move_delay_sec)

    async def _close(self) -> None:
        logger.info("MockArmSerialClient stopped")

    def _notify_move_done(self) -> None:
        pass

    def _notify_move_aborted(self) -> None:
        self._aborted = True

    async def send_heartbeat(self) -> None:
        self.sent_commands.append("HB")
        await self._dispatch_incoming_line(f"STAT,{self._state},{self._temp:.1f}")

    async def send_unlock(self) -> None:
        self.sent_commands.append("UNLOCK")
        if self._state != "ESTOP":
            self._state = "IDLE"
        logger.info("[MOCK SERIAL -> UNO] UNLOCK (state=%s)", self._state)
        await self._dispatch_incoming_line(f"STAT,{self._state},{self._temp:.1f}")

    async def send_lock(self) -> None:
        self.sent_commands.append("LOCK")
        if self._state != "ESTOP":
            self._state = "LOCKED"
        logger.info("[MOCK SERIAL -> UNO] LOCK (state=%s)", self._state)
        await self._dispatch_incoming_line(f"STAT,{self._state},{self._temp:.1f}")

    async def send_move(
        self,
        base: int,
        shoulder: int,
        elbow: int,
        gripper: int,
        timeout: float = 10.0,
    ) -> bool:
        cmd = f"MOVE,{base},{shoulder},{elbow},{gripper}"
        self.sent_commands.append(cmd)
        if self._state == "ESTOP":
            logger.warning("[MOCK SERIAL -> UNO] %s rejected (ESTOP)", cmd)
            return False

        self._aborted = False
        self._state = "MOVING"
        logger.info("[MOCK SERIAL -> UNO] %s", cmd)
        await asyncio.sleep(min(self._move_delay_sec, timeout))

        if self._aborted or self._state == "ESTOP":
            logger.warning("[MOCK SERIAL <- UNO] MOVE aborted due to ESTOP")
            return False

        self._state = "IDLE"
        logger.info("[MOCK SERIAL <- UNO] DONE")
        await self._dispatch_incoming_line("DONE")
        return True

    async def send_estop(self) -> None:
        self.sent_commands.append("ESTOP")
        self._aborted = True
        self._state = "ESTOP"
        logger.warning("[MOCK SERIAL -> UNO] ESTOP")
        await self._dispatch_incoming_line("STAT,ESTOP,27.0")

    async def send_reset(self) -> None:
        self.sent_commands.append("RESET")
        self._aborted = False
        self._state = "LOCKED"
        logger.info("[MOCK SERIAL -> UNO] RESET -> EVT,RESET_OK")
        await self._dispatch_incoming_line("EVT,RESET_OK")


class PySerialArmClient(BaseArmSerialClient):
    """Node 1 Arduino Uno(4축 로봇팔)용 실제 USB 시리얼 클라이언트."""

    def __init__(
        self,
        port: str = "/dev/ttyACM0",
        baudrate: int = 115200,
        heartbeat_interval_sec: float = 0.5,
    ) -> None:
        super().__init__(heartbeat_interval_sec=heartbeat_interval_sec)
        self._port = port
        self._baudrate = baudrate
        self._ser: serial.Serial | None = None
        self._write_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._reader_thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._done_event: asyncio.Event | None = None
        self._move_aborted: bool = False

    async def _open(self) -> None:
        self._loop = asyncio.get_running_loop()
        self._done_event = asyncio.Event()
        self._ser = serial.Serial(self._port, self._baudrate, timeout=0.2)
        # DTR 연결 시 Arduino Uno가 리셋되므로 안정화 대기
        await asyncio.sleep(1.5)
        self._stop_event.clear()
        self._reader_thread = threading.Thread(
            target=self._read_loop,
            name="uno-serial-reader",
            daemon=True,
        )
        self._reader_thread.start()
        logger.info("Opened USB serial port %s @ %d bps", self._port, self._baudrate)

    async def _close(self) -> None:
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=1.5)
            self._reader_thread = None
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
            self._ser = None
        logger.info("Closed USB serial port %s", self._port)

    def _read_loop(self) -> None:
        while not self._stop_event.is_set() and self._ser is not None:
            try:
                raw = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if line and self._loop is not None:
                    asyncio.run_coroutine_threadsafe(
                        self._dispatch_incoming_line(line),
                        self._loop,
                    )
            except Exception as exc:
                logger.error("Serial read error on %s: %s", self._port, exc)
                break

    def _write_line(self, command: str) -> None:
        if self._ser is None or not self._ser.is_open:
            raise RuntimeError("Serial port is not open.")
        payload = f"{command.strip()}\n".encode("ascii")
        with self._write_lock:
            self._ser.write(payload)
            self._ser.flush()

    def _notify_move_done(self) -> None:
        if self._done_event is not None:
            self._done_event.set()

    def _notify_move_aborted(self) -> None:
        self._move_aborted = True
        if self._done_event is not None:
            self._done_event.set()

    async def send_heartbeat(self) -> None:
        await asyncio.to_thread(self._write_line, "HB")

    async def send_unlock(self) -> None:
        await asyncio.to_thread(self._write_line, "UNLOCK")

    async def send_lock(self) -> None:
        await asyncio.to_thread(self._write_line, "LOCK")

    async def send_move(
        self,
        base: int,
        shoulder: int,
        elbow: int,
        gripper: int,
        timeout: float = 10.0,
    ) -> bool:
        assert self._done_event is not None
        self._done_event.clear()
        self._move_aborted = False
        cmd = f"MOVE,{base},{shoulder},{elbow},{gripper}"
        logger.info("[SERIAL -> UNO] %s", cmd)
        await asyncio.to_thread(self._write_line, cmd)
        try:
            await asyncio.wait_for(self._done_event.wait(), timeout=timeout)
        except asyncio.TimeoutError:
            logger.error("Timeout waiting for DONE after %s", cmd)
            return False
        return not self._move_aborted

    async def send_estop(self) -> None:
        self._notify_move_aborted()
        await asyncio.to_thread(self._write_line, "ESTOP")

    async def send_reset(self) -> None:
        await asyncio.to_thread(self._write_line, "RESET")
