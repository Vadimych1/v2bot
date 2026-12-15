from asyncio import Event, Lock, Queue
import asyncio
import wireio


class ArduinoSerial:
    def __init__(self, port, baudrate=115200):
        """Initialize serial connection."""
        self.serial = wireio.AsyncSerial(port, baudrate, timeout=1)

        self.last_odometry = None
        self.odometry_event = Event()

        self.running = Event()
        self._lock = Lock()

        # Incoming messages from Arduino
        self.messages = Queue()
        self._reader_task = None

    async def start(self):
        """Start the background serial reader."""
        if self._reader_task is not None:
            return

        self.running.set()
        self._reader_task = asyncio.create_task(self._reader_loop())

    async def _reader_loop(self):
        """Continuously receive messages from Arduino."""
        try:
            while self.running.is_set():
                try:
                    raw = await self.serial.read_line()

                    if not raw:
                        continue

                    if isinstance(raw, bytes):
                        text = raw.decode("utf-8", errors="replace")
                    else:
                        text = str(raw)

                    for line in text.splitlines():
                        line = line.strip()

                        if line:
                            await self.messages.put(line)

                except asyncio.TimeoutError:
                    continue

        except asyncio.CancelledError:
            raise

        finally:
            self.running.clear()

    async def receive(self, timeout=None):
        """
        Receive the next Arduino message.

        timeout=None: wait indefinitely.
        timeout=float: raise asyncio.TimeoutError if no message arrives.
        """
        if timeout is None:
            return await self.messages.get()

        return await asyncio.wait_for(self.messages.get(), timeout)

    async def iter_messages(self):
        """Asynchronously iterate over incoming messages."""
        while self.running.is_set():
            yield await self.receive()

    async def _write(self, data: str):
        if self._reader_task is None:
            await self.start()

        async with self._lock:
            await self.serial.write(data.encode("utf-8"))
            await self.serial.flush()

    async def ping(self):
        await self._write("PING\n")

    async def ik(self, x: float, y: float, z: float):
        await self._write(f"IK {x:.3f} {y:.3f} {z:.3f}\n")

    async def move(self, x: float, y: float, z: float):
        await self._write(f"MOVE {x:.3f} {y:.3f} {z:.3f}\n")

    async def move_timed(self, x: float, y: float, z: float, t: int):
        await self._write(f"MOVE {x:.3f} {y:.3f} {z:.3f} {t}\n")

    async def joint(self, a: float, b: float, c: float):
        await self._write(f"JOINT {a:.3f} {b:.3f} {c:.3f}\n")

    async def grip(self, opened: bool):
        await self._write(f"GRIP {0 if opened else 1}\n")

    async def stop(self):
        await self._write("STOP\n")

    async def status(self):
        await self._write("STATUS\n")

    async def close(self):
        """Stop reader and close serial connection."""
        self.running.clear()

        if self._reader_task is not None:
            self._reader_task.cancel()

            try:
                await self._reader_task
            except asyncio.CancelledError:
                pass

            self._reader_task = None

        await self.serial.close()
