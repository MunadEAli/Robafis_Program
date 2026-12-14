"""Reference HMI client for the ColonyAFIS robot, protocol v1 (see docs/hmi_protocol.md).

Connects to the robot's Makeblock Bluetooth module over BLE from a laptop, sends START / STOP /
RESUME / PING, prints the frames the robot sends back, and measures how long a STOP takes to be
confirmed. Use it to check the link, and as a model for the real HMI.

Install once:   pip install bleak
Run:            python hmi_client.py                 (finds a device whose name starts with "Makeblock")
                python hmi_client.py <BLE address>   (connects to that address)
Then type a key and Enter:
    g = START    s = STOP    r = RESUME    p = PING    c = CFG AUTOTEST    h = show/hide heartbeats    q = quit
"""

import asyncio
import sys
import time

from bleak import BleakClient, BleakScanner

NOTIFY_UUID = "0000ffe2-0000-1000-8000-00805f9b34fb"   # robot -> HMI (notifications)
WRITE_UUID = "0000ffe3-0000-1000-8000-00805f9b34fb"    # HMI -> robot
NAME_PREFIX = "Makeblock"
CHUNK = 20                  # bytes per BLE write (default MTU); the robot puts the pieces back together
PING_PERIOD_S = 0.5         # protocol: PING every 500 ms
LINK_LOST_S = 1.5           # no frame from the robot for this long = link lost


def checksum(body: str) -> int:
    x = 0
    for b in body.encode("ascii"):
        x ^= b
    return x


def encode(body: str) -> bytes:
    """'START,1' -> b'$START,1*5D\\n'"""
    return f"${body}*{checksum(body):02X}\n".encode("ascii")


def decode(line: str):
    """'$ACK,1*54' -> 'ACK,1'; anything that is not a valid frame -> None."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, cs = line[1:].rsplit("*", 1)
    try:
        ok = len(cs) == 2 and int(cs, 16) == checksum(body)
    except ValueError:
        ok = False
    return body if ok else None


class Robot:
    def __init__(self, client: BleakClient):
        self.client = client
        self.seq = 0
        self.rx = bytearray()
        self.show_hb = False
        self.ping_seqs = set()
        self.stop_sent_at = None
        self.last_rx = time.monotonic()
        self.state = "?"
        props = client.services.get_characteristic(WRITE_UUID).properties
        self.with_response = "write-without-response" not in props

    async def send(self, name: str, *args: str, quiet: bool = False) -> int:
        self.seq = (self.seq + 1) % 65536
        body = ",".join([name, str(self.seq), *args])
        data = encode(body)
        for i in range(0, len(data), CHUNK):
            await self.client.write_gatt_char(WRITE_UUID, data[i:i + CHUNK], response=self.with_response)
        if not quiet:
            print(f"-> {body}")
        return self.seq

    def on_notify(self, _sender, data: bytearray) -> None:
        # Notifications arrive in pieces of up to 20 bytes: collect them, split on newlines.
        self.rx += data
        while b"\n" in self.rx:
            line, _, rest = self.rx.partition(b"\n")
            self.rx = bytearray(rest)
            body = decode(line.decode("ascii", "replace"))
            if body is None:
                continue                      # not a frame (or damaged): ignore
            self.last_rx = time.monotonic()
            self.handle(body)

    def handle(self, body: str) -> None:
        f = body.split(",")
        if f[0] == "HB":
            self.state = f[3]
            if self.show_hb:
                print(f"<- {body}")
            return
        if f[0] == "ACK" and f[1].isdigit() and int(f[1]) in self.ping_seqs:
            self.ping_seqs.discard(int(f[1]))
            return                            # PING answers: not worth printing
        if f[0] == "STATE":
            self.state = f[1]
            if self.stop_sent_at is not None and f[1] in ("ESTOP", "WAIT_RESUME"):
                ms = (time.monotonic() - self.stop_sent_at) * 1000
                print(f"   STOP confirmed after {ms:.0f} ms (target < 500 ms, rule < 3000 ms)")
                self.stop_sent_at = None
        print(f"<- {body}")

    async def pinger(self) -> None:
        warned = False
        while True:
            await asyncio.sleep(PING_PERIOD_S)
            self.ping_seqs.add(await self.send("PING", quiet=True))
            if len(self.ping_seqs) > 20:
                self.ping_seqs.clear()
            lost = time.monotonic() - self.last_rx > LINK_LOST_S
            if lost and not warned:
                print("!! LINK LOST: nothing from the robot for 1.5 s")
            elif warned and not lost:
                print("   link back")
            warned = lost


async def main() -> None:
    address = sys.argv[1] if len(sys.argv) > 1 else None
    if address is None:
        print(f"Scanning for a BLE device named {NAME_PREFIX}... (phone disconnected?)")
        device = await BleakScanner.find_device_by_filter(
            lambda d, _ad: (d.name or "").startswith(NAME_PREFIX), timeout=10.0)
        if device is None:
            print("Not found. Is the robot on, and no phone connected to it?")
            return
        address = device.address
        print(f"Found {device.name} at {address}")

    async with BleakClient(address) as client:
        robot = Robot(client)
        await client.start_notify(NOTIFY_UUID, robot.on_notify)
        print("Connected. g START, s STOP, r RESUME, p PING, c CFG AUTOTEST, h heartbeats, q quit")
        ping_task = asyncio.create_task(robot.pinger())
        loop = asyncio.get_running_loop()
        try:
            while True:
                key = (await loop.run_in_executor(None, input)).strip().lower()
                if key == "q":
                    break
                if key == "g":
                    await robot.send("START")
                elif key == "s":
                    robot.stop_sent_at = time.monotonic()
                    await robot.send("STOP")
                elif key == "r":
                    await robot.send("RESUME")
                elif key == "p":
                    await robot.send("PING")
                elif key == "c":
                    await robot.send("CFG", "AUTOTEST", "-", "2", "DEFAULT")
                elif key == "h":
                    robot.show_hb = not robot.show_hb
                    print(f"   heartbeats {'shown' if robot.show_hb else 'hidden'} (robot state: {robot.state})")
        finally:
            ping_task.cancel()
            await client.stop_notify(NOTIFY_UUID)


if __name__ == "__main__":
    asyncio.run(main())
