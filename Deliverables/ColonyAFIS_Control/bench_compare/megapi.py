"""One operator-started trial using the MegaPi hw_robot USB protocol."""
import re
import sys
import time

import serial
from serial.tools import list_ports


def choose_port():
    ports = [p.device for p in list_ports.comports() if p.vid is not None and
             (p.device.startswith("/dev/cu.usbserial") or p.device.startswith("/dev/cu.wchusbserial")
              or p.device.startswith("/dev/cu.usbmodem"))]
    if not ports:
        raise ValueError("No MegaPi USB port found. Connect the data cable and retry.")
    if len(ports) == 1:
        return ports[0]
    for i, name in enumerate(ports, 1):
        print(f"{i}. {name}")
    index = int(input("Choose the MegaPi port number > "))
    if not 1 <= index <= len(ports):
        raise ValueError("Invalid USB port selection.")
    return ports[index - 1]


def collect(port, seconds, *, transcript=None):
    lines = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        raw = port.readline()
        if raw:
            line = raw.decode("ascii", "replace").strip()
            lines.append(line)
            if transcript is not None:
                transcript.append(line)
    return lines


def send(port, key):
    port.write(b"\n" + key.encode("ascii") + b"\n")


def reply(port, key, seconds=.35, *, transcript=None):
    if transcript is not None:
        transcript.append("> " + key)
    send(port, key)
    return "\n".join(collect(port, seconds, transcript=transcript))


def report(task, trace):
    if not any("# all motors off" in line for line in trace):
        raise ValueError("STOP was sent without a reply. Switch off motor power and check the USB connection.")
    for row in trace:
        fields = row.split(",")
        try:
            if task in ("straight", "direct") and len(fields) == 5 and fields[0] == "T":
                ms, left, right, _ = map(int, fields[1:])
                return dict(ms=ms, left=-left, right=-right, edge_pct=None,
                            outcome="timed stop" if 690 <= ms <= 715 else "stopped early or late")
            if task == "line" and len(fields) == 12 and fields[0] == "R":
                ms, edge = int(fields[3]), int(fields[5])
                return dict(ms=ms, left=-int(fields[9]), right=-int(fields[10]),
                            crossed_pct=round(100*int(fields[7])/ms,2) if ms else None,
                            edge_pct=round(100 * edge / ms) if ms else None, outcome=("timed stop" if "A4_TIME_UP" in trace and ms >= 680 else fields[1]))
        except ValueError as error:
            raise ValueError(f"Malformed MegaPi trial result ({row}). Check the saved USB transcript.") from error
    raise ValueError("The MegaPi confirmed STOP but sent no trial result. Check the firmware and retry.")


def connection():
    device = choose_port()
    port = serial.Serial(port=None, baudrate=115200, timeout=.025, write_timeout=.25, exclusive=True)
    port.dtr, port.rts, port.port = True, False, device
    return port


def identify(port, *, transcript=None):
    collect(port, 2.4, transcript=transcript)
    lines = reply(port, "?", transcript=transcript).splitlines()
    for line in lines:
        match = re.fullmatch(r"COLONY_BENCH,2,([5-8]),(S[12]_LEFT),FjB,140,700,1", line)
        if match:
            return line, int(match[1]), match[2] == "S1_LEFT"
    raise ValueError("This board does not advertise isolated A4 trials. Select the current bench firmware.")


def check_sensor():
    with connection() as port:
        version, line_port, s1_left = identify(port)
        print(version)
        sensor = reply(port, "n", .65)
        previously_on = "line follower live OFF" in sensor
        if previously_on:
            sensor = reply(port, "n", .65)
        try:
            if f"line follower live ON (port {line_port})" not in sensor:
                raise ValueError(f"Port {line_port} stream was not confirmed.")
            for label, expected in (("both eyes over white", ["1","1"]),
                                    ("both eyes over a wide black patch", ["0","0"]),
                                    ("left eye on black, right eye on white", ["1","0"]),
                                    ("right eye on black, left eye on white", ["0","1"])):
                if s1_left:
                    expected.reverse()
                input("Place " + label + ", then press Return > ")
                port.reset_input_buffer()
                frames = [r.split(",")[2:] for r in collect(port,.7) if re.fullmatch(r"N,\d+,[01],[01]",r)]
                if not frames or frames[-1] != expected:
                    raise ValueError(f"{label}: expected S1/S2 {expected}, received {frames[-1] if frames else 'no sample'}.")
                print("Confirmed",label)
        finally:
            if not previously_on:
                reply(port,"n")


def run(task, *, transcript=None):
    with connection() as port:
        def exchange(key, seconds=.35):
            return reply(port, key, seconds, transcript=transcript)

        def receive(seconds):
            return collect(port, seconds, transcript=transcript)

        if transcript is not None:
            transcript.append("USB " + port.port)
        version, line_port, s1_left = identify(port, transcript=transcript)
        restore_sensor = False
        try:
            if task == "line":
                sensor = exchange("n", .65)
                restore_sensor = "line follower live ON" in sensor
                if not restore_sensor:
                    sensor = exchange("n", .65)
                if f"line follower live ON (port {line_port})" not in sensor:
                    raise ValueError("Could not read the configured stripe sensor.")
                print("Place the left eye over black and the right eye over white.")
            if input("Stow the rack and clear the path. Type RUN for the 0.7 s test > ").strip().upper() != "RUN":
                raise ValueError("Trial cancelled.")
            port.reset_input_buffer()
            if task == "line":
                rows = [r for r in receive(.62) if re.fullmatch(r"N,\d+,[01],[01]", r)]
                expected = ["0", "1"] if s1_left else ["1", "0"]
                if not rows or rows[-1].split(",")[2:] != expected:
                    raise ValueError("Reposition with the left eye over black and retry.")
            key = {"line": "j", "straight": "F", "direct": "B"}[task]
            try:
                if transcript is not None:
                    transcript.append("> " + key)
                send(port, key)
                trace = receive(.90)
            finally:
                interrupted = sys.exception()
                if transcript is not None:
                    transcript.append("> s")
                try:
                    send(port, "s")
                except OSError as error:
                    if interrupted is None:
                        raise
                    interrupted.add_note(f"Stop over USB failed: {error}")
            trace.extend(receive(.6))
            result = report(task, trace)
            return dict(result, trace=trace, firmware=version, port=port.port, offset_mm=None,
                        settings="direct PWM 140" if task == "direct" else "encoder speed, PWM request 140, preset 1")
        finally:
            if restore_sensor:
                try:
                    exchange("n", .1)
                except OSError:
                    pass
