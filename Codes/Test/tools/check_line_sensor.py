"""Read the two line sensor eyes from the installed hw_robot test over USB."""

import argparse
import sys
import time

import serial


def read_for(connection, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        raw = connection.read_until()
        if raw:
            yield raw.decode("ascii", errors="replace").strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB serial port, for example /dev/cu.usbserial-2130")
    parser.add_argument("--seconds", type=float, default=15, help="Duration of the sensor readout")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")

    with serial.Serial(args.port, 115200, timeout=.15, write_timeout=.5, exclusive=True) as connection:
        startup = list(read_for(connection, 2))
        if not any("ColonyAFIS hw_robot" in line for line in startup):
            connection.write(b"\nh\n")
            help_lines = list(read_for(connection, .7))
            if not any("n line follower live" in line for line in help_lines):
                print("The board did not identify itself as the hw_robot test.", file=sys.stderr)
                return 1
        connection.write(b"\nn\n")
        response = list(read_for(connection, .7))
        if any("line follower live OFF" in line for line in response):
            connection.write(b"\nn\n")
            response = list(read_for(connection, .7))
        status = next((line for line in response if "line follower live ON" in line), "")
        if not status:
            print("No line-sensor stream from the MegaPi.", file=sys.stderr)
            return 1
        print(status, flush=True)
        print("Time (ms) | S1 | S2. 0 = black, 1 = white.", flush=True)
        for lines in (response, read_for(connection, args.seconds)):
            for line in lines:
                fields = line.split(",")
                if len(fields) == 4 and fields[0] == "N":
                    print(" | ".join(fields[1:]), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
