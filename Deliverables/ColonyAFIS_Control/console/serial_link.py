"""One explicitly requested MegaPi USB session. No motion logic here."""
import os
import select
import sys
import time
import serial
from serial.tools import list_ports

def bridge(port, source, output):
    output.write(b"USB_READY\n")
    output.flush()
    while True:
        ready, _, _ = select.select([port.fileno(), source], [], [])
        if source in ready:
            data = os.read(source, 128)
            if not data:
                return
            port.write(data)
        if port.fileno() in ready:
            output.write(port.read(max(1, port.in_waiting)))
            output.flush()

def main():
    ports = [p.device for p in list_ports.comports() if p.vid is not None and
             p.device.startswith(('/dev/cu.usbserial', '/dev/cu.wchusbserial', '/dev/cu.usbmodem'))]
    if len(ports) != 1:
        print("USB_ERROR Connect exactly one MegaPi USB serial device.", flush=True)
        return
    with serial.Serial(ports[0],115200,exclusive=True,write_timeout=.3) as port:
        time.sleep(2.5)  # DTR can reboot the MegaPi
        port.reset_input_buffer()
        bridge(port,sys.stdin.fileno(),sys.stdout.buffer)

if __name__ == '__main__':
    try:
        main()
    except (OSError,serial.SerialException) as exc:
        print("USB_ERROR",str(exc),flush=True)
