#!/usr/bin/env python3
"""Why does the RPLIDAR A1 time out?  python3 tools/lidar_check.py [/dev/rplidar]   (stop the stack first: it needs the port)
Asks the lidar the same question the driver does and says which step failed: no port, no permission, no reply (the usual: no power / motor
cable / adapter board), a reply that is not an RPLIDAR (wrong port or baud rate), a bad health status, or no scan data after the motor
started. Exit code 0 only when it works."""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/rplidar'


def ask(s, cmd, n, wait=0.6):
    s.reset_input_buffer()
    s.write(b'\xA5' + cmd)
    time.sleep(wait)
    return s.read(n)


def main():
    try:
        s = serial.Serial(PORT, 115200, timeout=1.0)
    except serial.SerialException as e:
        return print(f'FAIL cannot open {PORT}: {e}\n  no such port = the adapter is not seen (cable, hub, udev rule); permission = add yourself to dialout.') or 1
    s.dtr = False                      # the A1 adapter board drives the motor from this line
    time.sleep(2.0)                    # spin-up
    info = ask(s, b'\x50', 27)
    if not info:
        print('FAIL no reply at all (0 bytes) at 115200. The port opens, so the USB adapter is fine; the lidar does not answer. In order of likelihood:\n'
              '  1. the motor does not spin: no power or no motor signal -> reseat the cable between the adapter board and the lidar head, try another USB cable/port\n'
              '  2. the head or the adapter board is dead -> swap the board or the lidar\n'
              '  3. wrong port: the adapter on this port is not the lidar (check /dev/rplidar against the udev serial number)')
        return 1
    if not info.startswith(b'\xA5\x5A') or len(info) < 27:
        print(f'FAIL reply is not an RPLIDAR answer ({info.hex()[:40]}): wrong device on this port, or a different baud rate (A1: 115200, A2/A3: 256000)')
        return 1
    print(f'OK  answers: model {info[7]}, firmware {info[9]}.{info[8]}, hardware {info[10]}')
    health = ask(s, b'\x52', 10)
    status = health[7] if len(health) >= 8 else None
    print({0: 'OK  health good', 1: 'WARN health: warning', 2: 'FAIL health: error (power the lidar off and on)'}.get(status, f'WARN health unreadable: {health.hex()}'))
    s.write(b'\xA5\x20')               # start scanning, count the bytes for a second
    time.sleep(0.3)
    s.reset_input_buffer()
    time.sleep(1.0)
    n = len(s.read(20000))
    s.write(b'\xA5\x25')
    print(f'{"OK " if n > 2000 else "FAIL"} scan data: {n} bytes in 1 s (a spinning A1 gives about 9000)')
    s.close()
    return 0 if n > 2000 and status in (0, 1) else 1


if __name__ == '__main__':
    sys.exit(main())
