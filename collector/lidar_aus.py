#!/usr/bin/env python3
"""Lidar-Motor ausschalten (RPLIDAR A2M12), auf dem Roboter, wenn der Treiber schon beendet ist.

Der Treiber lässt den Motor beim Beenden weiterlaufen. Am 17.12.2026 ausprobiert: STOP, Drehzahl 0 und DTR/RTS allein
wirken nicht, mit der Folge unten bleibt der Motor stehen. Beim nächsten Start schaltet der Treiber ihn wieder ein.
Tut nichts, wenn noch ein Programm das Lidar benutzt. Wird von "start_fm stop" aufgerufen.
"""
import array
import fcntl
import os
import struct
import subprocess
import sys
import termios
import time

PORT, BAUD = "/dev/rplidar", 256000
TCGETS2, TCSETS2, BOTHER = 0x802C542A, 0x402C542B, 0o010000     # für Baudraten, die termios nicht kennt

if not os.path.exists(PORT):
    sys.exit(f"Lidar nicht gefunden ({PORT})")
if subprocess.run(["fuser", os.path.realpath(PORT)], capture_output=True).stdout.strip():
    sys.exit("Lidar wird noch benutzt, Motor bleibt an")

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
buf = array.array("B", bytes(44))
fcntl.ioctl(fd, TCGETS2, buf)
t = list(struct.unpack("4I20B2I", buf.tobytes()))
t[0] = t[1] = t[3] = 0
t[2] = BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL    # ohne HUPCL: Leitungen bleiben nach dem Schließen so
t[-1] = t[-2] = BAUD
fcntl.ioctl(fd, TCSETS2, struct.pack("4I20B2I", *t))

os.write(fd, b"\xa5\x25")                                       # STOP: Messen beenden
time.sleep(0.3)
fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
time.sleep(0.5)
os.write(fd, b"\xa5\xf0\x02\x00\x00\x57")                       # Motorleistung (PWM) 0
time.sleep(1.0)
os.write(fd, b"\xa5\x40")                                       # RESET
time.sleep(1.0)
os.close(fd)
print("Stoppsignal an den Lidar-Motor geschickt")
