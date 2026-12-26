#!/usr/bin/env python3
"""ride_recorder: record a manual RCBot3 drive (on ROBU), to study it later.

Runs on ROBU next to RCBot3 and only listens: it copies RCBot3's UDP packets off the
network interface (a raw packet socket, like tcpdump). It does not bind RCBot3's port,
send anything, or touch GPIO, so the drive is not affected in any way.

Each packet becomes one CSV row:
  cmd   remote -> ROBU, about 20 a second: what the driver asks for
        (direction, set speed, wheel balance, camera pan/tilt)
  tele  ROBU -> remote, 10 a second: what ROBU does
        (direction, PWM left/right after ramping and balance, ultrasonic distance,
         wheel speeds from the encoders in get_speed's units)
Empty cells: the field is not in that kind of packet. distance_cm -1 = no echo.

  python3 telemetry/ride_recorder.py [--port 9100] [--iface wlan0] [--out ride_logs]
  Stop with Ctrl-C, or: pkill -f ride_recorder.py   (the file is complete either way)
"""
import argparse
import csv
import os
import signal
import socket
import struct
import sys
import time

FIELDS = ["t_s", "time", "type", "dir", "speed_set", "balance", "pan", "tilt",
          "pwm_left", "pwm_right", "distance_cm", "speed_left", "speed_right",
          "camera", "seq"]
ETH_P_ALL = 0x0003   # all protocols: a socket for IP only would miss outgoing packets

stop = False


def on_signal(signum, frame):
    global stop
    stop = True


def parse(payload):
    """One RCBot3 packet -> dict of CSV fields, or None."""
    try:
        words = payload.decode("ascii").split()
    except UnicodeDecodeError:
        return None
    if len(words) >= 8 and words[0] == "ROBU3":
        # ROBU3 <seq> <dir> <speed> <balance> <pan> <tilt> <quit> [<camera>]
        row = dict(type="cmd", seq=words[1], dir=words[2], speed_set=words[3],
                   balance=words[4], pan=words[5], tilt=words[6])
        if len(words) >= 9:
            row["camera"] = words[8]
        return row
    if len(words) >= 6 and words[0] == "ROBU3T":
        # ROBU3T <dir> <pwm_left> <pwm_right> <distance_cm> <camera> [<speed_left> <speed_right>]
        row = dict(type="tele", dir=words[1], pwm_left=words[2], pwm_right=words[3],
                   distance_cm=words[4], camera=words[5])
        if len(words) >= 8:
            row["speed_left"], row["speed_right"] = words[6], words[7]
        return row
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=9100, help="RCBot3's UDP port (default 9100)")
    ap.add_argument("--iface", default="wlan0", help="network interface (default wlan0)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ride_logs"),
                    help="folder for the CSV files (default ride_logs next to this script)")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETH_P_ALL))
    sock.bind((args.iface, 0))
    sock.settimeout(0.5)

    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, time.strftime("ride_%Y%m%d_%H%M%S.csv"))
    f = open(path, "w", newline="")
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    print("Recording RCBot3 packets (UDP %d on %s) to %s" % (args.port, args.iface, path), flush=True)

    t0 = time.time()
    counts = {"cmd": 0, "tele": 0}
    last_flush = last_report = t0
    while not stop:
        try:
            frame, addr = sock.recvfrom(2048)
        except socket.timeout:
            frame = None
        except InterruptedError:
            continue
        now = time.time()
        if frame and len(frame) >= 42 and frame[12:14] == b"\x08\x00":   # IPv4
            # SOCK_RAW frames start with the 14-byte Ethernet header (Wi-Fi shows up
            # as Ethernet), then the IPv4 header, then the UDP header
            ip = frame[14:]
            ihl = (ip[0] & 0x0F) * 4
            if ip[0] >> 4 == 4 and ip[9] == 17 and len(ip) >= ihl + 8:
                sport, dport = struct.unpack("!HH", ip[ihl:ihl + 4])
                if args.port in (sport, dport):
                    row = parse(ip[ihl + 8:])
                    if row:
                        row["t_s"] = "%.3f" % (now - t0)
                        row["time"] = time.strftime("%H:%M:%S", time.localtime(now)) + ".%03d" % int(now % 1 * 1000)
                        w.writerow(row)
                        counts[row["type"]] += 1
        if now - last_flush >= 1.0:
            f.flush()
            last_flush = now
        if now - last_report >= 10.0:
            print("%6.0f s: %d commands, %d telemetry rows" % (now - t0, counts["cmd"], counts["tele"]),
                  flush=True)
            last_report = now
    f.close()
    print("Stopped. %d commands, %d telemetry rows in %s" % (counts["cmd"], counts["tele"], path), flush=True)


if __name__ == "__main__":
    sys.exit(main())
