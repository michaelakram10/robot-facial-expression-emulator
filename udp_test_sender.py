"""Send vision_tracker-style packets to the Simulink twin (no camera needed).

    py -3.12 udp_test_sender.py                 # 10 s of a slow sweep on every channel
    py -3.12 udp_test_sender.py --pose 230,230,240,180,180,150,150,180,180,90 --seconds 5

Packet (same as vision_tracker.py): seq,t_epoch_s,a0..a9,emotion\n  at 30 Hz.
"""
import argparse
import math
import socket
import time

NEUTRAL = [180.0] * 9 + [90.0]
SPAN = [40, 40, 40, 25, 20, 30, 30, 30, 30, 20]     # sweep amplitude per channel


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--pose", help="10 comma-separated angles to hold instead of the sweep")
    a = ap.parse_args()

    pose = [float(v) for v in a.pose.split(",")] if a.pose else None
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t0, seq = time.time(), 0
    while time.time() - t0 < a.seconds:
        t = time.time() - t0
        if pose:
            ang = pose
        else:
            ang = [n + sp * math.sin(2 * math.pi * 0.25 * t + i * 0.6)
                   for i, (n, sp) in enumerate(zip(NEUTRAL, SPAN))]
        seq += 1
        msg = "%d,%.3f,%s,%d\n" % (seq, time.time(), ",".join("%.1f" % v for v in ang), 0)
        s.sendto(msg.encode("ascii"), (a.ip, a.port))
        time.sleep(1.0 / a.rate)
    print("udp_test_sender: %d packets in %.1f s" % (seq, time.time() - t0))


if __name__ == "__main__":
    main()
