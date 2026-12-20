"""Laptop stand-in for the ESP32, for the unchanged phone app: audio + status + E-STOP.

    py -3.12 phone_bridge.py          (run_project.ps1 starts it for run_phone*.bat)

The app treats this laptop as the robot head:
  Hold to talk : phone mic  -> UDP 5010 -> laptop speaker
  Listen       : laptop mic -> UDP 5011 -> phone speaker
  UDP 5006     : HELLO / ESTOP / MIC / VOL / GAIN, answered with telemetry JSON
  UDP 5007     : "ROBOTHEAD <ip>" broadcast, so the app finds the laptop by itself
The face packets (UDP 5005) go straight to MATLAB (face_udp.m), which reports back
its packet rate and Uno state on loopback 5009 and receives E-STOP on loopback 5008.
"""
import array
import collections
import json
import select
import socket
import threading
import time

import numpy as np
import sounddevice as sd

PORT_CMD, PORT_BEACON, PORT_SPK, PORT_MIC = 5006, 5007, 5010, 5011
TO_MATLAB, FROM_MATLAB = 5008, 5009
RATE, FRAME = 16000, 320                      # 20 ms, PCM16 mono
FRAME_B = 2 * FRAME
START_B, MAX_B = 3 * FRAME_B, 10 * FRAME_B    # start at 60 ms, never hold more than 200 ms


class Speaker:
    """Jitter buffer between the network and the sound card."""

    def __init__(self):
        self.buf, self.lock, self.playing = bytearray(), threading.Lock(), False
        self.volume, self.last_seq, self.last_t = 80, None, 0.0

    def push(self, pkt, now):
        if len(pkt) < 6:
            return
        seq = pkt[0] | pkt[1] << 8
        if now - self.last_t > 1.0:            # new talk burst or app restarted
            self.last_seq = None
        if self.last_seq is not None and not 0 < (seq - self.last_seq) & 0xFFFF < 0x8000:
            return                             # late or duplicate
        self.last_seq, self.last_t = seq, now
        with self.lock:
            self.buf += pkt[4:4 + (len(pkt) - 4) // 2 * 2]
            if len(self.buf) > MAX_B:
                del self.buf[:len(self.buf) - START_B]

    def pull(self, n):
        with self.lock:
            if not self.playing and len(self.buf) >= START_B:
                self.playing = True
            if not self.playing:
                return bytes(n)
            out = bytes(self.buf[:n])
            del self.buf[:n]
            if len(out) < n:                   # underrun: refill before playing again
                self.playing = False
        samples = np.frombuffer(out.ljust(n, b"\0"), dtype="<i2").astype(np.int32)
        return (samples * self.volume // 100).astype("<i2").tobytes()

    def ms(self):
        return len(self.buf) * 1000 // (2 * RATE)


def local_ips():
    ips = socket.gethostbyname_ex(socket.gethostname())[2]
    return [ip for ip in ips if not ip.startswith(("127.", "169.254."))]


def beacon():
    for ip in local_ips():                     # one per adapter: the phone hears its own
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                s.bind((ip, 0))
                s.sendto(f"ROBOTHEAD {ip}".encode(), ("255.255.255.255", PORT_BEACON))
            except OSError:
                pass


def udp(port, host="0.0.0.0"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((host, port))
    s.setblocking(False)
    return s


def main():
    cmd, spk, stat = udp(PORT_CMD), udp(PORT_SPK), udp(FROM_MATLAB, "127.0.0.1")
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    speaker = Speaker()
    st = {"phone": None, "seen": 0.0, "mic": False, "mic_seen": 0.0, "gain": 2,
          "estop": False, "rx": 0.0, "hw": False, "stat_t": 0.0, "seq": 0}

    def on_speaker(data, frames, _time, _status):
        data[:] = speaker.pull(frames * 2)

    def on_mic(data, _frames, _time, _status):
        phone = st["phone"]
        if not st["mic"] or phone is None:
            return
        samples = np.frombuffer(bytes(data), dtype="<i2").astype(np.float32)
        samples = np.clip(samples * 2.0 ** (st["gain"] - 2), -32768, 32767).astype("<i2")
        header = array.array("H", [st["seq"] & 0xFFFF, 0]).tobytes()
        st["seq"] += 1
        try:
            out.sendto(header + samples.tobytes(), (phone, PORT_MIC))
        except OSError:
            pass

    streams = []
    for name, cls, cb in (("speaker", sd.RawOutputStream, on_speaker),
                          ("microphone", sd.RawInputStream, on_mic)):
        try:
            s = cls(samplerate=RATE, channels=1, dtype="int16", blocksize=FRAME,
                    latency="low", callback=cb)
            s.start()
            streams.append(s)
            print(f"Laptop {name}: ready")
        except Exception as e:                 # keep status and E-STOP working
            print(f"Laptop {name} unavailable: {e}")

    print(f"Laptop address(es): {', '.join(local_ips())}. Close this window to stop.")
    next_beacon = 0.0
    while True:
        ready = select.select([cmd, spk, stat], [], [], 0.2)[0]
        now = time.monotonic()
        for s in ready:
            while True:
                try:
                    data, addr = s.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:                # Windows: an earlier reply was refused
                    continue
                if s is spk:
                    speaker.push(data, now)
                elif s is stat:
                    p = data.decode("ascii", "ignore").split()
                    if len(p) == 3 and p[0] == "STAT":
                        st["rx"], st["hw"], st["stat_t"] = float(p[1]), p[2] == "1", now
                else:
                    command(data, addr, st, speaker, cmd, out, now)
        if now >= next_beacon:
            beacon()
            next_beacon = now + 1.0
        if st["mic"] and now - st["mic_seen"] > 3.0:   # the app repeats MIC 1 every second
            st["mic"] = False
        if st["phone"] and now - st["seen"] > 3.0:
            print("Phone disconnected")
            st["phone"], st["mic"] = None, False


def command(data, addr, st, speaker, cmd, out, now):
    p = data.decode("ascii", "ignore").split()
    if len(p) != 2 or not p[1].lstrip("-").isdigit():
        return
    name, value = p[0], int(p[1])
    if st["phone"] != addr[0]:
        print(f"Phone connected: {addr[0]}")
    st["phone"], st["seen"] = addr[0], now
    if name == "ESTOP":
        st["estop"] = value != 0
        out.sendto(f"ESTOP {int(st['estop'])}".encode(), ("127.0.0.1", TO_MATLAB))
    elif name == "MIC":
        st["mic"], st["mic_seen"] = value != 0, now
    elif name == "VOL":
        speaker.volume = max(0, min(100, value))
    elif name == "GAIN":
        st["gain"] = max(0, min(4, value))
    if name in ("HELLO", "ESTOP"):
        fresh = now - st["stat_t"] < 3.0
        reply = {"uno": 0 if fresh and st["hw"] else -1, "rx": st["rx"] if fresh else 0,
                 "estop": int(st["estop"]), "mic": int(st["mic"]), "vol": speaker.volume,
                 "spk": speaker.ms()}
        if name == "HELLO":
            reply["echo"] = value
        cmd.sendto(json.dumps(reply).encode(), addr)


if __name__ == "__main__":
    main()
