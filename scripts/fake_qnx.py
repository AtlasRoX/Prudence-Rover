"""Fake QNX side for developing the Godot sim without the VM.

It speaks the real link protocol (qnx/common/sim_protocol.h), drives the rover
straight at the goal with a naive controller (it ignores rocks), and sends
demo PATH / STATUS / EVENT messages so the overlay and HUD can be checked.
It is a test tool only: none of this logic is trusted or used on QNX.

Usage: python scripts/fake_qnx.py [--port 5556] [--seconds 0]
Then start the sim with:  -- --port=5556
"""
import argparse
import math
import select
import socket
import struct
import time

MAGIC = 0x4E445250
VERSION = 2
HDR = struct.Struct("<IHHII")
HELLO, STATE, SCAN, GOAL, RESET = 1, 2, 3, 4, 5
CMD, PATH, STATUS, EVENT = 101, 102, 103, 104
STATE_FMT = struct.Struct("<Q9fI")
SCAN_HDR = struct.Struct("<Q3fI")
CMD_FMT = struct.Struct("<Q2fI")
PATH_HDR = struct.Struct("<BBH")


class Session:
    def __init__(self, sock):
        self.sock = sock
        self.rx = b""
        self.seq = 0
        self.pose = None  # (x, y, yaw, v, flags)
        self.goal = None
        self.counts = {}
        self.points = 0
        self.ai_ok = 0
        self.ai_rej = 0

    def send(self, mtype, payload=b""):
        frame = HDR.pack(MAGIC, mtype, VERSION, self.seq, len(payload)) + payload
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.sock.sendall(frame)

    def pump(self):
        """Read what is available. Returns False when the peer closed."""
        r, _, _ = select.select([self.sock], [], [], 0)
        if not r:
            return True
        data = self.sock.recv(65536)
        if not data:
            return False
        self.rx += data
        while len(self.rx) >= HDR.size:
            magic, mtype, _ver, _seq, plen = HDR.unpack_from(self.rx)
            if magic != MAGIC:
                raise ValueError("bad magic, stream out of sync")
            if len(self.rx) < HDR.size + plen:
                break
            payload = self.rx[HDR.size:HDR.size + plen]
            self.rx = self.rx[HDR.size + plen:]
            self.handle(mtype, payload)
        return True

    def handle(self, mtype, p):
        self.counts[mtype] = self.counts.get(mtype, 0) + 1
        if mtype == STATE:
            t, x, y, z, roll, pitch, yaw, v, w, v_wheel, flags = STATE_FMT.unpack(p)
            self.pose = (x, y, yaw, v, flags)
        elif mtype == SCAN:
            t, x, y, yaw, n = SCAN_HDR.unpack_from(p)
            assert len(p) == SCAN_HDR.size + 16 * n, "scan size mismatch"
            self.points = n
        elif mtype == GOAL:
            self.goal = struct.unpack("<2f", p)
            print(f"goal {self.goal[0]:.1f}, {self.goal[1]:.1f}")
        elif mtype == HELLO:
            seed, size = struct.unpack("<If", p)
            print(f"hello: world seed {seed}, size {size:.0f} m")
        elif mtype == RESET:
            print("reset:", struct.unpack("<I", p)[0])

    def path(self, kind, verdict, pts):
        payload = PATH_HDR.pack(kind, verdict, len(pts)) + b"".join(struct.pack("<2f", *q) for q in pts)
        self.send(PATH, payload)

    def event(self, level, text):
        self.send(EVENT, bytes([level]) + text.encode())


def control(s):
    """Naive go-to-goal. Returns (v, omega)."""
    if not s.pose or not s.goal:
        return 0.0, 0.0
    x, y, yaw, _v, _f = s.pose
    dx, dy = s.goal[0] - x, s.goal[1] - y
    if math.hypot(dx, dy) < 0.6:
        return 0.0, 0.0
    err = math.atan2(dy, dx) - yaw
    err = math.atan2(math.sin(err), math.cos(err))
    w = max(-1.0, min(1.0, 2.0 * err))
    v = 0.8 if abs(err) < 0.4 else 0.15
    return v, w


def demo_paths(s, k):
    """Every third AI proposal is 'rejected' and replaced by an amber detour."""
    if not s.pose or not s.goal:
        return
    x, y = s.pose[0], s.pose[1]
    gx, gy = s.goal
    pts = [(x + (gx - x) * i / 10, y + (gy - y) * i / 10) for i in range(11)]
    if k % 3 == 2:
        bent = [(px + 3.0 * math.sin(math.pi * i / 10), py) for i, (px, py) in enumerate(pts)]
        s.path(0, 1, bent)
        s.path(2, 0, pts)
        s.ai_rej += 1
        s.event(1, "AI path REJECTED: clearance 0.12 m < 0.40 m (demo)")
    else:
        s.path(0, 0, pts)
        s.path(1, 0, pts)
        s.ai_ok += 1


def serve(port, seconds):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(1)
    print(f"fake QNX listening on 127.0.0.1:{port}")
    t_end = time.time() + seconds if seconds > 0 else None
    srv.settimeout(1.0)
    while t_end is None or time.time() < t_end:
        try:
            sock, addr = srv.accept()
        except socket.timeout:
            continue
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("sim connected from", addr)
        s = Session(sock)
        s.event(0, "fake QNX connected (test tool, not the real verifier)")
        t0 = time.time()
        next_cmd = next_path = next_status = next_print = t0
        k = 0
        try:
            while t_end is None or time.time() < t_end:
                if not s.pump():
                    break
                now = time.time()
                if now >= next_cmd:
                    next_cmd += 0.01
                    v, w = control(s)
                    s.send(CMD, CMD_FMT.pack(int(now * 1e6), v, w, 0))
                if now >= next_path:
                    next_path += 1.0
                    demo_paths(s, k)
                    k += 1
                if now >= next_status:
                    next_status += 0.5
                    st = f"mode=FAKE;ai_ok={s.ai_ok};ai_rejected={s.ai_rej};scan_pts={s.points}"
                    s.send(STATUS, st.encode())
                if now >= next_print:
                    next_print += 2.0
                    c = s.counts
                    pose = s.pose and f"({s.pose[0]:.2f}, {s.pose[1]:.2f})"
                    print(f"t={now - t0:5.1f}s state={c.get(STATE, 0)} scan={c.get(SCAN, 0)} "
                          f"pts={s.points} pose={pose} flags={s.pose and s.pose[4]}")
                time.sleep(0.002)
        except (ConnectionError, OSError) as e:
            print("link error:", e)
        finally:
            sock.close()
            print("sim disconnected; counts:", s.counts)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5556)
    ap.add_argument("--seconds", type=float, default=0, help="exit after N seconds (0 = run forever)")
    a = ap.parse_args()
    serve(a.port, a.seconds)
