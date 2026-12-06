"""D0 bring-up: send a message to the QNX echo server and check the reply.

Usage: python scripts/tcp_echo_test.py [host] [port]   (default 127.0.0.1 5555)
"""
import socket
import sys
import time

host = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
port = int(sys.argv[2]) if len(sys.argv) > 2 else 5555
msg = b"PRUDENCE ping"

t0 = time.perf_counter()
with socket.create_connection((host, port), timeout=5) as s:
    s.sendall(msg)
    reply = b""
    while len(reply) < len(msg):
        chunk = s.recv(1024)
        if not chunk:
            break
        reply += chunk
rtt_ms = (time.perf_counter() - t0) * 1000

if reply == msg:
    print(f"OK: echo from {host}:{port} in {rtt_ms:.1f} ms")
    sys.exit(0)
print(f"FAIL: sent {msg!r}, got {reply!r}")
sys.exit(1)
