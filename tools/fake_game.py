#!/usr/bin/env python3
"""Stand-alone fake game client for testing the brain<->game UDP path.

Stdlib only; does not import from brain/, so it can be copied alone to the
Linux PC. Sequence: hello -> pings -> states -> probe_summary -> bye.
"""

from __future__ import annotations

import argparse
import json
import math
import random
import socket
import sys
import time
from typing import Any

PROTOCOL_VERSION = 0
DEFAULT_PORT = 47800
HELLO_TRIES = 5
HELLO_RETRY_S = 0.4
REPLY_GRACE_S = 0.5
HELLO_POLL_S = 0.005
ROUTE_POINTS = 20
ROUTE_SPACING_M = 5.0
OTHER_VEHICLES = 3
MOD_VERSION = "0.1.0"
RECV_SIZE = 65535
MS = 1000.0


class FakeGame:
    def __init__(self, host: str, port: int) -> None:
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.seq = 0
        self.session = time.strftime("%Y%m%d_%H%M%S") + f"_fake{random.randint(1000, 9999)}"
        self.t_game = 0.0
        self.pong_rtts: dict[int, float] = {}
        self.cmd_rtts: dict[int, float] = {}
        self.sent_pings: dict[int, float] = {}
        self.sent_states: dict[int, float] = {}

    def send(self, msg_type: str, **fields: Any) -> int:
        self.seq += 1
        msg = {"type": msg_type, "v": PROTOCOL_VERSION, "seq": self.seq, "session": self.session, **fields}
        self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.addr)
        return self.seq

    def poll(self) -> None:
        """Read all pending replies and record latencies."""
        while True:
            try:
                data, _ = self.sock.recvfrom(RECV_SIZE)
            except (socket.timeout, BlockingIOError):
                return
            now = time.monotonic()
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            kind = msg.get("type")
            if kind == "pong" and msg.get("ping_seq") in self.sent_pings:
                self.pong_rtts.setdefault(msg["ping_seq"], now - self.sent_pings[msg["ping_seq"]])
            elif kind == "cmd" and msg.get("state_seq") in self.sent_states:
                self.cmd_rtts.setdefault(msg["state_seq"], now - self.sent_states[msg["state_seq"]])
            elif kind == "hello_ack":
                self.ack = msg

    ack: dict[str, Any] | None = None

    def hello(self) -> bool:
        for attempt in range(1, HELLO_TRIES + 1):
            self.send(
                "hello", mod_version=MOD_VERSION, game_version="fake",
                vehicle={"model": "fake_game", "config": "none"}, t_game=self.t_game,
            )
            deadline = time.monotonic() + HELLO_RETRY_S
            while time.monotonic() < deadline:
                self.poll()
                if self.ack is not None:
                    return True
                time.sleep(HELLO_POLL_S)
            print(f"hello attempt {attempt}/{HELLO_TRIES}: no answer")
        return False

    def make_state(self, n: int) -> dict[str, Any]:
        speed = 20.0 + 5.0 * math.sin(n / 20.0)
        route = [[ROUTE_SPACING_M * (i + 1), 0.1 * math.sin(i / 3.0)] for i in range(ROUTE_POINTS)]
        return {
            "t_game": self.t_game, "t_send": time.time(),
            "veh": {
                "speed": speed, "vel_local": [speed, 0.0, 0.0], "acc_local": [0.0, 0.0, 0.0],
                "yaw_rate": 0.0, "steer": 0.0, "throttle": 0.3, "brake": 0.0,
                "wheel_speeds": [speed] * 4, "gear": 3, "rpm": 3000, "damage": 0.0,
            },
            "route": {
                "points_local": route, "half_widths": [3.5] * ROUTE_POINTS,
                "speed_limits": [22.2] * ROUTE_POINTS, "dist_to_goal": 4820.0,
            },
            "others": [
                {"id": i, "pos_local": [20.0 + 15.0 * i, -3.4 + i], "vel_local": [-10.0, 0.0], "len": 4.6, "wid": 1.9}
                for i in range(OTHER_VEHICLES)
            ],
            "driver_override": False, "mode": "probe",
        }


def stats(values: list[float], sent: int) -> dict[str, float]:
    """min/p50/p95/max in ms plus loss percent."""
    loss = 100.0 * (sent - len(values)) / sent if sent else 0.0
    if not values:
        return {"n": 0, "loss": loss}
    s = sorted(values)
    pick = lambda q: s[min(len(s) - 1, int(q * len(s)))] * MS  # noqa: E731
    return {"n": len(s), "min": s[0] * MS, "p50": pick(0.5), "p95": pick(0.95), "max": s[-1] * MS, "loss": loss}


def fmt(name: str, st: dict[str, float]) -> str:
    if not st.get("n"):
        return f"{name}: no replies (loss {st['loss']:.1f} %)"
    return (f"{name}: min {st['min']:.2f}  p50 {st['p50']:.2f}  p95 {st['p95']:.2f}  "
            f"max {st['max']:.2f} ms  loss {st['loss']:.1f} %  (n={st['n']})")


def paced(count: int, rate: float, idle=None):
    """Yield i at fixed intervals (drift-free); call idle() while waiting."""
    start = time.monotonic()
    period = 1.0 / rate
    for i in range(count):
        target = start + i * period
        while time.monotonic() < target:
            if idle is not None:
                idle()
            time.sleep(0.0005)
        yield i


def main() -> int:
    ap = argparse.ArgumentParser(description="Fake BeamNG game client (Fearless Driver probe)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--pings", type=int, default=50)
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--duration", type=float, default=5.0)
    args = ap.parse_args()

    game = FakeGame(args.host, args.port)
    print(f"fake_game -> {args.host}:{args.port} session {game.session}")
    if not game.hello():
        print("RESULT: no brain answered (check IP, port, firewall)")
        return 2
    print(f"hello_ack ok={game.ack.get('ok')} brain_version={game.ack.get('brain_version')}")

    for _ in paced(args.pings, args.rate, game.poll):
        seq = game.send("ping", t0=time.time())
        game.sent_pings[seq] = time.monotonic()
        game.poll()
    n_states = int(args.duration * args.rate)
    for i in paced(n_states, args.rate, game.poll):
        game.t_game += 1.0 / args.rate
        seq = game.send("state", **game.make_state(i))
        game.sent_states[seq] = time.monotonic()
        game.poll()
    end = time.monotonic() + REPLY_GRACE_S
    while time.monotonic() < end:
        game.poll()

    ping_st = stats(list(game.pong_rtts.values()), len(game.sent_pings))
    cmd_st = stats(list(game.cmd_rtts.values()), len(game.sent_states))
    game.send("probe_summary", summary={
        "socket": "fake_game.py",
        "rtt_ms": {k: round(ping_st.get(k, 0.0), 3) for k in ("min", "p50", "p95", "max", "loss")},
        "states_sent": len(game.sent_states),
    })
    game.send("bye", reason="probe_done")

    print("---- summary (ms) ----")
    print(fmt("ping RTT      ", ping_st))
    print(fmt("state->cmd lat", cmd_st))
    return 0


if __name__ == "__main__":
    sys.exit(main())
