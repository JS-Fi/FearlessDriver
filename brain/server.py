"""Asyncio UDP server for the Fearless Driver brain (protocol v0, see docs/protocol.md)."""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import time
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from . import __version__, protocol
from .session_log import SessionLog, log_malformed

log = logging.getLogger("brain")

PROBE_SUBDIR = "probe"
LAN_PROBE_ADDR = ("10.255.255.255", 1)  # UDP connect() sends nothing; only picks a route
MS = 1000.0
EVENT_DATA_MAX_CHARS = 200
GEAR_TEXT_MAX_CHARS = 4

Addr = tuple[str, int]


def addr_str(addr: Addr) -> str:
    return f"{addr[0]}:{addr[1]}"


def lan_addresses() -> list[str]:
    """Best-effort list of this machine's LAN IPv4 addresses."""
    found: list[str] = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(LAN_PROBE_ADDR)
            found.append(sock.getsockname()[0])
    except OSError:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if ip not in found:
                found.append(ip)
    except OSError:
        pass
    return [ip for ip in found if not ip.startswith("127.") and ip != "0.0.0.0"]


def _is_num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value == value \
        and abs(value) != float("inf")


@dataclass
class Session:
    """State and statistics of one game session."""

    session_id: str
    addr: Addr
    logger: SessionLog
    seq: int = 0
    counts: Counter[str] = field(default_factory=Counter)
    orphans: int = 0
    malformed: int = 0
    oversize_warned: bool = False
    state_n: int = 0
    first_state: float | None = None
    last_state: float | None = None
    gap_sum: float = 0.0
    gap_max: float = 0.0
    # status-line bookkeeping (see status_line)
    status_t: float = field(default_factory=time.monotonic)
    status_states: int = 0
    status_fresh: bool = False
    status_mode: str | None = None
    mode_changed: bool = False
    mode: str | None = None
    driver: str | None = None
    veh: dict[str, Any] = field(default_factory=dict)
    dist_to_goal: float | None = None

    def next_seq(self) -> int:
        self.seq += 1
        return self.seq

    def note_state(self, now: float) -> None:
        """Record a state arrival for rate/jitter stats."""
        if self.last_state is not None:
            gap = now - self.last_state
            self.gap_sum += gap
            self.gap_max = max(self.gap_max, gap)
        else:
            self.first_state = now
        self.last_state = now
        self.state_n += 1

    def note_status(self, msg: dict[str, Any]) -> None:
        """Remember what the status line needs from a `state` message."""
        self.status_states += 1
        mode = msg.get("mode")
        if isinstance(mode, str):
            self.mode = mode
            if mode != self.status_mode:
                self.mode_changed = True
        driver = msg.get("driver")
        if isinstance(driver, str):
            self.driver = driver
        veh = msg.get("veh")
        if isinstance(veh, dict):
            self.veh = veh
            self.status_fresh = True
            route = msg.get("route")
            dist = route.get("dist_to_goal") if isinstance(route, dict) else None
            self.dist_to_goal = float(dist) if _is_num(dist) else None

    def status_line(self, now: float) -> str | None:
        """Format the periodic status line, or None if nothing new; resets the counters."""
        if not (self.status_fresh or self.mode_changed):
            return None
        parts: list[str] = []
        if self.mode is not None:
            parts.append(f"mode={self.mode}")
        if self.driver is not None:
            parts.append(f"driver={self.driver}")
        speed = self.veh.get("speed")
        if _is_num(speed):
            parts.append(f"speed={speed:.1f} m/s ({round(speed * 3.6)} km/h)")
        gear = self.veh.get("gear")
        if _is_num(gear):
            parts.append(f"gear={int(gear)}")
        elif isinstance(gear, str) and gear.strip():
            # Automatic gearboxes report letters ("D", "R", "S3").
            parts.append(f"gear={gear.strip()[:GEAR_TEXT_MAX_CHARS]}")
        rpm = self.veh.get("rpm")
        if _is_num(rpm):
            parts.append(f"rpm={int(rpm)}")
        if self.dist_to_goal is not None:
            parts.append(f"dist={round(self.dist_to_goal)} m")
        line = f"status {self.session_id}: " + " ".join(parts)
        elapsed = now - self.status_t
        if elapsed > 0:
            line += f" | state {self.status_states / elapsed:.1f} Hz"
        self.status_t = now
        self.status_states = 0
        self.status_fresh = False
        self.mode_changed = False
        self.status_mode = self.mode
        return line

    def stats_line(self) -> str:
        types = ", ".join(f"{k}={v}" for k, v in sorted(self.counts.items())) or "-"
        gaps = self.state_n - 1
        if gaps > 0 and self.first_state is not None and self.last_state is not None:
            span = self.last_state - self.first_state
            rate = gaps / span if span > 0 else 0.0
            mean_ms = self.gap_sum / gaps * MS
            rate_txt = f"state {rate:.1f} Hz, gap mean {mean_ms:.1f} ms max {self.gap_max * MS:.1f} ms"
        else:
            rate_txt = "state rate n/a"
        return (
            f"session {self.session_id} [{addr_str(self.addr)}]: {types} | {rate_txt}"
            f" | malformed {self.malformed}, orphan {self.orphans}"
        )


class BrainProtocol(asyncio.DatagramProtocol):
    """Handles datagrams; replies go to each datagram's source address."""

    def __init__(self, data_dir: Path) -> None:
        self.data_dir = data_dir
        self.transport: asyncio.DatagramTransport | None = None
        self.sessions: dict[tuple[Addr, str], Session] = {}
        self.by_addr: dict[Addr, Session] = {}
        self.addr_malformed: Counter[Addr] = Counter()
        self.addr_orphans: Counter[Addr] = Counter()

    # -- asyncio callbacks -------------------------------------------------
    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def error_received(self, exc: Exception) -> None:
        log.warning("socket error: %s", exc)

    def datagram_received(self, data: bytes, addr: Addr) -> None:
        try:
            self._handle(data, addr)
        except Exception:  # a bad packet must never kill the server
            log.exception("unexpected error handling datagram from %s", addr_str(addr))

    # -- core --------------------------------------------------------------
    def _handle(self, data: bytes, addr: Addr) -> None:
        try:
            msg = protocol.decode(data)
        except protocol.ProtocolError as exc:
            self._malformed(addr, data, str(exc))
            return
        msg_type = msg["type"]
        session_id = str(msg.get("session", ""))

        if msg_type == "hello":
            self._on_hello(msg, addr, session_id)
            return

        session = self.sessions.get((addr, session_id))
        if session is None:
            self.addr_orphans[addr] += 1
            log.info("orphan %r from %s (session %r, no hello)", msg_type, addr_str(addr), session_id)
            self._log_orphan(addr, msg)
            return

        session.counts[msg_type] += 1
        session.logger.log("in", addr_str(addr), msg)
        handler = {
            "ping": self._on_ping,
            "state": self._on_state,
            "event": self._on_event,
            "probe_summary": self._on_probe_summary,
            "bye": self._on_bye,
        }.get(msg_type)
        if handler is None:
            session.malformed += 1
            log.warning("unknown message type %r in session %s", msg_type, session.session_id)
            return
        if msg_type == "state" and len(data) > protocol.MAX_STATE_BYTES and not session.oversize_warned:
            session.oversize_warned = True
            log.warning(
                "state datagram of %d bytes exceeds %d (session %s)",
                len(data), protocol.MAX_STATE_BYTES, session.session_id,
            )
        handler(session, msg)

    def _malformed(self, addr: Addr, data: bytes, reason: str) -> None:
        self.addr_malformed[addr] += 1
        sess = self.by_addr.get(addr)
        if sess is not None:
            sess.malformed += 1
        log.warning("malformed datagram from %s (%s)", addr_str(addr), reason)
        log_malformed(self.data_dir, addr_str(addr), data)

    def _log_orphan(self, addr: Addr, msg: dict[str, Any]) -> None:
        sess = self.by_addr.get(addr)
        if sess is not None:
            sess.orphans += 1
            sess.logger.log("in", addr_str(addr), msg)

    def _send(self, session: Session, msg: dict[str, Any]) -> None:
        if self.transport is None:
            return
        self.transport.sendto(protocol.encode(msg), session.addr)
        session.logger.log("out", addr_str(session.addr), msg)

    # -- handlers ----------------------------------------------------------
    def _on_hello(self, msg: dict[str, Any], addr: Addr, session_id: str) -> None:
        key = (addr, session_id)
        session = self.sessions.get(key)
        if session is None:
            old = self.by_addr.get(addr)
            if old is not None:
                log.info("replacing session %s from %s", old.session_id, addr_str(addr))
                self._close_session(old)
            session = Session(session_id, addr, SessionLog(self.data_dir, session_id))
            self.sessions[key] = session
            self.by_addr[addr] = session
            session.orphans = self.addr_orphans.get(addr, 0)
            session.malformed = self.addr_malformed.get(addr, 0)
        session.counts["hello"] += 1
        session.logger.log("in", addr_str(addr), msg)

        if msg.get("v") != protocol.PROTOCOL_VERSION:
            error = f"protocol version {msg.get('v')!r} not supported (brain speaks v{protocol.PROTOCOL_VERSION})"
            log.warning("hello from %s rejected: %s", addr_str(addr), error)
            reply = protocol.hello_ack(
                session.next_seq(), session_id, ok=False, brain_version=__version__, error=error
            )
        else:
            veh = msg.get("vehicle") if isinstance(msg.get("vehicle"), dict) else {}
            log.info(
                "hello from %s: session=%s mod=%s game=%s vehicle=%s config=%s",
                addr_str(addr), session_id, msg.get("mod_version"), msg.get("game_version"),
                veh.get("model"), veh.get("config"),
            )
            reply = protocol.hello_ack(session.next_seq(), session_id, ok=True, brain_version=__version__)
        self._send(session, reply)

    def _on_ping(self, session: Session, msg: dict[str, Any]) -> None:
        self._send(
            session,
            protocol.pong(session.next_seq(), session.session_id, ping_seq=msg.get("seq"), t0=msg.get("t0")),
        )

    def _on_state(self, session: Session, msg: dict[str, Any]) -> None:
        session.note_state(time.monotonic())
        session.note_status(msg)
        self._send(session, protocol.cmd_echo(session.next_seq(), session.session_id, state_seq=msg.get("seq")))

    def _on_event(self, session: Session, msg: dict[str, Any]) -> None:
        data = json.dumps(msg.get("data"), separators=(",", ":"), ensure_ascii=False)
        if len(data) > EVENT_DATA_MAX_CHARS:
            data = data[:EVENT_DATA_MAX_CHARS] + "..."
        log.info("event %s (session %s): %s", msg.get("event"), session.session_id, data)

    def _on_probe_summary(self, session: Session, msg: dict[str, Any]) -> None:
        log.info("probe_summary from session %s:\n%s", session.session_id,
                 json.dumps(msg.get("summary"), indent=2, ensure_ascii=False))
        directory = self.data_dir / PROBE_SUBDIR
        directory.mkdir(parents=True, exist_ok=True)
        safe = "".join(c if c.isalnum() or c in "_.-" else "_" for c in session.session_id) or "unnamed"
        path = directory / f"{safe}_summary.json"
        path.write_text(json.dumps(msg, indent=2, ensure_ascii=False), encoding="utf-8")
        log.info("probe summary written to %s", path)

    def _on_bye(self, session: Session, msg: dict[str, Any]) -> None:
        log.info("bye from session %s (reason: %s)", session.session_id, msg.get("reason"))
        log.info("final stats: %s", session.stats_line())
        self._close_session(session)

    # -- lifecycle ---------------------------------------------------------
    def _close_session(self, session: Session) -> None:
        session.logger.close()
        self.sessions.pop((session.addr, session.session_id), None)
        if self.by_addr.get(session.addr) is session:
            del self.by_addr[session.addr]

    def log_stats(self) -> None:
        for session in self.sessions.values():
            log.info("stats: %s", session.stats_line())

    def log_status(self) -> None:
        now = time.monotonic()
        for session in self.sessions.values():
            line = session.status_line(now)
            if line is not None:
                log.info("%s", line)

    def close_all(self) -> None:
        for session in list(self.sessions.values()):
            log.info("final stats: %s", session.stats_line())
            self._close_session(session)


class BrainServer:
    """Owns the UDP endpoint and the periodic stats task."""

    def __init__(self, host: str, port: int, data_dir: Path, stats_interval: float,
                 status_interval: float = 1.0) -> None:
        self.host = host
        self.port = port
        self.data_dir = data_dir
        self.stats_interval = stats_interval
        self.status_interval = status_interval
        self.proto = BrainProtocol(data_dir)
        self._transport: asyncio.DatagramTransport | None = None
        self._stats_task: asyncio.Task[None] | None = None
        self._status_task: asyncio.Task[None] | None = None

    async def start(self) -> Addr:
        """Bind the socket and return the actual (host, port)."""
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: self.proto, local_addr=(self.host, self.port)
        )
        self._transport = transport  # type: ignore[assignment]
        sockname = transport.get_extra_info("sockname")
        self.port = sockname[1]
        if self.stats_interval > 0:
            self._stats_task = asyncio.create_task(self._stats_loop())
        if self.status_interval > 0:
            self._status_task = asyncio.create_task(self._status_loop())
        return sockname[0], sockname[1]

    async def _stats_loop(self) -> None:
        while True:
            await asyncio.sleep(self.stats_interval)
            self.proto.log_stats()

    async def _status_loop(self) -> None:
        while True:
            await asyncio.sleep(self.status_interval)
            self.proto.log_status()

    async def stop(self) -> None:
        for task in (self._stats_task, self._status_task):
            if task is not None:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
        self.proto.close_all()
        if self._transport is not None:
            self._transport.close()
            self._transport = None


def startup_banner(host: str, port: int) -> str:
    ips = lan_addresses()
    ip_txt = ", ".join(ips) if ips else "unknown (check System Settings > Network)"
    return (
        f"Fearless Driver brain {__version__} listening on {host}:{port} (UDP). "
        f"This computer's LAN IPv4: {ip_txt} -- enter this IP and port {port} in the game console."
    )
