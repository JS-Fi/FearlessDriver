import asyncio
import json
import socket
import tempfile
import unittest
from pathlib import Path

from brain.server import BrainServer, Session
from brain.session_log import SessionLog

TIMEOUT = 0.5
SESSION = "test_session"


class ServerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.data = Path(self.tmp.name)
        self.server = BrainServer("127.0.0.1", 0, self.data, stats_interval=0,
                                   status_interval=0)
        self.addr = await self.server.start()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(("127.0.0.1", 0))
        self.loop = asyncio.get_running_loop()

    async def asyncTearDown(self) -> None:
        self.sock.close()
        await self.server.stop()
        self.tmp.cleanup()

    def send(self, msg: dict | bytes) -> None:
        data = msg if isinstance(msg, bytes) else json.dumps(msg).encode()
        self.sock.sendto(data, self.addr)

    async def recv(self) -> dict:
        data, _ = await asyncio.wait_for(self.loop.sock_recvfrom(self.sock, 65535), TIMEOUT)
        return json.loads(data)

    async def expect_silence(self) -> None:
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wait_for(self.loop.sock_recvfrom(self.sock, 65535), 0.2)

    def msg(self, msg_type: str, seq: int = 1, **kw) -> dict:
        return {"type": msg_type, "v": 0, "seq": seq, "session": SESSION, **kw}

    async def hello(self) -> dict:
        self.send(self.msg("hello", mod_version="0.1.0", vehicle={"model": "m"}))
        return await self.recv()

    async def test_hello_ok(self) -> None:
        ack = await self.hello()
        self.assertEqual(ack["type"], "hello_ack")
        self.assertTrue(ack["ok"])
        self.assertEqual(ack["rate_hz"], 20)
        self.assertIsNone(ack["profile"])
        self.assertEqual(ack["session"], SESSION)

    async def test_hello_wrong_version(self) -> None:
        self.send({**self.msg("hello"), "v": 99})
        ack = await self.recv()
        self.assertFalse(ack["ok"])
        self.assertIn("error", ack)

    async def test_ping_pong(self) -> None:
        await self.hello()
        self.send(self.msg("ping", seq=7, t0=123.5))
        pong = await self.recv()
        self.assertEqual(pong["type"], "pong")
        self.assertEqual(pong["ping_seq"], 7)
        self.assertEqual(pong["t0"], 123.5)
        self.assertIn("t_brain", pong)

    async def test_state_gets_echo_cmd(self) -> None:
        await self.hello()
        self.send(self.msg("state", seq=1234, veh={"speed": 1.0}))
        cmd = await self.recv()
        self.assertEqual(cmd["type"], "cmd")
        self.assertEqual(cmd["mode"], "echo")
        self.assertEqual(cmd["state_seq"], 1234)

    async def test_brain_seq_increments(self) -> None:
        ack = await self.hello()
        self.send(self.msg("ping", seq=2, t0=1.0))
        pong = await self.recv()
        self.assertEqual((ack["seq"], pong["seq"]), (1, 2))

    async def test_garbage_and_unknown_type_do_not_crash(self) -> None:
        await self.hello()
        self.send(b"\x00garbage{")
        self.send(b'{"no_type": 1}')
        self.send(self.msg("bogus"))
        self.send(self.msg("ping", seq=5, t0=1.0))
        pong = await self.recv()
        self.assertEqual(pong["type"], "pong")
        self.assertTrue((self.data / "sessions" / "_malformed.jsonl").exists())

    async def test_state_before_hello_is_ignored(self) -> None:
        self.send(self.msg("state", seq=1))
        await self.expect_silence()
        self.assertEqual(sum(self.server.proto.addr_orphans.values()), 1)

    async def test_probe_summary_written(self) -> None:
        await self.hello()
        self.send(self.msg("probe_summary", seq=2, summary={"rtt_ms": {"p50": 2.0}}))
        path = self.data / "probe" / f"{SESSION}_summary.json"
        for _ in range(20):
            if path.exists():
                break
            await asyncio.sleep(0.02)
        self.assertEqual(json.loads(path.read_text())["summary"]["rtt_ms"]["p50"], 2.0)

    async def test_session_log_has_in_and_out(self) -> None:
        await self.hello()
        self.send(self.msg("ping", seq=2, t0=1.0))
        await self.recv()
        self.send(self.msg("bye", seq=3, reason="done"))
        await asyncio.sleep(0.1)
        lines = (self.data / "sessions" / f"{SESSION}.jsonl").read_text().splitlines()
        records = [json.loads(line) for line in lines]
        self.assertEqual({r["dir"] for r in records}, {"in", "out"})
        self.assertTrue(all({"t_wall", "addr", "msg"} <= r.keys() for r in records))
        self.assertEqual(self.server.proto.sessions, {})

    async def test_new_hello_replaces_session(self) -> None:
        await self.hello()
        self.send({**self.msg("hello"), "session": "other"})
        await self.recv()
        self.assertEqual([s.session_id for s in self.server.proto.sessions.values()], ["other"])

    async def test_event_accepted_without_reply(self) -> None:
        await self.hello()
        self.send(self.msg("event", seq=2, event="ai_on", t_send=1.0, data={"ge_frame": 1}))
        await self.expect_silence()
        proto = self.server.proto
        session = next(iter(proto.sessions.values()))
        self.assertEqual(session.counts["event"], 1)
        self.assertEqual(session.malformed, 0)
        self.server.proto.close_all()
        lines = (self.data / "sessions" / f"{SESSION}.jsonl").read_text().splitlines()
        events = [json.loads(x) for x in lines if json.loads(x)["msg"]["type"] == "event"]
        self.assertEqual([e["dir"] for e in events], ["in"])

    async def test_state_with_driving_mode_gets_echo(self) -> None:
        await self.hello()
        self.send(self.msg("state", seq=9, mode="driving", driver="ai", veh={"speed": 2.0}))
        cmd = await self.recv()
        self.assertEqual((cmd["mode"], cmd["state_seq"]), ("echo", 9))


class StatusLineTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.s = Session("s1", ("127.0.0.1", 1), SessionLog(Path(self.tmp.name), "s1"))
        self.addCleanup(self.s.logger.close)
        self.s.status_t = 100.0

    def full_state(self) -> dict:
        return {"mode": "driving", "driver": "ai",
                "veh": {"speed": 23.4, "gear": 4, "rpm": 5200.4},
                "route": {"dist_to_goal": 1233.6}}

    def test_full_format_and_rate(self) -> None:
        for _ in range(20):
            self.s.note_status(self.full_state())
        self.assertEqual(
            self.s.status_line(101.0),
            "status s1: mode=driving driver=ai speed=23.4 m/s (84 km/h) gear=4 rpm=5200"
            " dist=1234 m | state 20.0 Hz",
        )

    def test_none_without_new_state(self) -> None:
        self.s.note_status(self.full_state())
        self.assertIsNotNone(self.s.status_line(101.0))
        self.assertIsNone(self.s.status_line(102.0))

    def test_keepalive_only_gives_none_unless_mode_changed(self) -> None:
        self.s.note_status(self.full_state())
        self.s.status_line(101.0)
        self.s.note_status({"mode": "driving", "idle": True})
        self.assertIsNone(self.s.status_line(102.0))
        self.s.note_status({"mode": "parked", "idle": True})
        line = self.s.status_line(103.0)
        assert line is not None
        self.assertIn("mode=parked", line)

    def test_missing_fields_omitted(self) -> None:
        self.s.note_status({"mode": "manual", "veh": {"speed": 0.0}})
        line = self.s.status_line(101.0)
        assert line is not None
        self.assertNotIn("gear", line)
        self.assertNotIn("dist", line)
        self.assertNotIn("driver", line)

    def test_string_gear_printed_short(self) -> None:
        self.s.note_status({"mode": "driving", "veh": {"speed": 5.0, "gear": " S3 "}})
        line = self.s.status_line(101.0)
        assert line is not None
        self.assertIn("gear=S3 ", line)
        self.s.note_status({"mode": "driving", "veh": {"speed": 5.0, "gear": "DRIVE-LONG"}})
        line = self.s.status_line(102.0)
        assert line is not None
        self.assertIn("gear=DRIV ", line)
        self.s.note_status({"mode": "driving", "veh": {"speed": 5.0, "gear": "  "}})
        line = self.s.status_line(103.0)
        assert line is not None
        self.assertNotIn("gear", line)


if __name__ == "__main__":
    unittest.main()
