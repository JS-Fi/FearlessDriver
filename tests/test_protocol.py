import unittest

from brain import protocol

COMMON = {"type", "v", "seq", "session"}


class ProtocolTests(unittest.TestCase):
    def test_round_trip(self) -> None:
        msg = {"type": "ping", "v": 0, "seq": 3, "session": "s", "t0": 1.5, "x": [1, 2]}
        self.assertEqual(protocol.decode(protocol.encode(msg)), msg)

    def test_invalid_json(self) -> None:
        with self.assertRaises(protocol.ProtocolError):
            protocol.decode(b"{not json")
        with self.assertRaises(protocol.ProtocolError):
            protocol.decode(b"\xff\xfe")

    def test_not_object(self) -> None:
        with self.assertRaises(protocol.ProtocolError):
            protocol.decode(b"[1, 2]")

    def test_missing_type(self) -> None:
        with self.assertRaises(protocol.ProtocolError):
            protocol.decode(b'{"v": 0}')

    def test_builders_have_common_fields(self) -> None:
        msgs = [
            protocol.hello_ack(1, "s", ok=True, brain_version="x"),
            protocol.hello_ack(1, "s", ok=False, brain_version="x", error="bad"),
            protocol.pong(2, "s", ping_seq=7, t0=1.0),
            protocol.cmd_echo(3, "s", state_seq=9),
        ]
        for msg in msgs:
            self.assertTrue(COMMON <= msg.keys(), msg)
            self.assertEqual(msg["v"], protocol.PROTOCOL_VERSION)
            self.assertEqual(msg["session"], "s")

    def test_cmd_echo_neutral(self) -> None:
        msg = protocol.cmd_echo(1, "s", state_seq=5)
        self.assertEqual(msg["mode"], "echo")
        self.assertEqual((msg["steer"], msg["throttle"], msg["brake"]), (0.0, 0.0, 0.0))
        self.assertIsNone(msg["target_speed"])
        self.assertEqual(msg["state_seq"], 5)


if __name__ == "__main__":
    unittest.main()
