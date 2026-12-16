"""Exercise the round-trip tool against an in-memory MAVLink peer, not RF."""
import unittest
from unittest.mock import patch
from pymavlink.dialects.v20 import common as mav
import radio_link_check

class Peer:
    def __init__(self, reply=True, sysid=1):
        self.pending = bytearray()
        self.parser = mav.MAVLink(None)
        self.tx = mav.MAVLink(None, srcSystem=sysid, srcComponent=1)
        self.reply = reply
        self.received = []
    def write(self, data):
        for byte in data:
            msg = self.parser.parse_char(bytes([byte]))
            if not msg:
                continue
            self.received.append(msg.get_type())
            hb = self.tx.heartbeat_encode(1, 0, 0, 0, 3)
            self.pending.extend(hb.pack(self.tx))
            if self.reply and msg.get_type() == "PARAM_REQUEST_READ":
                name = msg.param_id.encode() if isinstance(msg.param_id, str) else msg.param_id
                response = self.tx.param_value_encode(name, 460800, mav.MAV_PARAM_TYPE_INT32, 2, 0)
                self.pending.extend(response.pack(self.tx))
        return len(data)
    def read(self, count):
        data = bytes(self.pending[:count])
        del self.pending[:count]
        return data

class LinkCheckTests(unittest.TestCase):
    def run_peer(self, peer):
        ticks = iter(i * 0.01 for i in range(10000))
        with patch.object(radio_link_check.time, "monotonic", side_effect=lambda: next(ticks)), patch.object(radio_link_check.time, "sleep"):
            result = radio_link_check.check_link(peer, seconds=8)
        self.assertTrue(set(peer.received) <= {"HEARTBEAT", "PARAM_REQUEST_READ"})
        return result
    def test_round_trip(self):
        self.assertEqual(self.run_peer(Peer())["verdict"], "PASS")
    def test_one_way_heartbeat_is_insufficient(self):
        self.assertEqual(self.run_peer(Peer(reply=False))["verdict"], "FAIL")
    def test_wrong_peer_is_ignored(self):
        self.assertEqual(self.run_peer(Peer(sysid=42))["verdict"], "FAIL")

if __name__ == "__main__":
    unittest.main()
