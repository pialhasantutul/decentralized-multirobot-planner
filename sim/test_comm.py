"""Tests for comm.py (M16 step 1). Run:  python -m unittest -v test_comm"""
import math
import time
import unittest

from comm import InProcessBus, NeighbourTable, StateMessage, UDPTransport


def msg(i=0, t=0.0, x=1.0, y=2.0):
    return StateMessage(i, t, x, y, 0.5, 0.2, -0.1, 2.5, 2.5)


class TestStateMessage(unittest.TestCase):
    def test_round_trip(self):
        m = StateMessage(3, 12.3, 1.2345, 0.5, 0.7854, 0.2, -0.1, 2.5, 2.75)
        back = StateMessage.from_bytes(m.to_bytes())
        self.assertEqual(back.id, 3)
        self.assertAlmostEqual(back.x, 1.2345, places=3)   # mm precision
        self.assertAlmostEqual(back.theta, 0.7854, places=4)
        self.assertAlmostEqual(back.goal_y, 2.75)

    def test_small_enough_for_esp32(self):
        m = StateMessage(3, 123.456, 2.999, 2.999, -3.1416, -0.25, -2.0, 2.999, 2.999)
        self.assertLess(len(m.to_bytes()), 120)

    def test_missing_field_rejected(self):
        with self.assertRaises(ValueError):
            StateMessage.from_bytes(b'{"id":1,"t":0,"x":1,"y":1}')

    def test_nan_rejected(self):
        bad = b'{"id":1,"t":0,"x":NaN,"y":1,"theta":0,"v":0,"omega":0,"goal_x":0,"goal_y":0}'
        with self.assertRaises(ValueError):
            StateMessage.from_bytes(bad)

    def test_velocity_components(self):
        m = StateMessage(0, 0, 0, 0, math.pi / 2, 0.2, 0, 0, 0)
        self.assertAlmostEqual(m.vx, 0.0)
        self.assertAlmostEqual(m.vy, 0.2)


class TestInProcessBus(unittest.TestCase):
    def setUp(self):
        self.bus = InProcessBus(latency=0.05)
        for i in range(3):
            self.bus.join(i)

    def test_broadcast_to_others_not_self(self):
        self.bus.send(msg(0), now=0.0)
        self.assertEqual(self.bus.receive(0, 1.0), [])
        self.assertEqual(len(self.bus.receive(1, 1.0)), 1)
        self.assertEqual(len(self.bus.receive(2, 1.0)), 1)

    def test_latency(self):
        self.bus.send(msg(0), now=0.0)
        self.assertEqual(self.bus.receive(1, 0.03), [])        # not yet
        self.assertEqual(len(self.bus.receive(1, 0.05)), 1)    # arrived
        self.assertEqual(self.bus.receive(1, 0.10), [])        # only once

    def test_blocked_radio_sends_nothing(self):
        self.bus.blocked.add(0)
        self.bus.send(msg(0), now=0.0)
        self.assertEqual(self.bus.receive(1, 1.0), [])

    def test_drop_rate_roughly_right(self):
        bus = InProcessBus(latency=0.0, drop_prob=0.2, seed=5)
        bus.join(0)
        bus.join(1)
        for k in range(1000):
            bus.send(msg(0, t=k * 0.1), now=k * 0.1)
        got = len(bus.receive(1, 1e6))
        self.assertTrue(740 <= got <= 860, got)

    def test_rate_at_least_5_hz_with_loss(self):
        """Pass criterion: >= 5 Hz from each neighbour (10 Hz broadcast, 10 % loss)."""
        bus = InProcessBus(latency=0.02, drop_prob=0.10, seed=0)
        bus.join(0)
        bus.join(1)
        count, t = 0, 0.0
        for k in range(100):                                   # 10 s at 10 Hz
            t = k * 0.1
            bus.send(msg(1, t=t), now=t)
            count += len(bus.receive(0, t + 0.05))
        self.assertGreaterEqual(count / 10.0, 5.0)


class TestNeighbourTable(unittest.TestCase):
    def test_ignores_own_messages(self):
        tab = NeighbourTable(own_id=0)
        tab.update([msg(0)], now=0.0)
        self.assertEqual(tab.fresh(0.0), [])
        self.assertTrue(tab.comm_lost(0.0))

    def test_timeout_one_second(self):
        tab = NeighbourTable(own_id=0, timeout=1.0)
        tab.update([msg(1, t=0.0)], now=0.0)
        self.assertEqual([m.id for m in tab.fresh(0.9)], [1])
        self.assertFalse(tab.comm_lost(0.9))
        self.assertEqual(tab.fresh(1.1), [])                   # forgotten
        self.assertTrue(tab.comm_lost(1.1))                    # FR8 triggers

    def test_recovers_after_new_message(self):
        tab = NeighbourTable(own_id=0)
        tab.update([msg(1, t=0.0)], now=0.0)
        self.assertTrue(tab.comm_lost(2.0))
        tab.update([msg(1, t=2.0)], now=2.0)
        self.assertFalse(tab.comm_lost(2.0))

    def test_keeps_newest_when_out_of_order(self):
        tab = NeighbourTable(own_id=0)
        tab.update([msg(1, t=5.0, x=2.0)], now=5.0)
        tab.update([msg(1, t=4.0, x=1.0)], now=5.1)            # late, older packet
        self.assertAlmostEqual(tab.fresh(5.1)[0].x, 2.0)

    def test_many_neighbours(self):
        tab = NeighbourTable(own_id=0)
        tab.update([msg(1), msg(2), msg(3)], now=0.0)
        self.assertEqual(sorted(m.id for m in tab.fresh(0.5)), [1, 2, 3])


class TestUDP(unittest.TestCase):
    def test_loopback(self):
        try:
            a = UDPTransport(47001, peers=[("127.0.0.1", 47002)])
            b = UDPTransport(47002, peers=[("127.0.0.1", 47001)])
        except OSError as e:
            self.skipTest(f"UDP not available: {e}")
        try:
            a.send(msg(7, t=1.0))
            b.sock.sendto(b"garbage", ("127.0.0.1", 47002))    # broken packet
            got = []
            for _ in range(50):
                got += b.receive()
                if got:
                    break
                time.sleep(0.01)
            self.assertEqual([m.id for m in got], [7])
        finally:
            a.close()
            b.close()


if __name__ == "__main__":
    unittest.main()
