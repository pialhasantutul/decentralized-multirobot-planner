"""
M16 step 1: robot-to-robot communication (decentralized: no central computer).

Every robot broadcasts a small STATE MESSAGE 10 times a second:
    id, t, x, y, theta, v, omega, goal_x, goal_y
and listens for everyone else's. The same JSON bytes can later be sent over
WiFi/UDP to and from the real ESP32 robot (M18), so the format is kept tiny.

  StateMessage    - the message itself, to/from JSON bytes
  InProcessBus    - "fake WiFi" inside the simulator: delivers each message to
                    every other robot, with optional delay and packet loss
  UDPTransport    - the same send/receive interface over real UDP sockets
  NeighbourTable  - what one robot knows about the others; forgets a neighbour
                    after `timeout` (1 s) without messages (FR8)
"""
import json
import math
import random
import socket
from dataclasses import asdict, dataclass

FIELDS = ("id", "t", "x", "y", "theta", "v", "omega", "goal_x", "goal_y")


@dataclass
class StateMessage:
    id: int
    t: float
    x: float
    y: float
    theta: float
    v: float
    omega: float
    goal_x: float
    goal_y: float

    def to_bytes(self):
        """Compact JSON, 3-4 decimals (mm / mrad precision) -> about 100 bytes."""
        d = asdict(self)
        for k in FIELDS[1:]:
            d[k] = round(d[k], 4 if k in ("theta", "omega") else 3)
        return json.dumps(d, separators=(",", ":")).encode("utf-8")

    @classmethod
    def from_bytes(cls, data):
        d = json.loads(data.decode("utf-8"))
        missing = [k for k in FIELDS if k not in d]
        if missing:
            raise ValueError(f"message is missing {missing}")
        msg = cls(int(d["id"]), *(float(d[k]) for k in FIELDS[1:]))
        if not all(math.isfinite(getattr(msg, k)) for k in FIELDS[1:]):
            raise ValueError("message has a non-finite number")
        return msg

    @property
    def vx(self):
        return self.v * math.cos(self.theta)

    @property
    def vy(self):
        return self.v * math.sin(self.theta)


class InProcessBus:
    """Simulated WiFi broadcast. Messages arrive after `latency` seconds;
    each copy is lost with probability `drop_prob` (seeded, so repeatable)."""

    def __init__(self, latency=0.02, drop_prob=0.0, seed=0):
        self.latency = latency
        self.drop_prob = drop_prob
        self.rng = random.Random(seed)
        self.in_flight = []          # (deliver_time, receiver_id, bytes)
        self.members = set()
        self.blocked = set()         # robot ids whose radio is "off" (for tests)
        self.sent = 0
        self.delivered = 0

    def join(self, robot_id):
        self.members.add(robot_id)

    def send(self, msg, now):
        if msg.id in self.blocked:
            return
        data = msg.to_bytes()
        self.sent += 1
        for rid in self.members:
            if rid != msg.id and self.rng.random() >= self.drop_prob:
                self.in_flight.append((now + self.latency, rid, data))

    def receive(self, robot_id, now):
        """All messages for robot_id that have arrived by time `now`."""
        ready = [m for m in self.in_flight if m[1] == robot_id and m[0] <= now + 1e-9]
        self.in_flight = [m for m in self.in_flight if not (m[1] == robot_id and m[0] <= now + 1e-9)]
        self.delivered += len(ready)
        return [StateMessage.from_bytes(m[2]) for m in ready]


class UDPTransport:
    """Same idea over real UDP (for the laptop <-> ESP32 step later).
    Each robot listens on its own port; send() goes to every peer address."""

    def __init__(self, listen_port, peers, host="127.0.0.1"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, listen_port))
        self.sock.setblocking(False)
        self.peers = list(peers)     # [(ip, port), ...]

    def send(self, msg, now=None):
        data = msg.to_bytes()
        for addr in self.peers:
            self.sock.sendto(data, addr)

    def receive(self, robot_id=None, now=None):
        out = []
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:          # e.g. Windows "connection reset" from a closed peer
                break
            try:
                out.append(StateMessage.from_bytes(data))
            except (ValueError, json.JSONDecodeError, UnicodeDecodeError):
                pass                 # ignore broken packets
        return out

    def close(self):
        self.sock.close()


class NeighbourTable:
    """What one robot knows about the others."""

    def __init__(self, own_id, timeout=1.0):
        self.own_id = own_id
        self.timeout = timeout
        self.latest = {}             # id -> (StateMessage, time received)
        self.last_any = None         # when ANY neighbour message last arrived

    def update(self, messages, now):
        for m in messages:
            if m.id == self.own_id:
                continue
            old = self.latest.get(m.id)
            if old is None or m.t >= old[0].t:        # ignore out-of-order old messages
                self.latest[m.id] = (m, now)
            self.last_any = now

    def fresh(self, now):
        """Neighbours heard from within the last `timeout` seconds."""
        return [m for m, rt in self.latest.values() if now - rt <= self.timeout]

    def comm_lost(self, now):
        """FR8: True if we expect neighbours but heard nothing for > timeout."""
        return self.last_any is None or now - self.last_any > self.timeout


if __name__ == "__main__":
    # Demo: 3 robots broadcast at 10 Hz for 3 s over the in-process bus with
    # 10 % packet loss. Robot 2's radio dies at t = 1.5 s.
    bus = InProcessBus(latency=0.02, drop_prob=0.10, seed=1)
    tables = {i: NeighbourTable(i) for i in range(3)}
    for i in range(3):
        bus.join(i)
    counts = {(r, s): 0 for r in range(3) for s in range(3) if r != s}
    t = 0.0
    while t < 3.0 + 1e-9:
        if abs(t - 1.5) < 1e-9:
            bus.blocked.add(2)
        for i in range(3):
            bus.send(StateMessage(i, t, 0.5 * i, 1.0, 0.0, 0.1, 0.0, 2.5, 2.5), t)
        for i in range(3):
            msgs = bus.receive(i, t + 0.05)
            for m in msgs:
                counts[(i, m.id)] += 1
            tables[i].update(msgs, t + 0.05)
        t = round(t + 0.1, 6)
    example = StateMessage(1, 12.3, 1.2345, 0.5, 0.7854, 0.2, -0.1, 2.5, 2.5).to_bytes()
    print("Example message:", example.decode())
    print(f"Message size: {len(example)} bytes")
    print(f"Sent {bus.sent}, delivered {bus.delivered} (10 % loss)")
    print(f"Robot 0 hears robot 1 at {counts[(0, 1)] / 3.0:.1f} Hz (need >= 5 Hz)")
    print(f"Robot 1 hears robot 0 at {counts[(1, 0)] / 3.0:.1f} Hz (need >= 5 Hz)")
    for i in range(3):
        print(f"Robot {i}: fresh neighbours at t=3.05 s: {sorted(m.id for m in tables[i].fresh(3.05))}"
              f"   comm_lost={tables[i].comm_lost(3.05)}")
