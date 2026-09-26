"""Runs on the laptop: measures laptop -> Pi -> laptop round-trip time over ROS 2.

Both timestamps come from this machine's monotonic clock, so the Pi's clock
drift (no RTC battery) can't corrupt the numbers.

Usage (inside the ROS container, Pi running rtt_echo.py):
    python3 /ws/src/latency/rtt_ping.py [rate_hz] [seconds]
"""
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header


def summarize(rtts_ms: list[float], sent: int) -> str:
    """Turn raw round-trip times into the lab-note summary.

    rtts_ms: one entry per ping that came back, in milliseconds (unsorted).
    sent:    how many pings were sent; sent - len(rtts_ms) were lost.

    These numbers are what will set the Pi's watchdog timeout (plan section 6),
    so choose statistics that show the worst case, not just the typical one.
    """
    lost = sent - len(rtts_ms)
    loss = f"loss {lost}/{sent} ({100.0 * lost / sent:.1f}%)" if sent else "loss n/a"
    if len(rtts_ms) < 2:
        return f"RTT: not enough replies ({len(rtts_ms)}) | {loss}"
    q = statistics.quantiles(rtts_ms, n=100)  # q[k-1] is the k-th percentile
    return (
        f"RTT ms over {len(rtts_ms)} replies: "
        f"min {min(rtts_ms):.1f} | median {q[49]:.1f} | mean {statistics.fmean(rtts_ms):.1f} | "
        f"p95 {q[94]:.1f} | p99 {q[98]:.1f} | max {max(rtts_ms):.1f} | "
        f">100ms {sum(r > 100 for r in rtts_ms)} | {loss}"
    )


class RttPing(Node):
    def __init__(self, rate_hz: float, seconds: float):
        super().__init__("rtt_ping")
        self.pub = self.create_publisher(Header, "/rtt/ping", 10)
        self.create_subscription(Header, "/rtt/pong", self.on_pong, 10)
        self.pending: dict[str, float] = {}  # seq -> monotonic send time
        self.rtts_ms: list[float] = []
        self.sent = 0
        self.total = int(rate_hz * seconds)
        self.timer = self.create_timer(1.0 / rate_hz, self.send)

    def send(self):
        if self.sent >= self.total:
            self.timer.cancel()
            return
        msg = Header(frame_id=str(self.sent))
        self.pending[msg.frame_id] = time.monotonic()
        self.pub.publish(msg)
        self.sent += 1

    def on_pong(self, msg: Header):
        t0 = self.pending.pop(msg.frame_id, None)
        if t0 is not None:
            self.rtts_ms.append((time.monotonic() - t0) * 1000.0)


def main():
    rate_hz = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    rclpy.init()
    node = RttPing(rate_hz, seconds)
    node.get_logger().info(f"sending {node.total} pings at {rate_hz} Hz; waiting for rtt_echo...")
    deadline = time.monotonic() + seconds + 2.0  # grace period for late pongs
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(summarize(node.rtts_ms, node.sent))


if __name__ == "__main__":
    main()
