"""
Software network-delay injector.

Simulates a lossy/delayed network link without needing real bad WiFi.
Each packet (a command or a feedback reading) is timestamped and only
"delivered" after an artificial delay has elapsed. This lets us test the
compensator repeatably across a range of delay severities.

Usage:
    injector = DelayInjector(mean_delay=0.15, jitter=0.05, drop_rate=0.02)
    injector.send(packet)         # call whenever you'd normally send data
    ready = injector.poll()       # call every loop iteration; returns a list
                                   # of packets whose delay has elapsed
"""

import random
import time
from dataclasses import dataclass, field
from typing import Any, List


@dataclass
class _PendingPacket:
    payload: Any
    release_time: float


@dataclass
class DelayInjector:
    mean_delay: float = 0.1       # seconds, average one-way delay
    jitter: float = 0.03          # seconds, +/- random variation around the mean
    drop_rate: float = 0.0        # probability (0-1) a packet is dropped entirely
    _queue: List[_PendingPacket] = field(default_factory=list)

    def send(self, payload: Any) -> None:
        """Queue a packet to be released after a randomised delay."""
        if random.random() < self.drop_rate:
            return  # packet lost, never queued

        delay = max(0.0, random.gauss(self.mean_delay, self.jitter))
        release_time = time.monotonic() + delay
        self._queue.append(_PendingPacket(payload, release_time))

    def poll(self) -> List[Any]:
        """Return payloads whose artificial delay has elapsed. Call this
        every control loop iteration."""
        now = time.monotonic()
        ready = [p for p in self._queue if p.release_time <= now]
        self._queue = [p for p in self._queue if p.release_time > now]
        return [p.payload for p in ready]

    def pending_count(self) -> int:
        return len(self._queue)


if __name__ == "__main__":
    # Quick manual test: send 10 packets, watch them arrive late and out of order.
    injector = DelayInjector(mean_delay=0.2, jitter=0.1, drop_rate=0.1)

    for i in range(10):
        injector.send(f"packet-{i}")

    start = time.monotonic()
    received = []
    while len(received) < 10 and time.monotonic() - start < 2.0:
        received.extend(injector.poll())
        time.sleep(0.01)

    print(f"Sent 10 packets, received {len(received)} within 2s (some may be dropped):")
    print(received)
