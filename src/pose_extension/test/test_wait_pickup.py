"""WaitForPickup: gone for gone_sec, then back for back_sec (the customer took the order)."""
from types import SimpleNamespace as NS

from pose_extension.pose_extension_node import PoseExtension


class Ctl:
    cancelled = False

    def __init__(self, script):
        self.script, self.t = script, 0.0

    def sleep(self, dt):
        self.t += dt


def run(script, timeout_ms=5000, monkeypatch=None):
    ctl = Ctl(script)
    fake = NS(_fresh=lambda kind: NS(persons=[1] if script(ctl.t) else []))
    import time
    real = time.monotonic
    time.monotonic = lambda: ctl.t
    try:
        return PoseExtension._wait_pickup(fake, {'timeout_ms': str(timeout_ms)}, ctl)[0]
    finally:
        time.monotonic = real


def test_left_the_view_and_came_back_succeeds():
    assert run(lambda t: not (1.0 <= t < 2.5))


def test_always_there_or_never_back_fails():
    assert not run(lambda t: True)
    assert not run(lambda t: t < 1.0)


def test_a_flicker_shorter_than_gone_sec_does_not_count():
    assert not run(lambda t: not (1.0 <= t < 1.4))
