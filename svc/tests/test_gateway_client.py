# SPDX-License-Identifier: GPL-3.0-or-later
"""The gateway's per-browser sender: a slow link skips stale stream messages instead of
building a backlog, and everything else still arrives, in order."""
import asyncio

from maxmount_svc.gateway import _Client


class SlowWS:
    """A WebSocket whose sends wait until the test lets them through."""

    def __init__(self):
        self.closed = False
        self.sent = []
        self.gate = asyncio.Event()

    async def send_str(self, data):
        await self.gate.wait()
        self.sent.append(data)


def test_slow_link_keeps_only_the_newest_stream_messages():
    async def run():
        ws = SlowWS()
        c = _Client(ws)
        c.put("hello")
        await asyncio.sleep(0)  # the sender is now stuck sending "hello"
        for i in range(100):
            c.put(f"tel {i}", "telemetry")
            c.put(f"lv {i}", "liveview/zwo")
            if i == 50:
                c.put("reply 1")
        c.put("capture")
        ws.gate.set()
        for _ in range(50):
            await asyncio.sleep(0)
        c.close()
        return ws.sent, c.dropped

    sent, dropped = asyncio.run(run())
    # The streams keep their first place in the queue with their newest content; the reply and
    # the capture are never dropped and keep their order.
    assert sent == ["hello", "tel 99", "lv 99", "reply 1", "capture"]
    assert dropped == 198


def test_fast_link_sends_everything():
    async def run():
        ws = SlowWS()
        ws.gate.set()
        c = _Client(ws)
        for i in range(5):
            c.put(f"tel {i}", "telemetry")
            for _ in range(5):
                await asyncio.sleep(0)
        c.close()
        return ws.sent

    assert asyncio.run(run()) == [f"tel {i}" for i in range(5)]


def test_pass_plan_without_a_chosen_plan():
    """A pass mount-svc found no plan for has no 'chosen' message: the plan reads 'no plan fits'
    (it was a KeyError, which broke opening some SOCRATES conjunctions)."""
    from types import SimpleNamespace

    from maxmount_svc.gateway import Gateway
    from maxmount_svc.proto import mpb

    rep = mpb.PassesReply(ok=True, passes=[mpb.PassInfo(rise_ns=100, culmination_ns=150, set_ns=200)])
    gw = SimpleNamespace(_svc_passes=lambda *a: rep, _add_lighting=lambda d: None)
    ok, msg, data = Gateway._pass_plan(gw, {"name": "X", "line1": "1", "line2": "2", "rise_ns": "100", "set_ns": "200"})
    assert ok and msg == "planned X: no plan fits" and data["pass"]["chosen"] == {}
