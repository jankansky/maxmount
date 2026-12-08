# SPDX-License-Identifier: GPL-3.0-or-later
"""The GVSP reader (gvsp.py) on packets shaped like the GS1380's (firmware 1.42): a leader with
payload type 0 and leftover pixel bytes, block ID 1 every frame, 1464-byte data payloads."""
import numpy as np

from maxmount_svc import gvsp

W, H, PAYLOAD = 1360, 1024, 1464


def packets(img: np.ndarray, block: int = 1, garbage: bytes = b"\x46\x00\x3b\x00" * 9):
    data = img.astype("<u2").tobytes()
    n = -(-len(data) // PAYLOAD)
    hdr = lambda fmt, pid: b"\0\0" + block.to_bytes(2, "big") + bytes([fmt]) + pid.to_bytes(3, "big")  # noqa: E731
    out = [hdr(gvsp.LEADER, 0) + garbage]
    out += [hdr(gvsp.DATA, i + 1) + data[i * PAYLOAD:(i + 1) * PAYLOAD] for i in range(n)]
    out.append(hdr(gvsp.TRAILER, n + 1) + b"\0" * 10)
    return out


def test_rebuilds_frames_ignoring_the_leader():
    rng = np.random.default_rng(1)
    img = rng.integers(0, 4096, (H, W), dtype=np.uint16)
    asm = gvsp.Assembler(W * H * 2, PAYLOAD)
    assert asm.n_packets == 1903  # 1902 full + one short, as captured from the camera
    pk = packets(img)
    body = pk[1:-1]
    order = [pk[0]] + body[::-1][:10] + body[:-10] + [pk[-1]]  # some data out of order
    got = [r for r in (asm.feed(p, i) for i, p in enumerate(order)) if r is not None]
    assert len(got) == 1 and asm.frames == 1 and asm.dropped == 0
    frame = np.frombuffer(got[0][0], "<u2").reshape(H, W)
    assert np.array_equal(frame, img)


def test_drops_a_frame_with_a_lost_packet_and_recovers():
    img = np.arange(W * H, dtype=np.uint32).astype(np.uint16).reshape(H, W)
    asm = gvsp.Assembler(W * H * 2, PAYLOAD)
    first = packets(img)
    del first[500]  # lost on the wire
    out = [asm.feed(p, 0) for p in first]
    assert not any(out) and asm.dropped == 1  # the trailer shows it incomplete
    second = [asm.feed(p, 1) for p in packets(img)]  # same block ID: told apart by the leader
    done = [r for r in second if r is not None]
    assert len(done) == 1 and np.array_equal(np.frombuffer(done[0][0], "<u2").reshape(H, W), img)
    # Packets before any leader, duplicates and stray IDs are ignored.
    asm2 = gvsp.Assembler(W * H * 2, PAYLOAD)
    pk = packets(img)
    assert asm2.feed(pk[5], 0) is None and asm2.feed(b"\0" * 4, 0) is None
    asm2.feed(pk[0], 0)
    asm2.feed(pk[1], 0)
    asm2.feed(pk[1], 0)
    assert asm2._got == PAYLOAD


def test_mono8():
    img = (np.arange(W * H) % 251).astype(np.uint8).reshape(H, W)
    asm = gvsp.Assembler(W * H, PAYLOAD)
    data = img.tobytes()
    n = -(-len(data) // PAYLOAD)
    hdr = lambda fmt, pid: b"\0\0\0\x01" + bytes([fmt]) + pid.to_bytes(3, "big")  # noqa: E731
    asm.feed(hdr(1, 0) + b"\0" * 36, 0)
    res = [asm.feed(hdr(3, i + 1) + data[i * PAYLOAD:(i + 1) * PAYLOAD], 0) for i in range(n)]
    assert res[-1] is not None and np.array_equal(np.frombuffer(res[-1][0], np.uint8).reshape(H, W), img)


def test_ipv4():
    assert gvsp.ipv4("10.42.0.4") == "10.42.0.4" and gvsp.ipv4("::ffff:10.42.0.4") == "10.42.0.4"


def test_repair_values_beyond_the_sensor():
    a = np.full((3, 4), 700, np.uint16)
    a[2, 2:] = 19968  # the GS1380's last-row junk
    a[0, 0] = 5000
    r = gvsp.repair(a, 12)
    assert r.max() == 700 and r.dtype == np.uint16
    assert gvsp.repair(a, 16) is a
