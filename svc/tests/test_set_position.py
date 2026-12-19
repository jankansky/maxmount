# SPDX-License-Identifier: GPL-3.0-or-later
"""SetPosition through mount-rt: a manual reference (el levelled by eye, latched as 0)."""
import math
import time

import pytest

from maxmount_svc.mount import MountError

from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_ident import _enable


def _act(client, axis: str) -> float:
    time.sleep(0.1)
    return client.axis(axis, timeout=3.0).act_position_rad


def test_set_position_while_disabled_and_refused_while_enabled(served):  # noqa: F811
    client, _ = served
    ok, msg = client.set_position("el", math.radians(1.5))
    assert ok, msg
    assert _act(client, "el") == pytest.approx(math.radians(1.5), abs=1e-6)
    _enable(client, "el")
    try:
        with pytest.raises(MountError, match="disable it first"):
            ok, msg = client.set_position("el", 0.0)
            if not ok:
                raise MountError(msg)
    finally:
        client.disable("el")
