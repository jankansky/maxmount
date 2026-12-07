# SPDX-License-Identifier: GPL-3.0-or-later
"""Push notifications through ntfy (https://ntfy.sh or a self-hosted server): the gateway hands
over its alerts and each one is posted once (remembered on disk across restarts), so an alert
reaches the phone or desktop ntfy app with the browser closed or asleep.

The topic name is the only secret (anyone who knows it can read and post): it is read from the
MM_NTFY_TOPIC environment variable or the topic_file, never from the system file in git. An
access token (self-hosted servers, reserved topics) from MM_NTFY_TOKEN or token_file. The
message carries the alert: object, kind, reasons and times, nothing about the site.
"""
from __future__ import annotations

import json
import logging
import os
import threading
import time
import urllib.request
from pathlib import Path

from .config import NotifySettings

log = logging.getLogger(__name__)

NS = 1_000_000_000
PRIORITY = {"impact": "5", "critical": "5", "high": "4"}      # ntfy: 5 max (bypasses do-not-disturb on phones if allowed), 4 high
TAGS = {"impact": "rotating_light,boom", "critical": "warning", "high": "telescope"}


def _read(path: str) -> str:
    try:
        return Path(path).expanduser().read_text().strip()
    except OSError:
        return ""


def _post(url: str, body: bytes, headers: dict, timeout: float = 20.0) -> None:
    req = urllib.request.Request(url, data=body, headers=headers, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:  # noqa: S310 - the configured ntfy server
        r.read()


def message(a: dict) -> tuple[str, str]:
    """(title, body) for an alert."""
    kind = a.get("kind", "alert")
    title = f"{'IMPACT' if a['priority'] == 'impact' else a['priority'].upper()}: {a['des']} ({kind})"
    lines = list(a.get("reasons") or [])
    if a.get("time_ns"):
        lines.append(time.strftime("%Y-%m-%d %H:%M UTC", time.gmtime(int(a["time_ns"]) / NS))
                     + (" (best tonight)" if kind in ("bright supernova", "neutron star merger") else ""))
    if a.get("visibility"):
        lines.append(a["visibility"])
    return title, "\n".join(lines)


class Notifier:
    """send(alerts): posts the alerts not sent before. post(url, body, headers) is replaceable
    (tests). Posts run in a background thread; failures are retried with the next send()."""

    def __init__(self, cfg: NotifySettings, state_dir: Path, post=None):
        self.cfg = cfg
        self.post = post or _post
        self.state = Path(state_dir) / "notified.json"
        self._lock = threading.Lock()
        self._pending: set[str] = set()
        try:
            self.sent: dict[str, float] = json.loads(self.state.read_text())
        except (OSError, ValueError):
            self.sent = {}
        self.topic = os.environ.get("MM_NTFY_TOPIC") or _read(cfg.topic_file)
        self.token = os.environ.get("MM_NTFY_TOKEN") or _read(cfg.token_file)
        self.note = ("off" if not cfg.enabled else f"ntfy topic set ({cfg.server})" if self.topic
                     else f"no ntfy topic: set MM_NTFY_TOPIC or write it to {cfg.topic_file}")

    @property
    def active(self) -> bool:
        return self.cfg.enabled and bool(self.topic)

    def send(self, alerts: list[dict]) -> None:
        if not self.active:
            return
        with self._lock:
            fresh = [a for a in alerts if a["key"] not in self.sent and a["key"] not in self._pending]
            self._pending.update(a["key"] for a in fresh)
        if fresh:
            threading.Thread(target=self._send, args=(fresh,), daemon=True, name="ntfy").start()

    def _send(self, alerts: list[dict]) -> None:
        url = self.cfg.server.rstrip("/")  # JSON publishing: UTF-8 title and body, topic in the body
        for a in alerts:
            title, body = message(a)
            doc = {"topic": self.topic, "title": title, "message": body, "priority": int(PRIORITY.get(a["priority"], "3")),
                   "tags": TAGS.get(a["priority"], "telescope").split(",")}
            if a.get("url"):
                doc["click"] = a["url"]
            headers = {"Content-Type": "application/json", "User-Agent": "maxmount"}
            if self.token:
                headers["Authorization"] = f"Bearer {self.token}"
            try:
                self.post(url, json.dumps(doc).encode("utf-8"), headers)
            except Exception as e:  # noqa: BLE001 - offline: sent again with the next update
                log.warning("ntfy: %s: %s", a["key"], e)
                with self._lock:
                    self._pending.discard(a["key"])
                continue
            log.info("ntfy: sent %s", a["key"])
            with self._lock:
                self._pending.discard(a["key"])
                self.sent[a["key"]] = time.time()
                old = time.time() - 30 * 86400
                self.sent = {k: t for k, t in self.sent.items() if t > old}
                try:
                    self.state.parent.mkdir(parents=True, exist_ok=True)
                    self.state.write_text(json.dumps(self.sent))
                except OSError as e:
                    log.warning("ntfy state: %s", e)
