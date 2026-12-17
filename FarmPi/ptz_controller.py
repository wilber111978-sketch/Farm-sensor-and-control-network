"""Reliable ONVIF PTZ control for FarmPi cameras.

Why this exists: cheap iCSee/XM cameras answer ONVIF slowly over WiFi and
sometimes drop a request. Sending each command on a fresh connection, with no
retry, made PTZ laggy, and a lost STOP left the camera turning.

How it works:
- One background worker per camera owns a single kept-alive HTTP connection,
  so only one request is ever in flight to the camera (they dislike concurrency).
- The browser sets a *desired velocity*; the worker sends only the latest one.
  Old moves never queue up behind each other.
- STOP is retried until the camera accepts it.
- While a button is held the browser sends a heartbeat. If it stops arriving
  (tablet asleep, WiFi dropped) the worker stops the camera on its own.
"""

import http.client
import threading
import time

SOAP_HEADERS = {"Content-Type": "application/soap+xml; charset=utf-8"}
ENVELOPE = (
    '<?xml version="1.0" encoding="UTF-8"?>'
    '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope"'
    ' xmlns:tptz="http://www.onvif.org/ver20/ptz/wsdl"'
    ' xmlns:tt="http://www.onvif.org/ver10/schema">'
    "<s:Body>{body}</s:Body></s:Envelope>"
)
STILL = (0.0, 0.0, 0.0)


class PtzError(RuntimeError):
    pass


class PtzController:
    HEARTBEAT_TIMEOUT_S = 1.5   # stop if the held button's heartbeat goes quiet
    REQUEST_TIMEOUT_S = 2.0
    MAX_BACKOFF_S = 5.0

    def __init__(self, host, port, profile, path="/onvif/ptz", log=print):
        self.host, self.port, self.profile, self.path = host, int(port), profile, path
        self.log = log
        self._conn = None
        self._io_lock = threading.Lock()
        self._cond = threading.Condition()
        self._desired = STILL
        self._sent = STILL          # what the camera last accepted (None = unknown)
        self._heartbeat_at = 0.0
        self._oneshot = None        # (label, body) for home / preset
        self._thread = None
        self._fail_streak = 0
        # health
        self._last_ms = None
        self._avg_ms = None
        self._ok_total = 0
        self._err_total = 0
        self._last_error = None
        self._last_ok_at = None
        self._watchdog_stops = 0

    # ---------- public API (called from Flask request threads) ----------
    def move(self, x, y, z):
        with self._cond:
            self._desired = (round(x, 3), round(y, 3), round(z, 3))
            self._heartbeat_at = time.monotonic()
            self._ensure_thread()
            self._cond.notify()

    def heartbeat(self):
        with self._cond:
            self._heartbeat_at = time.monotonic()

    def stop(self):
        with self._cond:
            self._desired = STILL
            self._ensure_thread()
            self._cond.notify()

    def goto_home(self):
        self._queue_oneshot("home", f"<tptz:GotoHomePosition>{self._token()}</tptz:GotoHomePosition>")

    def goto_preset(self, preset_token):
        safe = (str(preset_token).replace("&", "&amp;").replace("<", "&lt;")
                .replace(">", "&gt;").replace('"', "&quot;"))
        self._queue_oneshot(
            "preset",
            f"<tptz:GotoPreset>{self._token()}<tptz:PresetToken>{safe}</tptz:PresetToken></tptz:GotoPreset>",
        )

    def request(self, body_xml):
        """Send one request now and return the raw reply (used for GetPresets)."""
        with self._io_lock:
            return self._post(body_xml)

    def health(self):
        moving = self._desired != STILL
        return {
            "ok": self._last_ok_at is not None and self._fail_streak == 0,
            "responding": self._fail_streak == 0,
            "last_ms": self._last_ms,
            "avg_ms": None if self._avg_ms is None else round(self._avg_ms),
            "ok_total": self._ok_total,
            "error_total": self._err_total,
            "last_error": self._last_error,
            "seconds_since_ok": None if self._last_ok_at is None else round(time.monotonic() - self._last_ok_at, 1),
            "moving": moving,
            "watchdog_stops": self._watchdog_stops,
        }

    # ---------- internals ----------
    def _token(self):
        return f"<tptz:ProfileToken>{self.profile}</tptz:ProfileToken>"

    def _queue_oneshot(self, label, body):
        with self._cond:
            self._desired = STILL      # a goto replaces any manual move
            self._sent = None          # make sure a stop goes out first
            self._oneshot = (label, body)
            self._ensure_thread()
            self._cond.notify()

    def _ensure_thread(self):
        if self._thread is None or not self._thread.is_alive():
            self._thread = threading.Thread(target=self._run, name=f"ptz-{self.host}", daemon=True)
            self._thread.start()

    def _velocity_body(self, velocity):
        x, y, z = velocity
        if velocity == STILL:
            return (f"<tptz:Stop>{self._token()}"
                    "<tptz:PanTilt>true</tptz:PanTilt><tptz:Zoom>true</tptz:Zoom></tptz:Stop>")
        parts = ""
        if x or y:
            parts += f'<tt:PanTilt x="{x}" y="{y}"/>'
        if z:
            parts += f'<tt:Zoom x="{z}"/>'
        return f"<tptz:ContinuousMove>{self._token()}<tptz:Velocity>{parts}</tptz:Velocity></tptz:ContinuousMove>"

    def _close(self):
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

    def _post(self, body_xml):
        """One request on the kept-alive connection; reconnects once if it went stale."""
        payload = ENVELOPE.format(body=body_xml).encode("utf-8")
        last_error = None
        for attempt in (1, 2):
            started = time.monotonic()
            try:
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(self.host, self.port, timeout=self.REQUEST_TIMEOUT_S)
                self._conn.request("POST", self.path, body=payload, headers=SOAP_HEADERS)
                response = self._conn.getresponse()
                data = response.read()
                if (response.getheader("Connection") or "").lower() == "close":
                    self._close()
                if response.status >= 400:
                    raise PtzError(f"Camera returned HTTP {response.status}")
                self._record_ok((time.monotonic() - started) * 1000)
                return data
            except PtzError as error:
                last_error = error
                break                      # camera answered with an error: don't hammer it
            except (OSError, http.client.HTTPException) as error:
                self._close()
                last_error = PtzError(f"Could not reach camera PTZ service: {error}")
        self._record_error(str(last_error))
        raise last_error

    def _record_ok(self, ms):
        self._last_ms = round(ms)
        self._avg_ms = ms if self._avg_ms is None else self._avg_ms * 0.8 + ms * 0.2
        self._ok_total += 1
        self._last_ok_at = time.monotonic()
        self._fail_streak = 0

    def _record_error(self, message):
        self._err_total += 1
        self._fail_streak += 1
        self._last_error = message

    def _run(self):
        while True:
            with self._cond:
                if self._desired == self._sent and self._oneshot is None:
                    self._cond.wait(timeout=0.25)
                now = time.monotonic()
                if self._desired != STILL and now - self._heartbeat_at > self.HEARTBEAT_TIMEOUT_S:
                    self._desired = STILL
                    self._watchdog_stops += 1
                    self.log("[PTZ] heartbeat lost - stopping camera")
                target = self._desired
                job = self._oneshot if target == STILL and self._sent == STILL else None
                if job:
                    self._oneshot = None

            if target != self._sent:
                try:
                    with self._io_lock:
                        self._post(self._velocity_body(target))
                    with self._cond:
                        self._sent = target
                except PtzError as error:
                    with self._cond:
                        self._sent = None      # unknown: the loop will try again
                    self.log(f"[PTZ] {'stop' if target == STILL else 'move'} failed: {error}")
                    # Back off while the camera is unreachable, but keep trying.
                    time.sleep(min(self.MAX_BACKOFF_S, 0.15 * (2 ** min(self._fail_streak, 5))))
                continue

            if job:
                label, body = job
                try:
                    with self._io_lock:
                        self._post(body)
                except PtzError as error:
                    self.log(f"[PTZ] {label} failed: {error}")
