"""Wire-protocol helpers for the mcp-ncd server.

Pure functions (no socket, no emulator) plus the small TCP client used by
``server.py``. The wire contract is fixed by the FEAT-001 plugin
(``plugins/mcpbridge/init.lua``): newline-delimited JSON, one request -> one
response correlated by an echoed ``id``; unsolicited ``stopped`` notifications
carry an ``event`` and no ``id``.

Value/binary encoding rules (both sides honor these):

* Integers that fit in 2**53 may travel as JSON numbers; addresses and register
  values are always emitted by the plugin as ``"0x..."`` hex strings. This
  client accepts an int or a ``"0x..."``/decimal string on input and normalizes
  to a plain int for its own use, but sends large integers back as 0x-strings so
  nothing is lost to JSON float precision.
* Binary blobs travel base64-encoded in ``*_b64`` fields.

Error ``code`` values are the fixed enum shared with the plugin:
``range_overflow``, ``readonly``, ``unknown_reg``, ``bad_args``,
``not_available``, ``io_error``, ``unknown_op``, ``internal``.
"""

from __future__ import annotations

import base64
import json
import socket
from typing import Any, Optional

# Fixed error-code enum shared with the plugin (FEAT-001).
ERROR_CODES = frozenset(
    {
        "range_overflow",
        "readonly",
        "unknown_reg",
        "bad_args",
        "not_available",
        "io_error",
        "unknown_op",
        "internal",
    }
)

# JSON numbers above this lose integer precision; emit such values as 0x-strings.
_SAFE_INT_MAX = 2 ** 53


class WireError(Exception):
    """A wire-level error carrying a code from the fixed enum and a message.

    Raised both for client-side validation failures (before sending) and for
    ``{"ok": false}`` responses coming back from the plugin.
    """

    def __init__(self, code: str, message: str):
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message


# --------------------------------------------------------------------------
# value / binary codec
# --------------------------------------------------------------------------


def parse_int(value: Any, field: str = "value") -> int:
    """Accept an int or a '0x...'/decimal string; return a non-negative int.

    Bad shapes raise ``WireError('bad_args', ...)`` so callers reject input
    before anything is sent over the socket.
    """
    if isinstance(value, bool):
        # bool is an int subclass; reject it explicitly.
        raise WireError("bad_args", f"field '{field}' must be an integer or 0x-string")
    if isinstance(value, int):
        n = value
    elif isinstance(value, str):
        s = value.strip()
        try:
            if s[:2].lower() == "0x":
                n = int(s, 16)
            else:
                n = int(s, 10)
        except (ValueError, IndexError):
            raise WireError(
                "bad_args", f"field '{field}' is not an integer or 0x-string"
            )
    else:
        raise WireError(
            "bad_args", f"field '{field}' must be an integer or 0x-string"
        )
    if n < 0:
        raise WireError("bad_args", f"field '{field}' must be non-negative")
    return n


def to_hex(value: int) -> str:
    """Format an integer as a lowercase '0x' hex string (plugin convention)."""
    return "0x%x" % value


def encode_int_field(value: int) -> Any:
    """Emit an int for the wire: a JSON number when safe, else a 0x-string."""
    if 0 <= value < _SAFE_INT_MAX:
        return value
    return to_hex(value)


def b64_encode(data: bytes) -> str:
    """Base64-encode raw bytes for a ``*_b64`` field."""
    if not isinstance(data, (bytes, bytearray)):
        raise WireError("bad_args", "b64_encode expects bytes")
    return base64.b64encode(bytes(data)).decode("ascii")


def b64_decode(text: str) -> bytes:
    """Base64-decode a ``*_b64`` field to raw bytes."""
    if not isinstance(text, str):
        raise WireError("bad_args", "data_b64 must be a base64 string")
    try:
        return base64.b64decode(text, validate=False)
    except (ValueError, TypeError) as exc:
        raise WireError("bad_args", f"invalid base64: {exc}")


# --------------------------------------------------------------------------
# framing / discrimination
# --------------------------------------------------------------------------


def encode_request(req_id: int, op: str, args: dict) -> bytes:
    """Serialize one request object to a single newline-terminated JSON line."""
    obj = {"id": req_id, "op": op, "args": args}
    return (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")


def is_response(obj: Any) -> bool:
    """A response object carries an ``id`` (notifications do not)."""
    return isinstance(obj, dict) and "id" in obj


def is_notification(obj: Any) -> bool:
    """A notification object carries an ``event`` and no ``id``."""
    return isinstance(obj, dict) and "id" not in obj and "event" in obj


def split_lines(buffer: str) -> tuple[list[str], str]:
    """Split a text buffer on '\\n' into complete lines plus a trailing remainder.

    The remainder (text after the last newline) is returned so the caller can
    carry it across reads, since a frame may span multiple socket reads.
    """
    parts = buffer.split("\n")
    remainder = parts.pop()
    return [p for p in parts], remainder


def raise_for_error(resp: dict) -> dict:
    """Return ``resp['result']`` for an ok response; raise ``WireError`` otherwise.

    Maps a ``{"ok": false, "error": {code, message}}`` response to a
    ``WireError`` whose ``str`` is ``"<code>: <message>"``.
    """
    if resp.get("ok") is True:
        return resp.get("result") or {}
    err = resp.get("error") or {}
    code = err.get("code", "internal")
    message = err.get("message", "unknown error")
    raise WireError(code, message)


# --------------------------------------------------------------------------
# argument validation (enums shared with the plugin)
# --------------------------------------------------------------------------

VALID_SPACES = ("program", "data")
VALID_WP_TYPES = ("r", "w", "rw", "wr")


def validate_space(space: Any, default: str = "data") -> str:
    """Validate an optional space; return the default when omitted."""
    if space is None:
        return default
    if space not in VALID_SPACES:
        raise WireError("bad_args", "space must be 'program' or 'data'")
    return space


def validate_wp_type(wtype: Any, default: str = "w") -> str:
    """Validate an optional watchpoint access type; return the default when omitted."""
    if wtype is None:
        return default
    if wtype not in VALID_WP_TYPES:
        raise WireError("bad_args", "type must be r/w/rw")
    return wtype


# --------------------------------------------------------------------------
# screenshot inline-image safety (mirrors the plugin's degrade/validate rules)
# --------------------------------------------------------------------------

# The plugin's MAX_INLINE_BYTES (plugins/mcpbridge/init.lua). A raw RGBA payload
# larger than this is NOT inlined on the NDJSON control channel; the plugin
# degrades gracefully to a note plus the on-disk PNG path. Keep in sync with the
# plugin constant.
MAX_INLINE_BYTES = 262144  # 256 KiB of raw RGBA


def inline_image_fits(width: int, height: int, cap: int = MAX_INLINE_BYTES) -> bool:
    """Return True iff a width*height*4 RGBA buffer is within the inline cap.

    Pure logic mirroring the plugin's bound decision so the contract is guarded
    in CI without an emulator. A non-positive dimension never fits (the plugin
    degrades when the snapshot size is unavailable).
    """
    if width <= 0 or height <= 0:
        return False
    return width * height * 4 <= cap


def screenshot_result_is_safe(resp: dict, cap: int = MAX_INLINE_BYTES) -> bool:
    """Return True iff a screenshot response cannot wedge the control channel.

    A response is safe when it either omits ``image_rgba`` entirely (the
    graceful-degrade shape: ``path`` plus an optional ``note``), or carries an
    ``image_rgba`` whose decoded length equals ``width*height*4`` AND is within
    the inline cap. A mismatched or oversized ``image_rgba`` is unsafe.
    """
    if not isinstance(resp, dict):
        return False
    if "image_rgba" not in resp:
        # Degrade shape: only the path (and maybe width/height/note).
        return True
    width = resp.get("width")
    height = resp.get("height")
    if not isinstance(width, int) or not isinstance(height, int):
        return False
    if width <= 0 or height <= 0:
        return False
    try:
        decoded = b64_decode(resp["image_rgba"])
    except WireError:
        return False
    expected = width * height * 4
    return len(decoded) == expected and len(decoded) <= cap


# --------------------------------------------------------------------------
# TCP client
# --------------------------------------------------------------------------


class WireClient:
    """Thin, stateless TCP client for the plugin's listener.

    Holds only the socket and an incrementing request id. Each ``request`` sends
    one framed line and reads until the matching response id arrives, buffering
    any interleaved ``stopped`` notifications (the latest is exposed as
    ``last_stopped``).
    """

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self._sock: Optional[socket.socket] = None
        self._buf = ""
        self._next_id = 1
        self.last_stopped: Optional[dict] = None

    def connect(self) -> None:
        if self._sock is not None:
            return
        try:
            self._sock = socket.create_connection((self.host, self.port), timeout=10.0)
        except OSError as exc:
            raise WireError(
                "not_available",
                f"cannot connect to {self.host}:{self.port} "
                f"({exc}); is MAME running with -plugin mcpbridge?",
            )

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def _readline(self) -> str:
        """Return the next complete line, reading from the socket as needed."""
        assert self._sock is not None
        while True:
            lines, self._buf = split_lines(self._buf)
            if lines:
                # Re-buffer any lines beyond the first.
                if len(lines) > 1:
                    self._buf = "\n".join(lines[1:]) + "\n" + self._buf
                return lines[0]
            chunk = self._sock.recv(4096)
            if not chunk:
                raise WireError("not_available", "connection closed by MAME")
            self._buf += chunk.decode("utf-8", errors="replace")

    def request(self, op: str, args: dict) -> dict:
        """Send one request and return its ``result`` (raising on ``{ok:false}``)."""
        self.connect()
        req_id = self._next_id
        self._next_id += 1
        assert self._sock is not None
        self._sock.sendall(encode_request(req_id, op, args))
        while True:
            line = self._readline()
            if not line.strip():
                continue
            obj = json.loads(line)
            if is_notification(obj):
                self.last_stopped = obj
                continue
            if is_response(obj) and obj.get("id") == req_id:
                return raise_for_error(obj)
            # A response with a different id (shouldn't happen on a serial
            # client) is ignored.
