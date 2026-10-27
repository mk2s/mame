"""Unit tests for the pure wire-protocol functions (no emulator, no socket)."""

import base64
import json
import os
import sys

import pytest

# Make the package root importable whether pytest is run from tools/mcp-ncd or
# from tools/mcp-ncd/tests.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import wire  # noqa: E402
from wire import (  # noqa: E402
    WireError,
    b64_decode,
    b64_encode,
    encode_int_field,
    encode_request,
    is_notification,
    is_response,
    parse_int,
    raise_for_error,
    split_lines,
    to_hex,
    validate_space,
    validate_wp_type,
)


# --------------------------------------------------------------------------
# 0x-string round-trips, above and below 2**53
# --------------------------------------------------------------------------


def test_parse_int_accepts_int_hex_decimal():
    assert parse_int(16) == 16
    assert parse_int("0x10") == 16
    assert parse_int("0X1A") == 26
    assert parse_int("42") == 42
    assert parse_int("  0xff  ") == 255


def test_parse_int_rejects_bad_shapes():
    for bad in (None, 1.5, [], {}, "nope", "0xZZ", -1, True):
        with pytest.raises(WireError) as exc:
            parse_int(bad, "addr")
        assert exc.value.code == "bad_args"


def test_hex_roundtrip_below_2_53():
    v = 0xDEADBEEF
    assert parse_int(to_hex(v)) == v
    # a JSON number is safe below 2**53
    assert encode_int_field(v) == v


def test_hex_roundtrip_above_2_53():
    v = (1 << 53) + 12345  # above the JSON-safe integer boundary
    assert v >= 2 ** 53
    encoded = encode_int_field(v)
    # large ints must be emitted as 0x-strings, not raw numbers
    assert isinstance(encoded, str)
    assert encoded.startswith("0x")
    assert parse_int(encoded) == v


def test_hex_roundtrip_full_64bit():
    v = 0xFFFFFFFFFFFFFFFF
    assert parse_int(to_hex(v)) == v


# --------------------------------------------------------------------------
# base64 encode/decode of binary blobs
# --------------------------------------------------------------------------


def test_b64_roundtrip_binary_blob():
    blob = bytes(range(256)) * 3  # 768 bytes, all byte values
    encoded = b64_encode(blob)
    assert isinstance(encoded, str)
    assert base64.b64decode(encoded) == blob
    assert b64_decode(encoded) == blob


def test_b64_roundtrip_empty():
    assert b64_encode(b"") == ""
    assert b64_decode("") == b""


def test_b64_decode_rejects_non_string():
    with pytest.raises(WireError) as exc:
        b64_decode(123)
    assert exc.value.code == "bad_args"


# --------------------------------------------------------------------------
# request / response / notification discrimination
# --------------------------------------------------------------------------


def test_encode_request_is_newline_terminated_json():
    raw = encode_request(7, "mem", {"action": "read", "addr": "0x0", "len": 16})
    assert raw.endswith(b"\n")
    obj = json.loads(raw.decode("utf-8"))
    assert obj == {
        "id": 7,
        "op": "mem",
        "args": {"action": "read", "addr": "0x0", "len": 16},
    }


def test_response_vs_notification_discrimination():
    response = {"id": 7, "ok": True, "result": {"pc": "0x0"}}
    notification = {"event": "stopped", "pc": "0x12c", "reason": "breakpoint"}

    assert is_response(response) is True
    assert is_notification(response) is False

    assert is_notification(notification) is True
    assert is_response(notification) is False

    # an object with neither id nor event is treated as neither
    assert is_response({"ok": True}) is False
    assert is_notification({"ok": True}) is False


def test_split_lines_carries_remainder():
    lines, rem = split_lines('{"id":1}\n{"id":2}\npartial')
    assert lines == ['{"id":1}', '{"id":2}']
    assert rem == "partial"

    lines, rem = split_lines("no-newline-yet")
    assert lines == []
    assert rem == "no-newline-yet"


def test_raise_for_error_maps_ok_and_error():
    assert raise_for_error({"id": 1, "ok": True, "result": {"x": 1}}) == {"x": 1}
    # ok response with no result -> empty dict
    assert raise_for_error({"id": 1, "ok": True}) == {}

    with pytest.raises(WireError) as exc:
        raise_for_error(
            {
                "id": 1,
                "ok": False,
                "error": {"code": "range_overflow", "message": "too far"},
            }
        )
    assert exc.value.code == "range_overflow"
    assert str(exc.value) == "range_overflow: too far"


def test_error_code_enum_matches_contract():
    expected = {
        "range_overflow",
        "readonly",
        "unknown_reg",
        "bad_args",
        "not_available",
        "io_error",
        "unknown_op",
        "internal",
    }
    assert wire.ERROR_CODES == expected


# --------------------------------------------------------------------------
# argument validation rejecting bad space / type / addr with bad_args
# --------------------------------------------------------------------------


def test_validate_space_default_and_reject():
    assert validate_space(None) == "data"
    assert validate_space(None, "program") == "program"
    assert validate_space("program") == "program"
    assert validate_space("data") == "data"
    with pytest.raises(WireError) as exc:
        validate_space("io")
    assert exc.value.code == "bad_args"


def test_validate_wp_type_default_and_reject():
    assert validate_wp_type(None) == "w"
    assert validate_wp_type("r") == "r"
    assert validate_wp_type("rw") == "rw"
    assert validate_wp_type("wr") == "wr"
    with pytest.raises(WireError) as exc:
        validate_wp_type("x")
    assert exc.value.code == "bad_args"


def test_bad_addr_raises_bad_args():
    with pytest.raises(WireError) as exc:
        parse_int("0xnothex", "addr")
    assert exc.value.code == "bad_args"
    assert "addr" in str(exc.value)
