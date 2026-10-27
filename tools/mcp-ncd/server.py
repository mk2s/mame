#!/usr/bin/env python3
"""mcp-ncd: an MCP stdio server that drives a running MAME ncd19c session.

This is a thin, stateless proxy in front of the ``mcpbridge`` MAME Lua plugin
(FEAT-001). It exposes every plugin capability as a distinct MCP tool and
translates each tool call into one newline-delimited JSON wire request over a
loopback TCP socket to the plugin's listener.

Launch MAME first (never pass ``-debugger none``)::

    /home/mk2s/Documents/mame/mame ncd19c -debug \\
      -pluginspath /home/mk2s/Documents/mame/.worktrees/mcp-control/plugins \\
      -plugin mcpbridge -window -nothrottle

Then run this server over stdio::

    python -m mcp_ncd.server      # if installed as a package
    python server.py              # directly

Configuration (environment):

* ``MAME_MCP_HOST`` (default ``127.0.0.1``)
* ``MAME_MCP_PORT`` (default ``2160``; gdbstub uses 2159)

The server holds only the socket connection and an incrementing request id; all
range/readonly/region safety invariants are enforced by the plugin (the single
authoritative point that holds the live handles).
"""

from __future__ import annotations

import asyncio
import os
import tempfile
import time

import mcp.types as types
from mcp.server import Server
from mcp.server.lowlevel.server import NotificationOptions
from mcp.server.models import InitializationOptions
from mcp.server.stdio import stdio_server

try:  # allow both "python server.py" and "python -m mcp_ncd.server"
    from wire import (
        WireClient,
        WireError,
        b64_decode,
        b64_encode,
        parse_int,
        validate_space,
        validate_wp_type,
    )
except ImportError:  # pragma: no cover - package-style import
    from .wire import (  # type: ignore
        WireClient,
        WireError,
        b64_decode,
        b64_encode,
        parse_int,
        validate_space,
        validate_wp_type,
    )

SERVER_NAME = "mcp-ncd"
SERVER_VERSION = "0.0.1"

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 2160


def make_client() -> WireClient:
    """Build a wire client from MAME_MCP_HOST / MAME_MCP_PORT."""
    host = os.environ.get("MAME_MCP_HOST", DEFAULT_HOST)
    port_s = os.environ.get("MAME_MCP_PORT", str(DEFAULT_PORT))
    try:
        port = int(port_s, 10)
    except ValueError:
        port = DEFAULT_PORT
    return WireClient(host, port)


# A single shared client for the process (stateless beyond socket + id counter).
_client = make_client()


def _normalize_addr_fields(args: dict, fields) -> dict:
    """Return a copy of ``args`` with the named integer fields normalized to int.

    Raises ``WireError('bad_args', ...)`` BEFORE sending if a present field is
    not an int or 0x-string. Omitted fields are left out.
    """
    out = dict(args)
    for f in fields:
        if f in out and out[f] is not None:
            out[f] = parse_int(out[f], f)
    return out


# --------------------------------------------------------------------------
# MCP server + tool definitions
# --------------------------------------------------------------------------

server: Server = Server(SERVER_NAME)


_INT_OR_HEX = {
    "type": ["integer", "string"],
    "description": "integer or '0x...' hex string",
}


TOOLS: list[types.Tool] = [
    types.Tool(
        name="mame_status",
        description=(
            "Report CPU halt state and program counter. Returns "
            "{halted, pc, cpu_tag}. Pre-boot the result is "
            "{halted:true, pc:'0x0', cpu_tag:':cpu'}. Poll this after "
            "mame_exec run/step_over to observe a subsequent halt."
        ),
        inputSchema={"type": "object", "properties": {}, "additionalProperties": False},
    ),
    types.Tool(
        name="mame_breakpoint",
        description=(
            "Manage execution breakpoints on :cpu. action=set {addr[,cond][,act]} "
            "-> {index}; action=clear {index} (or none to clear all) -> {cleared}; "
            "action=list -> array of {index,address,enabled,condition,action}."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": ["set", "clear", "list"]},
                "addr": _INT_OR_HEX,
                "index": _INT_OR_HEX,
                "cond": {"type": "string"},
                "act": {"type": "string"},
            },
            "required": ["action"],
        },
    ),
    types.Tool(
        name="mame_watchpoint",
        description=(
            "Manage memory watchpoints. action=set {space,type,addr,len[,cond][,act]} "
            "-> {index}; action=clear {index} (or none to clear all) -> {cleared}; "
            "action=list {space} -> array of watchpoints. space is program|data "
            "(default data); type is r|w|rw (default w)."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": ["set", "clear", "list"]},
                "space": {"type": "string", "enum": ["program", "data"]},
                "type": {"type": "string", "enum": ["r", "w", "rw", "wr"]},
                "addr": _INT_OR_HEX,
                "len": _INT_OR_HEX,
                "index": _INT_OR_HEX,
                "cond": {"type": "string"},
                "act": {"type": "string"},
            },
            "required": ["action"],
        },
    ),
    types.Tool(
        name="mame_memory",
        description=(
            "Read or write CPU-view memory (side-effect-free direct access). "
            "action=read {space,addr,len} -> {data_b64,addr,len}; "
            "action=write {space,addr,data_b64} -> {written} (the decoded length "
            "of data_b64 is authoritative for the write length). space is "
            "program|data (default data). CPU-view writes into 0x0-0x3ffff are "
            "prom-mapped and blocked (readonly); use mame_load to change ROM."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": ["read", "write"]},
                "space": {"type": "string", "enum": ["program", "data"]},
                "addr": _INT_OR_HEX,
                "len": _INT_OR_HEX,
                "data_b64": {"type": "string"},
            },
            "required": ["action", "addr"],
        },
    ),
    types.Tool(
        name="mame_register",
        description=(
            "Read, write, or enumerate CPU registers while halted. "
            "action=enumerate -> array of {name,writeable,value,size}; "
            "action=read {name} -> {name,value,writeable}; "
            "action=write {name,value} -> {name,value} (read-only registers such "
            "as XIP/NIP return readonly; unknown names return unknown_reg)."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": ["read", "write", "enumerate"]},
                "name": {"type": "string"},
                "value": _INT_OR_HEX,
            },
            "required": ["action"],
        },
    ),
    types.Tool(
        name="mame_exec",
        description=(
            "Control execution. action=step {[count]} -> synchronous "
            "{state:'stop',pc}; action=step_over -> {state:'running'} (heuristic: "
            "temp breakpoints at pc+4/pc+8, deferred); action=run -> "
            "{state:'running'} (deferred); action=halt -> {state:'stop'}. For run "
            "and step_over the CPU has NOT stopped yet: poll mame_status to observe "
            "the halt."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "action": {
                    "type": "string",
                    "enum": ["step", "step_over", "run", "halt"],
                },
                "count": _INT_OR_HEX,
            },
            "required": ["action"],
        },
    ),
    types.Tool(
        name="mame_load",
        description=(
            "Load a host file into a memory region (default ':prom') before boot. "
            "The server reads the host file at path (missing/unreadable -> "
            "io_error), base64-encodes it, and sends {region,offset,data_b64,"
            "verify}. Returns {written,verified,region}."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "path": {"type": "string"},
                "region": {"type": "string"},
                "offset": _INT_OR_HEX,
                "verify": {"type": "boolean"},
            },
            "required": ["path"],
        },
    ),
    types.Tool(
        name="mame_screenshot",
        description=(
            "Capture a screenshot. If path is omitted the server synthesizes an "
            "absolute temp path. inline=true additionally returns raw RGBA pixels "
            "as image_rgba (base64) with width/height. Returns {path[,image_rgba,"
            "width,height]}; the returned path is always a real file."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "path": {"type": "string"},
                "inline": {"type": "boolean"},
            },
            "additionalProperties": False,
        },
    ),
    types.Tool(
        name="mame_info",
        description=(
            "Enumerate the machine map: {cpus, screens, spaces}. cpus lists "
            "{tag,shortname,name} for debuggable devices; screens lists "
            "{tag,width,height,refresh}; spaces lists {name,address_mask,"
            "data_width} for :cpu."
        ),
        inputSchema={"type": "object", "properties": {}, "additionalProperties": False},
    ),
    types.Tool(
        name="mame_disassemble",
        description=(
            "Best-effort disassembly via the debugger console 'dasm' command. The "
            "server passes a temp file path, the plugin writes disassembly there, "
            "and the server reads it back and returns {addr,count,text}. Indirect "
            "and dependent on the console dasm file format; returns not_available "
            "if the console command or read-back fails."
        ),
        inputSchema={
            "type": "object",
            "properties": {
                "addr": _INT_OR_HEX,
                "count": _INT_OR_HEX,
            },
            "required": ["addr"],
        },
    ),
]


@server.list_tools()
async def list_tools() -> list[types.Tool]:
    return TOOLS


# --------------------------------------------------------------------------
# tool dispatch
# --------------------------------------------------------------------------


def _handle_status(args: dict) -> dict:
    return _client.request("status", {})


def _handle_breakpoint(args: dict) -> dict:
    action = args.get("action")
    if action not in ("set", "clear", "list"):
        raise WireError("bad_args", "action must be set/clear/list")
    out: dict = {"action": action}
    if action == "set":
        if args.get("addr") is None:
            raise WireError("bad_args", "bp set requires 'addr'")
        out["addr"] = parse_int(args["addr"], "addr")
        for f in ("cond", "act"):
            if args.get(f) is not None:
                out[f] = str(args[f])
    elif action == "clear":
        if args.get("index") is not None:
            out["index"] = parse_int(args["index"], "index")
    return _client.request("bp", out)


def _handle_watchpoint(args: dict) -> dict:
    action = args.get("action")
    if action not in ("set", "clear", "list"):
        raise WireError("bad_args", "action must be set/clear/list")
    out: dict = {"action": action}
    if action in ("set", "list"):
        out["space"] = validate_space(args.get("space"), "data")
    if action == "set":
        out["type"] = validate_wp_type(args.get("type"), "w")
        if args.get("addr") is None or args.get("len") is None:
            raise WireError("bad_args", "wp set requires 'addr' and 'len'")
        out["addr"] = parse_int(args["addr"], "addr")
        out["len"] = parse_int(args["len"], "len")
        for f in ("cond", "act"):
            if args.get(f) is not None:
                out[f] = str(args[f])
    elif action == "clear":
        if args.get("index") is not None:
            out["index"] = parse_int(args["index"], "index")
    return _client.request("wp", out)


def _handle_memory(args: dict) -> dict:
    action = args.get("action")
    if action not in ("read", "write"):
        raise WireError("bad_args", "action must be read/write")
    out: dict = {"action": action, "space": validate_space(args.get("space"), "data")}
    if args.get("addr") is None:
        raise WireError("bad_args", "mem requires 'addr'")
    out["addr"] = parse_int(args["addr"], "addr")
    if action == "read":
        if args.get("len") is None:
            raise WireError("bad_args", "mem read requires 'len'")
        out["len"] = parse_int(args["len"], "len")
    else:  # write
        if args.get("data_b64") is None:
            raise WireError("bad_args", "mem write requires 'data_b64'")
        # Validate base64 locally so bad input fails before sending.
        b64_decode(args["data_b64"])
        out["data_b64"] = args["data_b64"]
    return _client.request("mem", out)


def _handle_register(args: dict) -> dict:
    action = args.get("action")
    if action not in ("read", "write", "enumerate"):
        raise WireError("bad_args", "action must be read/write/enumerate")
    out: dict = {"action": action}
    if action in ("read", "write"):
        name = args.get("name")
        if not isinstance(name, str) or not name:
            raise WireError("bad_args", "reg requires a non-empty 'name'")
        out["name"] = name
    if action == "write":
        if args.get("value") is None:
            raise WireError("bad_args", "reg write requires 'value'")
        out["value"] = parse_int(args["value"], "value")
    return _client.request("reg", out)


def _handle_exec(args: dict) -> dict:
    action = args.get("action")
    if action not in ("step", "step_over", "run", "halt"):
        raise WireError("bad_args", "action must be step/step_over/run/halt")
    out: dict = {"action": action}
    if action == "step" and args.get("count") is not None:
        out["count"] = parse_int(args["count"], "count")
    return _client.request("exec", out)


def _handle_load(args: dict) -> dict:
    path = args.get("path")
    if not isinstance(path, str) or not path:
        raise WireError("bad_args", "load requires 'path'")
    # The SERVER reads the host file so it need not be reachable from MAME's CWD.
    try:
        with open(path, "rb") as fh:
            data = fh.read()
    except OSError as exc:
        raise WireError("io_error", str(exc))
    out: dict = {
        "region": args.get("region") or ":prom",
        "offset": parse_int(args["offset"], "offset") if args.get("offset") is not None else 0,
        "data_b64": b64_encode(data),
        "verify": True if args.get("verify") is None else bool(args["verify"]),
    }
    return _client.request("load", out)


def _handle_screenshot(args: dict) -> dict:
    path = args.get("path")
    if path is None:
        ts = time.strftime("%Y%m%d-%H%M%S")
        path = os.path.join(tempfile.gettempdir(), f"ncd19c-{ts}.png")
    else:
        if not isinstance(path, str) or not path:
            raise WireError("bad_args", "screenshot 'path' must be a non-empty string")
        path = os.path.abspath(path)
    out: dict = {"path": path, "inline": bool(args.get("inline", False))}
    return _client.request("screenshot", out)


def _handle_info(args: dict) -> dict:
    return _client.request("info", {})


def _handle_disassemble(args: dict) -> dict:
    if args.get("addr") is None:
        raise WireError("bad_args", "dasm requires 'addr'")
    addr = parse_int(args["addr"], "addr")
    count = parse_int(args["count"], "count") if args.get("count") is not None else 1
    fd, path = tempfile.mkstemp(prefix="ncd19c-dasm-", suffix=".txt")
    os.close(fd)
    try:
        self_result = _client.request("dasm", {"path": path, "addr": addr, "count": count})
        try:
            with open(path, "r", errors="replace") as fh:
                text = fh.read()
        except OSError as exc:
            raise WireError("not_available", f"dasm output unreadable: {exc}")
        return {"addr": self_result.get("addr", "0x%x" % addr), "count": count, "text": text}
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass


_DISPATCH = {
    "mame_status": _handle_status,
    "mame_breakpoint": _handle_breakpoint,
    "mame_watchpoint": _handle_watchpoint,
    "mame_memory": _handle_memory,
    "mame_register": _handle_register,
    "mame_exec": _handle_exec,
    "mame_load": _handle_load,
    "mame_screenshot": _handle_screenshot,
    "mame_info": _handle_info,
    "mame_disassemble": _handle_disassemble,
}


@server.call_tool()
async def call_tool(name: str, arguments: dict) -> dict:
    handler = _DISPATCH.get(name)
    if handler is None:
        raise WireError("bad_args", f"unknown tool '{name}'")
    arguments = arguments or {}
    # Wire I/O is blocking; run it off the event loop so stdio stays responsive.
    # WireError propagates as the MCP tool error "<code>: <message>".
    return await asyncio.to_thread(handler, arguments)


async def main() -> None:
    async with stdio_server() as (read_stream, write_stream):
        await server.run(
            read_stream,
            write_stream,
            InitializationOptions(
                server_name=SERVER_NAME,
                server_version=SERVER_VERSION,
                capabilities=server.get_capabilities(
                    notification_options=NotificationOptions(),
                    experimental_capabilities={},
                ),
            ),
        )


if __name__ == "__main__":
    asyncio.run(main())
