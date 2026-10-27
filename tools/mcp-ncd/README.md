# mcp-ncd

An MCP (Model Context Protocol) stdio server that drives a running MAME
`ncd19c` session. It is a thin, stateless proxy in front of the `mcpbridge`
MAME Lua plugin: every plugin capability is exposed as a distinct MCP tool, and
each tool call is translated into one newline-delimited JSON request over a
loopback TCP socket to the plugin's listener.

No MAME C++ core changes and no recompile — the prebuilt binary is used as-is
and everything runs through the Lua plugin.

## Launch MAME (required, exact command)

The server only works against a MAME instance started with the `mcpbridge`
plugin and the debugger enabled:

```
/home/mk2s/Documents/mame/mame ncd19c -debug \
  -pluginspath /home/mk2s/Documents/mame/.worktrees/mcp-control/plugins \
  -plugin mcpbridge -window -nothrottle
```

`-debug` is mandatory. Without it `manager.machine.debugger` is `nil` and the
bridge disables itself. **Never pass `-debugger none`** — that path un-halts the
CPU. With `-debug`, the CPU boots **stopped at the reset vector** and the
plugin services its socket on every periodic tick while halted, so you can
connect, set breakpoints, patch memory/registers, load a ROM image, and only
then issue `run`. Pre-boot PC is `0x0` and that is the correct result.

## Setup and run

```
cd /home/mk2s/Documents/mame/.worktrees/mcp-control/tools/mcp-ncd
python3 -m venv .venv
./.venv/bin/python -m pip install -r requirements.txt pytest
```

Run the stdio server (either form works):

```
./.venv/bin/python server.py
# or, as a module:
./.venv/bin/python -m mcp_ncd.server
```

Run the unit tests:

```
./.venv/bin/python -m pytest tests/ -q
```

### MCP client configuration

Register the server as an MCP stdio server in your client. For example:

```json
{
  "mcpServers": {
    "mcp-ncd": {
      "command": "/home/mk2s/Documents/mame/.worktrees/mcp-control/tools/mcp-ncd/.venv/bin/python",
      "args": ["/home/mk2s/Documents/mame/.worktrees/mcp-control/tools/mcp-ncd/server.py"],
      "env": { "MAME_MCP_PORT": "2160" }
    }
  }
}
```

## Configuration

| Environment variable | Default      | Purpose                                   |
| -------------------- | ------------ | ----------------------------------------- |
| `MAME_MCP_HOST`      | `127.0.0.1`  | TCP host of the plugin listener           |
| `MAME_MCP_PORT`      | `2160`       | TCP port (gdbstub uses `2159`)            |

The port must match the `MCP_PORT` constant in
`plugins/mcpbridge/init.lua`. On connect failure the server raises an MCP error
with code `not_available` and a message asking whether MAME is running with
`-plugin mcpbridge`.

## Tools

| Tool               | Summary                                                                 |
| ------------------ | ----------------------------------------------------------------------- |
| `mame_status`      | CPU halt state + PC: `{halted, pc, cpu_tag}`. Pre-boot `pc` is `0x0`.   |
| `mame_breakpoint`  | `set` / `clear` / `list` execution breakpoints.                         |
| `mame_watchpoint`  | `set` / `clear` / `list` watchpoints (space `program`/`data`, type `r`/`w`/`rw`). |
| `mame_memory`      | `read` / `write` CPU-view memory (direct, side-effect-free).            |
| `mame_register`    | `read` / `write` / `enumerate` CPU registers.                           |
| `mame_exec`        | `step` / `step_over` / `run` / `halt`.                                  |
| `mame_load`        | Load a host file into a region (default `:prom`) with verify.           |
| `mame_screenshot`  | Capture a PNG to a path (+ optional inline RGBA).                       |
| `mame_info`        | Enumerate CPUs, screens, and address spaces.                            |
| `mame_disassemble` | Best-effort disassembly via the console `dasm` command.                 |

### Notes on specific tools

- **`mame_memory` write**: the decoded length of `data_b64` is authoritative for
  the write length. CPU-view writes into `0x0-0x3ffff` are prom-mapped and
  blocked with `readonly`; use `mame_load` to change ROM.
- **`mame_register` write**: read-only registers (e.g. `XIP`, `NIP`) return
  `readonly`; unknown names return `unknown_reg`. Writable registers (`r0..r31`,
  `SB`, `VBR`, `PSR`, `SXIP`, `SNIP`, `SFIP`) are settable while halted.
- **`mame_exec` run / step_over**: these return `{state:'running'}` immediately
  (the CPU has not stopped yet). Poll `mame_status` to observe the subsequent
  halt. `step` returns synchronously with `{state:'stop', pc}`.
- **`mame_load`**: the server reads the host file (so it need not be reachable
  from MAME's CWD); a missing/unreadable file returns `io_error` with the OS
  message.
- **`mame_screenshot`**: if `path` is omitted the server synthesizes an absolute
  temp path; the returned `path` is always a real file (`scr:snapshot` captures
  the current frame whether the CPU is running or halted). `inline=true` adds
  `image_rgba` (base64 raw RGBA) plus `width`/`height` **only when the raw RGBA
  fits the plugin's 256 KiB inline cap** (`MAX_INLINE_BYTES`). The NDJSON
  control channel is for small control messages, not bulk image transport, so a
  larger capture (e.g. ncd19c's 1280×1024 = 5.2 MB) degrades gracefully: the
  response carries `inline:false`, `width`/`height`, and a `note` instead of
  `image_rgba`, and the caller reads the pixels from the on-disk PNG at `path`.
  A screenshot never corrupts or takes down the control socket, running or
  halted.
- **`mame_disassemble`**: indirect — the server passes a temp file, the plugin
  runs the console `dasm` command into it, and the server reads it back. Returns
  `not_available` if the console command or read-back fails.

## Wire protocol

Transport: TCP on `127.0.0.1:PORT`. The **plugin** is the listener; this server
is the client.

**Framing.** Each request and each response is one JSON object terminated by a
single `\n`. One request yields exactly one response, correlated by an `id`
field that this server assigns (incrementing) and the plugin echoes back.

Request:

```json
{"id": 7, "op": "mem", "args": {"action": "read", "addr": "0x0e000000", "len": 16, "space": "data"}}
```

Success response:

```json
{"id": 7, "ok": true, "result": {"data_b64": "...", "addr": "0x0e000000", "len": 16}}
```

Error response:

```json
{"id": 7, "ok": false, "error": {"code": "range_overflow", "message": "addr 0x.. exceeds address_mask 0x.."}}
```

**Value and binary encoding.**

- Integers that fit in `2^53` may travel as JSON numbers; addresses and register
  values are always emitted by the plugin as `"0x..."` hex strings. On input the
  server accepts an int or a `0x`/decimal string, and it re-emits any integer
  above `2^53` as a `0x`-string so nothing is lost to JSON float precision.
- Binary blobs (memory, region, screenshot RGBA) travel base64-encoded in
  `*_b64` fields.

**Response vs notification discrimination.** A response object always has an
`id`. The plugin may also emit an unsolicited notification on the running→stop
edge: an object with an `event` field and **no** `id`, e.g.

```json
{"event": "stopped", "pc": "0x...", "reason": "breakpoint"}
```

The server surfaces the latest such notification (as `last_stopped`), but polling
`mame_status` is the normative, always-correct way to observe a halt.

**Error-code enum** (shared by both sides): `range_overflow`, `readonly`,
`unknown_reg`, `bad_args`, `not_available`, `io_error`, `unknown_op`,
`internal`. The server maps a `{ok:false}` response to an MCP tool error whose
message is `"<code>: <message>"`.
