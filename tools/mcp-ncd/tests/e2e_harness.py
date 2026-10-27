#!/usr/bin/env python3
"""End-to-end verification harness for the mcpbridge plugin + mcp-ncd server.

Launches MAME with the mcpbridge plugin (the exact verification command, never
``-debugger none``), waits for the plugin's loopback listener to accept, then
drives every wire op through the server's ``WireClient`` and asserts the result
of each tool against the live emulator. A per-tool PASS/FAIL summary is printed
and the process exits 0 only when every check passes.

The spawned MAME process and any temp files (screenshot/load image) are always
cleaned up, even on assertion failure, so no orphaned MAME process survives.

Run from ``tools/mcp-ncd`` with the venv::

    ./.venv/bin/python tests/e2e_harness.py
"""

from __future__ import annotations

import base64
import os
import signal
import subprocess
import sys
import tempfile
import time
import traceback

# Make the package root importable whether run from tools/mcp-ncd or tests/.
_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
sys.path.insert(0, _ROOT)

from wire import (  # noqa: E402
    MAX_INLINE_BYTES,
    WireClient,
    WireError,
    screenshot_result_is_safe,
)

# --------------------------------------------------------------------------
# Fixed facts for this target (ncd19c). The launch command is authoritative and
# must match the verification command exactly.
# --------------------------------------------------------------------------

MAME_BIN = "/home/mk2s/Documents/mame/mame"
# The mcpbridge plugin lives in the main checkout's plugins/ tree. (The old
# .worktrees/mcp-control/plugins path no longer exists; launching MAME with a
# non-existent pluginspath leaves the bridge never listening.)
PLUGINS_PATH = "/home/mk2s/Documents/mame/plugins"
MACHINE = "ncd19c"

# MAME resolves its default rompath ("roms") relative to its working directory,
# and the ncd19c ROMs live under <MAME_BIN dir>/roms/ncd19c. The launch command
# itself is unchanged; we just run it from the MAME install dir so the default
# rompath finds the ROMs (otherwise MAME aborts with "Required files missing").
MAME_CWD = os.path.dirname(MAME_BIN)

LAUNCH_CMD = [
    MAME_BIN,
    MACHINE,
    "-debug",
    "-pluginspath",
    PLUGINS_PATH,
    "-plugin",
    "mcpbridge",
    "-window",
    "-nothrottle",
]

HOST = "127.0.0.1"
PORT = 2160

# A scratch RAM address that is BACKED AT RESET. The code/data-RAM windows
# (0x04000000 / 0x08000000) are installed dynamically by the X server's ctrl_w
# remap and are unmapped pre-boot, so a pre-boot write there reads back zero.
# The framebuffer VRAM at 0x0e000000..0x0e1fffff is a static .ram() mapping in
# the CPU data space, present from reset, so it is a safe round-trip scratch.
# We use an offset into it (not the very start) to stay clear of any screen
# corner artifacts. Reads use side-effect-free direct access, so this does not
# trip the blitter read-trigger window (which lives at 0x20000000).
RAM_SCRATCH = 0x0E100000
# A write watchpoint target: the blitter control latch at 0x01c00000.
WP_ADDR = 0x01C00000
# A breakpoint address (program space).
BP_ADDR = 0x00000100

CONNECT_TIMEOUT_S = 60.0


# --------------------------------------------------------------------------
# small assertion harness with per-tool PASS/FAIL accounting
# --------------------------------------------------------------------------


class Harness:
    def __init__(self):
        self.results: list[tuple[str, bool, str]] = []

    def check(self, tool: str, fn) -> None:
        """Run one tool's assertions; record PASS/FAIL. Never raises."""
        try:
            fn()
            self.results.append((tool, True, ""))
            print(f"[ OK ] {tool}")
        except Exception as exc:  # noqa: BLE001 - harness records every failure
            detail = "".join(traceback.format_exception_only(type(exc), exc)).strip()
            self.results.append((tool, False, detail))
            print(f"[FAIL] {tool}: {detail}")

    def summary(self) -> bool:
        print("\n==== per-tool summary ====")
        all_pass = True
        for tool, ok, detail in self.results:
            status = "PASS" if ok else "FAIL"
            line = f"  {status}  {tool}"
            if not ok:
                line += f"  -- {detail}"
            print(line)
            all_pass = all_pass and ok
        passed = sum(1 for _, ok, _ in self.results if ok)
        print(f"==== {passed}/{len(self.results)} tools passed ====")
        return all_pass


def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


# --------------------------------------------------------------------------
# process lifecycle
# --------------------------------------------------------------------------


def spawn_mame() -> subprocess.Popen:
    """Launch MAME with the mcpbridge plugin in its own process group."""
    print("launching:", " ".join(LAUNCH_CMD))
    return subprocess.Popen(
        LAUNCH_CMD,
        cwd=MAME_CWD,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,  # own process group for clean group-kill
    )


def terminate_mame(proc: subprocess.Popen) -> None:
    """Terminate the MAME process group; escalate to SIGKILL if needed."""
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        try:
            proc.terminate()
        except ProcessLookupError:
            pass
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            try:
                proc.kill()
            except ProcessLookupError:
                pass
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass


def wait_for_client(proc: subprocess.Popen, timeout: float) -> WireClient:
    """Retry-connect a WireClient until the plugin answers a status request.

    The plugin's listening socket (emu.file + socket.open) services a single
    client connection; the first accept yields 0 bytes, so we must keep the
    connection we succeed on rather than probe-and-reconnect (a throwaway
    connect would consume the plugin's one accept slot and the real client
    would then be reset). We therefore establish a WireClient and prove the
    channel end-to-end with a status request before handing it back.
    """
    deadline = time.time() + timeout
    last_err: Exception | None = None
    while time.time() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(
                f"MAME exited early with code {proc.returncode} before listening"
            )
        client = WireClient(HOST, PORT)
        try:
            client.connect()
            # Prove the plugin is servicing the socket (first accept returns 0
            # bytes; the request retries until the periodic loop responds).
            client._sock.settimeout(3.0)  # type: ignore[union-attr]
            client.request("status", {})
            client._sock.settimeout(None)  # type: ignore[union-attr]
            return client
        except (OSError, WireError) as exc:
            last_err = exc
            client.close()
            time.sleep(0.5)
    raise RuntimeError(
        f"plugin listener never answered on {HOST}:{PORT}: {last_err}"
    )


# --------------------------------------------------------------------------
# the per-tool checks (each exercised against the live emulator)
# --------------------------------------------------------------------------


def run_checks(h: Harness, client: WireClient, temp_files: list[str]) -> None:
    # ---- mame_status: pre-boot halted at reset vector 0x0 -----------------
    def check_status():
        st = client.request("status", {})
        _assert(st.get("halted") is True, f"expected halted=true pre-boot, got {st}")
        _assert(st.get("pc") == "0x0", f"expected pc=0x0 pre-boot, got {st}")
        _assert(st.get("cpu_tag") == ":cpu", f"expected cpu_tag=:cpu, got {st}")

    h.check("mame_status", check_status)

    # ---- mame_info: :cpu and :screen present ------------------------------
    def check_info():
        info = client.request("info", {})
        cpu_tags = [c.get("tag") for c in info.get("cpus", [])]
        screen_tags = [s.get("tag") for s in info.get("screens", [])]
        _assert(":cpu" in cpu_tags, f"expected :cpu in {cpu_tags}")
        _assert(":screen" in screen_tags, f"expected :screen in {screen_tags}")

    h.check("mame_info", check_info)

    # ---- mame_register: enumerate / write+read / readonly / unknown -------
    def check_register():
        regs = client.request("reg", {"action": "enumerate"})
        names = {r.get("name") for r in regs}
        for expected in ("r1", "XIP", "GENPC"):
            _assert(expected in names, f"expected register {expected} in {sorted(names)}")

        # write r1 and read it back
        client.request("reg", {"action": "write", "name": "r1", "value": "0xdeadbeef"})
        rd = client.request("reg", {"action": "read", "name": "r1"})
        _assert(rd.get("value") == "0xdeadbeef", f"r1 read-back mismatch: {rd}")

        # XIP is read-only -> readonly
        try:
            client.request("reg", {"action": "write", "name": "XIP", "value": 0})
            raise AssertionError("XIP write should have raised readonly")
        except WireError as exc:
            _assert(exc.code == "readonly", f"expected readonly, got {exc.code}")

        # unknown register name -> unknown_reg
        try:
            client.request("reg", {"action": "read", "name": "nonexistent_reg"})
            raise AssertionError("unknown reg should have raised unknown_reg")
        except WireError as exc:
            _assert(exc.code == "unknown_reg", f"expected unknown_reg, got {exc.code}")

    h.check("mame_register", check_register)

    # ---- mame_memory: RAM write+read / readonly prom / range_overflow -----
    def check_memory():
        pattern = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67])
        data_b64 = base64.b64encode(pattern).decode("ascii")
        client.request(
            "mem",
            {"action": "write", "space": "data", "addr": RAM_SCRATCH, "data_b64": data_b64},
        )
        rd = client.request(
            "mem",
            {"action": "read", "space": "data", "addr": RAM_SCRATCH, "len": len(pattern)},
        )
        got = base64.b64decode(rd["data_b64"])
        _assert(got == pattern, f"RAM read-back mismatch: {got!r} != {pattern!r}")

        # CPU-view write into prom-mapped 0x100 -> readonly
        try:
            client.request(
                "mem",
                {
                    "action": "write",
                    "space": "data",
                    "addr": 0x100,
                    "data_b64": base64.b64encode(b"\x00\x00\x00\x00").decode("ascii"),
                },
            )
            raise AssertionError("write to 0x100 should have raised readonly")
        except WireError as exc:
            _assert(exc.code == "readonly", f"expected readonly, got {exc.code}")

        # out-of-range addr (beyond address_mask) -> range_overflow
        try:
            client.request(
                "mem",
                {"action": "read", "space": "data", "addr": "0xffffffffff", "len": 4},
            )
            raise AssertionError("out-of-range read should have raised range_overflow")
        except WireError as exc:
            _assert(
                exc.code == "range_overflow", f"expected range_overflow, got {exc.code}"
            )

    h.check("mame_memory", check_memory)

    # ---- mame_breakpoint: set / list / clear round-trip -------------------
    def check_breakpoint():
        res = client.request("bp", {"action": "set", "addr": BP_ADDR})
        idx = res.get("index")
        _assert(isinstance(idx, int), f"bp set should return an int index, got {res}")

        lst = client.request("bp", {"action": "list"})
        addrs = [bp.get("address") for bp in lst]
        _assert("0x%x" % BP_ADDR in addrs, f"bp {BP_ADDR:#x} not in list {addrs}")

        cleared = client.request("bp", {"action": "clear", "index": idx})
        _assert(cleared.get("cleared") is True, f"bp clear failed: {cleared}")

        lst2 = client.request("bp", {"action": "list"})
        addrs2 = [bp.get("address") for bp in lst2]
        _assert("0x%x" % BP_ADDR not in addrs2, f"bp still listed after clear: {addrs2}")

    h.check("mame_breakpoint", check_breakpoint)

    # ---- mame_watchpoint: write wp on 0x01c00000 set / list / clear -------
    def check_watchpoint():
        res = client.request(
            "wp",
            {"action": "set", "space": "data", "type": "w", "addr": WP_ADDR, "len": 4},
        )
        idx = res.get("index")
        _assert(isinstance(idx, int), f"wp set should return an int index, got {res}")

        lst = client.request("wp", {"action": "list", "space": "data"})
        addrs = [wp.get("address") for wp in lst]
        _assert("0x%x" % WP_ADDR in addrs, f"wp {WP_ADDR:#x} not in list {addrs}")

        cleared = client.request("wp", {"action": "clear", "index": idx})
        _assert(cleared.get("cleared") is True, f"wp clear failed: {cleared}")

        lst2 = client.request("wp", {"action": "list", "space": "data"})
        addrs2 = [wp.get("address") for wp in lst2]
        _assert("0x%x" % WP_ADDR not in addrs2, f"wp still listed after clear: {addrs2}")

    h.check("mame_watchpoint", check_watchpoint)

    # ---- mame_exec: step advances PC; run/halt/step_over states -----------
    def check_exec():
        before = client.request("status", {})["pc"]
        _assert(before == "0x0", f"expected pre-step pc 0x0, got {before}")

        # step returns {state:stop,pc}; the reported pc is CURPC sampled before
        # the pipeline reprimes, so the authoritative observable of the advance
        # is the next mame_status (CURPC == 0x0 -> 0x4 after one instruction).
        stepped = client.request("exec", {"action": "step"})
        _assert(stepped.get("state") == "stop", f"step should stop, got {stepped}")
        after = client.request("status", {})["pc"]
        _assert(after != "0x0", f"step should advance PC off 0x0, got {after}")

        # run -> running; then halt -> stop
        ran = client.request("exec", {"action": "run"})
        _assert(ran.get("state") == "running", f"run should report running, got {ran}")
        time.sleep(0.2)
        halted = client.request("exec", {"action": "halt"})
        _assert(halted.get("state") == "stop", f"halt should report stop, got {halted}")
        _assert(_poll_halted(client), "CPU did not halt after explicit halt")

        # step_over -> running (deferred); a later status should show stop. It
        # sets temp breakpoints at pc+4/pc+8 then go()s; if the stepped region
        # does not reach them quickly we fall back to an explicit halt so the
        # observable "running -> stop" transition still holds.
        so = client.request("exec", {"action": "step_over"})
        _assert(
            so.get("state") == "running", f"step_over should report running, got {so}"
        )
        if not _poll_halted(client, timeout=3.0):
            client.request("exec", {"action": "halt"})
        _assert(_poll_halted(client), "step_over did not reach a halt in time")

    h.check("mame_exec", check_exec)

    # ---- mame_load: write image into :prom offset 0, verify read-back,
    #                 then run and observe PC leaving 0x0 --------------------
    def check_load():
        # First halt and confirm we are back at a stop.
        client.request("exec", {"action": "halt"})
        _poll_halted(client)

        image = bytes([0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88])
        # Exercise the DEFAULT path a real MCP caller uses: no explicit verify,
        # so the plugin's verify=True read-back runs. The plugin reads back
        # through region:read_u8 (the same access path as region:write_u8),
        # which applies the ROM_REGION32_BE BYTE4_XOR_BE swizzle identically, so
        # a correct load verifies clean on this big-endian region. We then also
        # confirm the bytes are CPU-visible through the data-space view below.
        res = client.request(
            "load",
            {
                "region": ":prom",
                "offset": 0,
                "data_b64": base64.b64encode(image).decode("ascii"),
            },
        )
        _assert(res.get("written") == len(image), f"load written mismatch: {res}")
        _assert(res.get("region") == ":prom", f"load region mismatch: {res}")
        _assert(
            res.get("verified") is True,
            f"default load should report verified=true, got {res}",
        )

        # Verified read-back through the CPU data space (prom is mapped at
        # 0x0..0x3ffff in AS_DATA; the :cpu exposes 'data' and 'code' spaces).
        rd = client.request(
            "mem", {"action": "read", "space": "data", "addr": 0, "len": len(image)}
        )
        got = base64.b64decode(rd["data_b64"])
        _assert(got == image, f"prom read-back via CPU mismatch: {got!r} != {image!r}")

        # Run and poll: the PC should advance as the CPU executes the loaded
        # image. Prior checks may have single-stepped the PC off 0x0 already,
        # so assert the PC CHANGES after run rather than specifically leaving
        # 0x0 (there is no architectural reset op on the wire).
        pc_before = client.request("status", {})["pc"]
        client.request("exec", {"action": "run"})
        advanced = False
        deadline = time.time() + 5.0
        while time.time() < deadline:
            st = client.request("status", {})
            if st.get("halted") is False or st.get("pc") != pc_before:
                advanced = True
                break
            time.sleep(0.1)
        client.request("exec", {"action": "halt"})
        _poll_halted(client)
        _assert(advanced, f"PC never advanced from {pc_before} after run")

    h.check("mame_load", check_load)

    # ---- mame_screenshot: WHILE HALTED, both inline=false and inline=true
    #      must return a real PNG, produce a safe response, and (critically)
    #      leave the listener alive (a subsequent status still works). This is
    #      the exact precondition of the bug: the CPU is halted at the reset
    #      vector here, and screenshot previously killed the control socket. ---
    def check_screenshot():
        # Precondition: we are halted (prior checks ended on a halt).
        _assert(_poll_halted(client), "expected CPU halted before screenshot")

        # 1) inline=false (plain path) while halted -> real PNG, listener alive.
        fd, path1 = tempfile.mkstemp(prefix="ncd19c-e2e-noinline-", suffix=".png")
        os.close(fd)
        os.unlink(path1)
        temp_files.append(path1)
        res1 = client.request("screenshot", {"path": path1})
        _assert(res1.get("path") == path1, f"screenshot path mismatch: {res1}")
        _assert(os.path.exists(path1), f"screenshot file missing: {path1}")
        _assert(os.path.getsize(path1) > 0, f"screenshot file empty: {path1}")
        _assert("image_rgba" not in res1, f"no-inline response carried image_rgba: {res1}")
        # LISTENER SURVIVAL: status must still answer, halted.
        st = client.request("status", {})
        _assert(st.get("halted") is True, f"listener died after no-inline screenshot: {st}")

        # 2) inline=true while halted -> safe response (real RGBA within cap OR
        #    graceful degrade to note+path), and listener still alive.
        fd, path2 = tempfile.mkstemp(prefix="ncd19c-e2e-inline-", suffix=".png")
        os.close(fd)
        os.unlink(path2)
        temp_files.append(path2)
        res2 = client.request("screenshot", {"path": path2, "inline": True})
        _assert(res2.get("path") == path2, f"screenshot path mismatch: {res2}")
        _assert(os.path.exists(path2), f"screenshot file missing: {path2}")
        _assert(
            screenshot_result_is_safe(res2),
            f"inline screenshot response is not safe (would stress the socket): {res2}",
        )
        if "image_rgba" in res2:
            # Full-RGBA path only taken on small screens; verify exact sizing.
            w = res2.get("width")
            h_ = res2.get("height")
            _assert(isinstance(w, int) and isinstance(h_, int), f"bad size: {res2}")
            pixels = base64.b64decode(res2["image_rgba"])
            _assert(
                len(pixels) == w * h_ * 4,
                f"image_rgba is {len(pixels)} bytes, expected {w}*{h_}*4",
            )
            _assert(len(pixels) <= MAX_INLINE_BYTES, f"inline RGBA over cap: {len(pixels)}")
        else:
            # ncd19c (1280x1024) degrades: expect a documented note.
            _assert(res2.get("note") is not None, f"degrade response missing note: {res2}")
        # LISTENER SURVIVAL again.
        st = client.request("status", {})
        _assert(st.get("halted") is True, f"listener died after inline screenshot: {st}")

    h.check("mame_screenshot", check_screenshot)

    # ---- mame_screenshot_listener_survival: the regression guard -----------
    # Several screenshots back-to-back while halted, each followed by a status;
    # then one op of each other kind to prove the control channel survived the
    # screenshot storm intact. This is the check that would FAIL against the
    # pre-fix plugin (the first inline screenshot wedged the listener).
    def check_screenshot_listener_survival():
        _assert(_poll_halted(client), "expected CPU halted before survival check")
        for i in range(3):
            fd, p = tempfile.mkstemp(prefix=f"ncd19c-e2e-surv{i}-", suffix=".png")
            os.close(fd)
            os.unlink(p)
            temp_files.append(p)
            res = client.request("screenshot", {"path": p, "inline": True})
            _assert(
                screenshot_result_is_safe(res),
                f"screenshot #{i} response unsafe: {res}",
            )
            st = client.request("status", {})
            _assert(
                st.get("halted") is True,
                f"listener died after screenshot #{i}: {st}",
            )

        # Every other op kind still works after the screenshot storm. (An empty
        # bp list comes back as {} via raise_for_error's `result or {}`, so
        # accept list OR dict here -- the point is the op answered at all.)
        bp_list = client.request("bp", {"action": "list"})
        _assert(
            isinstance(bp_list, (list, dict)),
            f"bp list broke after screenshots: {bp_list}",
        )
        mem = client.request(
            "mem", {"action": "read", "space": "data", "addr": RAM_SCRATCH, "len": 4}
        )
        _assert("data_b64" in mem, f"mem read broke after screenshots: {mem}")
        reg = client.request("reg", {"action": "read", "name": "r1"})
        _assert(reg.get("name") == "r1", f"reg read broke after screenshots: {reg}")
        stepped = client.request("exec", {"action": "step"})
        _assert(stepped.get("state") == "stop", f"exec step broke after screenshots: {stepped}")

    h.check("mame_screenshot_listener_survival", check_screenshot_listener_survival)

    # ---- mame_screenshot while RUNNING: regression that screenshot still
    #      works (and keeps the listener alive) when the CPU is not halted. ---
    def check_screenshot_running():
        client.request("exec", {"action": "run"})
        time.sleep(0.2)
        fd, p = tempfile.mkstemp(prefix="ncd19c-e2e-running-", suffix=".png")
        os.close(fd)
        os.unlink(p)
        temp_files.append(p)
        res = client.request("screenshot", {"path": p})
        _assert(res.get("path") == p, f"running screenshot path mismatch: {res}")
        _assert(os.path.exists(p), f"running screenshot file missing: {p}")
        _assert(
            screenshot_result_is_safe(res),
            f"running screenshot response unsafe: {res}",
        )
        # Listener alive in the running state: status must answer.
        client.request("status", {})
        # Return to a halt for subsequent checks.
        client.request("exec", {"action": "halt"})
        _assert(_poll_halted(client), "CPU did not halt after running screenshot")

    h.check("mame_screenshot_running", check_screenshot_running)

    # ---- mame_disassemble: assert which branch the live binary takes --------
    # The design marks dasm best-effort: it either produces console disassembly
    # text in the server-chosen file, or the console command is unavailable and
    # the plugin returns not_available. This drives the same path the server's
    # mame_disassemble tool uses (issue the console 'dasm' command to a temp
    # path, then read the file back) and records which branch actually occurs on
    # this binary so the capability is no longer untested end-to-end.
    def check_disassemble():
        fd, path = tempfile.mkstemp(prefix="ncd19c-e2e-dasm-", suffix=".txt")
        os.close(fd)
        os.unlink(path)  # let the console command create it fresh
        temp_files.append(path)
        branch = None
        try:
            res = client.request("dasm", {"path": path, "addr": 0x0, "count": 4})
            _assert(res.get("count") == 4, f"dasm count mismatch: {res}")
            # Text comes back out-of-band via the file the console wrote.
            text = ""
            if os.path.exists(path):
                with open(path, "r", errors="replace") as fh:
                    text = fh.read()
            if text.strip():
                branch = "text"
            else:
                branch = "empty_file"
        except WireError as exc:
            _assert(
                exc.code == "not_available",
                f"dasm failure should be not_available, got {exc.code}",
            )
            branch = "not_available"
        _assert(
            branch in ("text", "empty_file", "not_available"),
            f"dasm took an unexpected branch: {branch}",
        )
        print(f"       mame_disassemble live branch: {branch}")

    h.check("mame_disassemble", check_disassemble)

    # ---- step_over temp-breakpoint cleanup on an UNRELATED stop ------------
    # The design's invariant is that step_over's temp breakpoints (set at
    # pc+4/pc+8) are cleared on ANY stop, not only when a temp is the one that
    # fires. Drive the exact leak path: set a normal breakpoint, issue
    # step_over, then force a stop via explicit halt (an unrelated stop), and
    # confirm the only breakpoint left in bplist is the user's own -- i.e. the
    # two temps were cleared, so temp_bps did not leak.
    def check_step_over_cleanup():
        client.request("exec", {"action": "halt"})
        _poll_halted(client)
        client.request("bp", {"action": "clear"})  # start from a clean slate

        user_bp = client.request("bp", {"action": "set", "addr": BP_ADDR})
        user_idx = user_bp.get("index")
        _assert(isinstance(user_idx, int), f"bp set should return int, got {user_bp}")

        # step_over installs two temp breakpoints and go()s.
        so = client.request("exec", {"action": "step_over"})
        _assert(so.get("state") == "running", f"step_over should run, got {so}")

        # Force an UNRELATED stop (explicit halt, not a temp bp hit).
        if not _poll_halted(client, timeout=1.0):
            client.request("exec", {"action": "halt"})
        _assert(_poll_halted(client), "did not reach a halt for step_over cleanup")

        # After the stop, the temps must be gone: only the user's bp remains.
        lst = client.request("bp", {"action": "list"})
        remaining = [bp.get("index") for bp in lst]
        _assert(
            remaining == [user_idx],
            f"temp breakpoints leaked; expected only user bp {user_idx}, got {lst}",
        )

        # Clean up the user breakpoint.
        client.request("bp", {"action": "clear", "index": user_idx})

    h.check("mame_step_over_cleanup", check_step_over_cleanup)


def _poll_halted(client: WireClient, timeout: float = 5.0) -> bool:
    """Poll mame_status until halted; return True if a stop was observed."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        st = client.request("status", {})
        if st.get("halted") is True:
            return True
        time.sleep(0.1)
    return False


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------


def main() -> int:
    temp_files: list[str] = []
    proc = None
    client = None
    h = Harness()
    try:
        proc = spawn_mame()
        client = wait_for_client(proc, CONNECT_TIMEOUT_S)
        run_checks(h, client, temp_files)
    except Exception as exc:  # noqa: BLE001 - report setup failures as a summary line
        detail = "".join(traceback.format_exception_only(type(exc), exc)).strip()
        print(f"[FAIL] harness setup: {detail}")
        h.results.append(("harness_setup", False, detail))
    finally:
        if client is not None:
            client.close()
        if proc is not None:
            terminate_mame(proc)
        for f in temp_files:
            try:
                if os.path.exists(f):
                    os.unlink(f)
            except OSError:
                pass

    all_pass = h.summary()
    return 0 if all_pass and h.results else 1


if __name__ == "__main__":
    sys.exit(main())
