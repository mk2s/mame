-- license:BSD-3-Clause
-- copyright-holders: mcp-ncd
--
-- mcpbridge: a MAME Lua plugin that exposes a newline-delimited JSON control
-- socket so an external (Python/MCP) client can drive a running ncd19c session:
-- status, breakpoints, watchpoints, memory, registers, step/run/halt, ROM load,
-- screenshots, machine info, and best-effort disassembly.
--
-- Modeled on plugins/gdbstub/init.lua. Zero third-party Lua deps: the JSON
-- encoder/decoder and base64 codec are hand-written and restricted to the wire
-- surface (object, array, string, int, bool, null; no floats on the wire).
--
-- Requires MAME launched with -debug (otherwise manager.machine.debugger is nil
-- and the bridge disables itself). CPU tag on ncd19c is ':cpu' (not ':maincpu')
-- and the boot ROM region is ':prom'.

local exports = {
	name = "mcpbridge",
	version = "0.0.1",
	description = "MCP bridge control socket plugin",
	license = "BSD-3-Clause",
	author = { name = "mcp-ncd" } }

local mcpbridge = exports

-- Fixed default listening port (distinct from gdbstub's 2159). Documented in
-- the Python server README; override by editing this one constant.
local MCP_PORT = 2160

-- The prom region is mapped at CPU addresses 0x0..0x3ffff; CPU-view writes that
-- intersect this range are policy-blocked (reads are allowed).
local PROM_LO = 0x0
local PROM_HI = 0x3ffff

-- Maximum raw RGBA payload (bytes) the plugin will inline on the NDJSON control
-- channel. The channel is for small control messages, not bulk image transport;
-- keeping the inline payload inside a single kernel send buffer is the
-- structural guarantee that one screenshot op cannot wedge the listener. A
-- caller that wants the real pixels reads the PNG file the plugin always writes.
-- On ncd19c (1280*1024*4 = 5.2 MB) inline always degrades to a documented note.
local MAX_INLINE_BYTES = 262144  -- 256 KiB of raw RGBA

local reset_subscription, stop_subscription

--------------------------------------------------------------------------------
-- base64 codec (table-based, operates on raw Lua byte strings)
--------------------------------------------------------------------------------

local B64_ENC = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"
local B64_DEC = {}
for i = 1, #B64_ENC do
	B64_DEC[B64_ENC:sub(i, i)] = i - 1
end

local function base64_encode(data)
	local out = {}
	local n = #data
	local i = 1
	while i <= n do
		local b1 = data:byte(i)
		local b2 = data:byte(i + 1)
		local b3 = data:byte(i + 2)
		local n1 = b1 >> 2
		local n2 = ((b1 & 0x3) << 4) | ((b2 or 0) >> 4)
		local n3 = ((b2 or 0) & 0xf) << 2 | ((b3 or 0) >> 6)
		local n4 = (b3 or 0) & 0x3f
		local c1 = B64_ENC:sub(n1 + 1, n1 + 1)
		local c2 = B64_ENC:sub(n2 + 1, n2 + 1)
		local c3 = b2 and B64_ENC:sub(n3 + 1, n3 + 1) or "="
		local c4 = b3 and B64_ENC:sub(n4 + 1, n4 + 1) or "="
		out[#out + 1] = c1 .. c2 .. c3 .. c4
		i = i + 3
	end
	return table.concat(out)
end

local function base64_decode(str)
	-- strip any whitespace
	str = str:gsub("%s", "")
	local out = {}
	local n = #str
	local i = 1
	while i <= n do
		local c1 = str:sub(i, i)
		local c2 = str:sub(i + 1, i + 1)
		local c3 = str:sub(i + 2, i + 2)
		local c4 = str:sub(i + 3, i + 3)
		local v1 = B64_DEC[c1] or 0
		local v2 = B64_DEC[c2] or 0
		local v3 = B64_DEC[c3]
		local v4 = B64_DEC[c4]
		local b1 = (v1 << 2) | (v2 >> 4)
		out[#out + 1] = string.char(b1 & 0xff)
		if c3 ~= "=" and v3 then
			local b2 = ((v2 & 0xf) << 4) | (v3 >> 2)
			out[#out + 1] = string.char(b2 & 0xff)
		end
		if c4 ~= "=" and v4 then
			local b3 = ((v3 & 0x3) << 6) | v4
			out[#out + 1] = string.char(b3 & 0xff)
		end
		i = i + 4
	end
	return table.concat(out)
end

--------------------------------------------------------------------------------
-- JSON encoder/decoder (wire surface only: object, array, string, int, bool,
-- null; no floats on the wire)
--------------------------------------------------------------------------------

-- Marker table used to force JSON array encoding for empty/sequence tables.
local JSON_ARRAY = {}

local function is_array(t)
	if t[JSON_ARRAY] then
		return true
	end
	local n = 0
	for k in pairs(t) do
		if type(k) ~= "number" then
			return false
		end
		n = n + 1
	end
	return n == #t
end

local json_encode_value

local function json_encode_string(s)
	local out = { '"' }
	for i = 1, #s do
		local b = s:byte(i)
		local c = s:sub(i, i)
		if c == '"' then
			out[#out + 1] = '\\"'
		elseif c == '\\' then
			out[#out + 1] = '\\\\'
		elseif b == 8 then
			out[#out + 1] = '\\b'
		elseif b == 9 then
			out[#out + 1] = '\\t'
		elseif b == 10 then
			out[#out + 1] = '\\n'
		elseif b == 12 then
			out[#out + 1] = '\\f'
		elseif b == 13 then
			out[#out + 1] = '\\r'
		elseif b < 0x20 then
			out[#out + 1] = string.format('\\u%04x', b)
		else
			out[#out + 1] = c
		end
	end
	out[#out + 1] = '"'
	return table.concat(out)
end

json_encode_value = function(v)
	local t = type(v)
	if v == nil then
		return "null"
	elseif t == "boolean" then
		return v and "true" or "false"
	elseif t == "number" then
		-- integers only on the wire; emit as integer
		return string.format("%d", math.floor(v))
	elseif t == "string" then
		return json_encode_string(v)
	elseif t == "table" then
		if is_array(v) then
			local parts = {}
			for i = 1, #v do
				parts[i] = json_encode_value(v[i])
			end
			return "[" .. table.concat(parts, ",") .. "]"
		else
			local parts = {}
			for k, val in pairs(v) do
				if k ~= JSON_ARRAY then
					parts[#parts + 1] = json_encode_string(tostring(k)) .. ":" .. json_encode_value(val)
				end
			end
			return "{" .. table.concat(parts, ",") .. "}"
		end
	end
	error("cannot encode value of type " .. t)
end

-- Decoder. Returns value, nextpos. Raises on malformed input.
local json_decode_value

local function json_skip_ws(s, i)
	local _, e = s:find("^[ \t\r\n]*", i)
	return (e or i - 1) + 1
end

local function json_decode_string(s, i)
	-- s:sub(i,i) == '"'
	i = i + 1
	local out = {}
	while true do
		local c = s:sub(i, i)
		if c == "" then
			error("unterminated string")
		elseif c == '"' then
			return table.concat(out), i + 1
		elseif c == '\\' then
			local n = s:sub(i + 1, i + 1)
			if n == '"' then out[#out + 1] = '"'
			elseif n == '\\' then out[#out + 1] = '\\'
			elseif n == '/' then out[#out + 1] = '/'
			elseif n == 'b' then out[#out + 1] = '\b'
			elseif n == 'f' then out[#out + 1] = '\f'
			elseif n == 'n' then out[#out + 1] = '\n'
			elseif n == 'r' then out[#out + 1] = '\r'
			elseif n == 't' then out[#out + 1] = '\t'
			elseif n == 'u' then
				local hex = s:sub(i + 2, i + 5)
				local cp = tonumber(hex, 16)
				if not cp then error("bad \\u escape") end
				-- encode as UTF-8 (BMP only; wire never needs more)
				if cp < 0x80 then
					out[#out + 1] = string.char(cp)
				elseif cp < 0x800 then
					out[#out + 1] = string.char(0xc0 | (cp >> 6), 0x80 | (cp & 0x3f))
				else
					out[#out + 1] = string.char(0xe0 | (cp >> 12), 0x80 | ((cp >> 6) & 0x3f), 0x80 | (cp & 0x3f))
				end
				i = i + 4
			else
				error("bad escape \\" .. n)
			end
			i = i + 2
		else
			out[#out + 1] = c
			i = i + 1
		end
	end
end

local function json_decode_number(s, i)
	local j = i
	local pat = s:match("^%-?%d+%.?%d*[eE]?[%+%-]?%d*", i)
	if not pat then
		error("bad number")
	end
	j = i + #pat
	local num = tonumber(pat)
	if not num then
		error("bad number")
	end
	return num, j
end

json_decode_value = function(s, i)
	i = json_skip_ws(s, i)
	local c = s:sub(i, i)
	if c == "{" then
		local obj = {}
		i = json_skip_ws(s, i + 1)
		if s:sub(i, i) == "}" then
			return obj, i + 1
		end
		while true do
			i = json_skip_ws(s, i)
			if s:sub(i, i) ~= '"' then error("expected string key") end
			local key
			key, i = json_decode_string(s, i)
			i = json_skip_ws(s, i)
			if s:sub(i, i) ~= ":" then error("expected ':'") end
			local val
			val, i = json_decode_value(s, i + 1)
			obj[key] = val
			i = json_skip_ws(s, i)
			local sep = s:sub(i, i)
			if sep == "," then
				i = i + 1
			elseif sep == "}" then
				return obj, i + 1
			else
				error("expected ',' or '}'")
			end
		end
	elseif c == "[" then
		local arr = { [JSON_ARRAY] = true }
		i = json_skip_ws(s, i + 1)
		if s:sub(i, i) == "]" then
			return arr, i + 1
		end
		while true do
			local val
			val, i = json_decode_value(s, i)
			arr[#arr + 1] = val
			i = json_skip_ws(s, i)
			local sep = s:sub(i, i)
			if sep == "," then
				i = i + 1
			elseif sep == "]" then
				return arr, i + 1
			else
				error("expected ',' or ']'")
			end
		end
	elseif c == '"' then
		return json_decode_string(s, i)
	elseif c == "t" then
		if s:sub(i, i + 3) == "true" then return true, i + 4 end
		error("bad literal")
	elseif c == "f" then
		if s:sub(i, i + 4) == "false" then return false, i + 5 end
		error("bad literal")
	elseif c == "n" then
		if s:sub(i, i + 3) == "null" then return nil, i + 4 end
		error("bad literal")
	elseif c:match("[%-%d]") then
		return json_decode_number(s, i)
	end
	error("unexpected character '" .. c .. "'")
end

local function json_encode(v)
	return json_encode_value(v)
end

local function json_decode(s)
	local v = json_decode_value(s, 1)
	return v
end

--------------------------------------------------------------------------------
-- helpers
--------------------------------------------------------------------------------

-- Error used to carry a wire error code out of a handler via pcall.
local function wire_error(code, message)
	error({ __wire = true, code = code, message = message }, 0)
end

local function hex(v)
	return string.format("0x%x", v & 0xffffffffffffffff)
end

-- Coerce a wire integer field: accept a Lua number or a '0x...' / decimal string.
local function to_int(v, fieldname)
	if type(v) == "number" then
		return math.floor(v)
	elseif type(v) == "string" then
		local n
		if v:match("^0[xX][0-9a-fA-F]+$") then
			n = tonumber(v:sub(3), 16)
		elseif v:match("^%-?%d+$") then
			n = tonumber(v)
		end
		if not n then
			wire_error("bad_args", "field '" .. (fieldname or "?") .. "' is not an integer or 0x-string")
		end
		return n
	end
	wire_error("bad_args", "field '" .. (fieldname or "?") .. "' is required (integer or 0x-string)")
end

--------------------------------------------------------------------------------

function mcpbridge.startplugin()
	local debugger
	local cpu
	local cpudebug
	local prom
	local spaces
	local rxbuf = ""        -- MUST persist across ticks
	local temp_bps = {}     -- set of temporary breakpoint indices (step_over)
	local running = false   -- true once we have observed execution_state == 'run'
	local ops

	reset_subscription = emu.add_machine_reset_notifier(function ()
		debugger = manager.machine.debugger
		if not debugger then
			print("mcpbridge: debugger not enabled (-debug required)")
			return
		end
		cpu = manager.machine.devices[":cpu"]
		if not cpu then
			print("mcpbridge: cpu device ':cpu' not found")
			return
		end
		cpudebug = cpu.debug
		spaces = cpu.spaces
		prom = manager.machine.memory.regions[":prom"]
		rxbuf = ""
		temp_bps = {}
		running = false
	end)

	stop_subscription = emu.add_machine_stop_notifier(function ()
		cpu = nil
		cpudebug = nil
		debugger = nil
		prom = nil
		spaces = nil
	end)

	-- Resolve the program/data space for an op; default 'data'.
	local function resolve_space(args)
		local name = args.space or "data"
		if name ~= "program" and name ~= "data" then
			wire_error("bad_args", "space must be 'program' or 'data'")
		end
		local sp = spaces[name]
		if not sp then
			wire_error("not_available", "space '" .. name .. "' not present on :cpu")
		end
		return sp, name
	end

	-- Resolve the first screen device.
	local function resolve_screen()
		local screens = manager.machine.screens
		local scr = screens[":screen"]
		if scr then
			return scr
		end
		for _, s in pairs(screens) do
			return s
		end
		return nil
	end

	----------------------------------------------------------------------------
	-- op handlers
	----------------------------------------------------------------------------

	ops = {}

	ops["status"] = function(_args)
		if not debugger then
			wire_error("not_available", "debugger not enabled")
		end
		return {
			halted = (debugger.execution_state == "stop"),
			pc = hex(cpu.state["CURPC"].value),
			cpu_tag = ":cpu",
		}
	end

	ops["bp"] = function(args)
		local action = args.action
		if action == "set" then
			if args.addr == nil then
				wire_error("bad_args", "bp set requires 'addr'")
			end
			local addr = to_int(args.addr, "addr")
			local idx
			if args.cond ~= nil and args.act ~= nil then
				idx = cpudebug:bpset(addr, tostring(args.cond), tostring(args.act))
			elseif args.cond ~= nil then
				idx = cpudebug:bpset(addr, tostring(args.cond))
			else
				idx = cpudebug:bpset(addr)
			end
			return { index = idx }
		elseif action == "clear" then
			if args.index ~= nil then
				local cleared = cpudebug:bpclear(to_int(args.index, "index"))
				return { cleared = cleared and true or false }
			else
				cpudebug:bpclear()
				return { cleared = true }
			end
		elseif action == "list" then
			local out = { [JSON_ARRAY] = true }
			for _, bp in pairs(cpudebug:bplist()) do
				out[#out + 1] = {
					index = bp.index,
					address = hex(bp.address),
					enabled = bp.enabled,
					condition = bp.condition,
					action = bp.action,
				}
			end
			return out
		end
		wire_error("bad_args", "bp action must be set/clear/list")
	end

	ops["wp"] = function(args)
		local action = args.action
		if action == "set" then
			local sp = resolve_space(args)
			local wtype = args.type or "w"
			if wtype ~= "r" and wtype ~= "w" and wtype ~= "rw" and wtype ~= "wr" then
				wire_error("bad_args", "wp type must be r/w/rw")
			end
			if args.addr == nil or args.len == nil then
				wire_error("bad_args", "wp set requires 'addr' and 'len'")
			end
			local addr = to_int(args.addr, "addr")
			local len = to_int(args.len, "len")
			local idx
			if args.cond ~= nil and args.act ~= nil then
				idx = cpudebug:wpset(sp, wtype, addr, len, tostring(args.cond), tostring(args.act))
			elseif args.cond ~= nil then
				idx = cpudebug:wpset(sp, wtype, addr, len, tostring(args.cond))
			else
				idx = cpudebug:wpset(sp, wtype, addr, len)
			end
			return { index = idx }
		elseif action == "clear" then
			if args.index ~= nil then
				local cleared = cpudebug:wpclear(to_int(args.index, "index"))
				return { cleared = cleared and true or false }
			else
				cpudebug:wpclear()
				return { cleared = true }
			end
		elseif action == "list" then
			local sp = resolve_space(args)
			local out = { [JSON_ARRAY] = true }
			for _, wp in pairs(cpudebug:wplist(sp)) do
				out[#out + 1] = {
					index = wp.index,
					type = wp.type,
					address = hex(wp.address),
					length = wp.length,
					enabled = wp.enabled,
					condition = wp.condition,
					action = wp.action,
				}
			end
			return out
		end
		wire_error("bad_args", "wp action must be set/clear/list")
	end

	ops["mem"] = function(args)
		local sp, spname = resolve_space(args)
		local action = args.action
		local mask = sp.address_mask
		if action == "read" then
			if args.addr == nil or args.len == nil then
				wire_error("bad_args", "mem read requires 'addr' and 'len'")
			end
			local addr = to_int(args.addr, "addr")
			local len = to_int(args.len, "len")
			if len < 0 then
				wire_error("bad_args", "len must be non-negative")
			end
			if len > 0 and (addr + len - 1) > mask then
				wire_error("range_overflow", string.format("addr %s len %d exceeds address_mask %s", hex(addr), len, hex(mask)))
			end
			local bytes = {}
			for i = 0, len - 1 do
				bytes[#bytes + 1] = string.char(sp:read_direct_u8(addr + i) & 0xff)
			end
			local raw = table.concat(bytes)
			return { data_b64 = base64_encode(raw), addr = hex(addr), len = len }
		elseif action == "write" then
			if args.addr == nil or args.data_b64 == nil then
				wire_error("bad_args", "mem write requires 'addr' and 'data_b64'")
			end
			local addr = to_int(args.addr, "addr")
			local raw = base64_decode(tostring(args.data_b64))
			local len = #raw
			if len > 0 and (addr + len - 1) > mask then
				wire_error("range_overflow", string.format("addr %s len %d exceeds address_mask %s", hex(addr), len, hex(mask)))
			end
			-- policy: block CPU-view writes intersecting prom-mapped 0x0..0x3ffff
			if len > 0 and addr <= PROM_HI and (addr + len - 1) >= PROM_LO then
				wire_error("readonly", "0x0-0x3ffff is prom-mapped; use mame_load to change ROM")
			end
			for i = 0, len - 1 do
				sp:write_direct_u8(addr + i, raw:byte(i + 1))
			end
			-- NIT: 'written' counts submitted bytes; MMIO addresses may not take effect.
			return { written = len }
		end
		wire_error("bad_args", "mem action must be read/write")
	end

	ops["reg"] = function(args)
		local action = args.action
		if action == "enumerate" then
			local out = { [JSON_ARRAY] = true }
			for _, entry in pairs(cpu.state) do
				out[#out + 1] = {
					name = entry.symbol,
					writeable = entry.writeable,
					value = hex(entry.value),
					size = entry.datasize,
				}
			end
			return out
		elseif action == "read" then
			if args.name == nil then
				wire_error("bad_args", "reg read requires 'name'")
			end
			local entry = cpu.state[tostring(args.name)]
			if not entry then
				wire_error("unknown_reg", "unknown register '" .. tostring(args.name) .. "'")
			end
			return { name = tostring(args.name), value = hex(entry.value), writeable = entry.writeable }
		elseif action == "write" then
			if args.name == nil then
				wire_error("bad_args", "reg write requires 'name'")
			end
			if args.value == nil then
				wire_error("bad_args", "reg write requires 'value'")
			end
			local entry = cpu.state[tostring(args.name)]
			if not entry then
				wire_error("unknown_reg", "unknown register '" .. tostring(args.name) .. "'")
			end
			if not entry.writeable then
				wire_error("readonly", "register '" .. tostring(args.name) .. "' is read-only")
			end
			local n = to_int(args.value, "value")
			-- the .value setter does value.as<u64>(); pass a Lua number, not a string.
			entry.value = n
			-- NIT: writing r0 (hardwired zero) has no architectural effect.
			return { name = tostring(args.name), value = hex(entry.value) }
		end
		wire_error("bad_args", "reg action must be enumerate/read/write")
	end

	ops["exec"] = function(args)
		local action = args.action
		if action == "step" then
			local count = 1
			if args.count ~= nil then
				count = to_int(args.count, "count")
			end
			cpudebug:step(count)
			-- single_step stops the CPU again; this result is synchronous.
			return { state = "stop", pc = hex(cpu.state["CURPC"].value) }
		elseif action == "run" then
			cpudebug:go()
			return { state = "running" }
		elseif action == "step_over" then
			-- Heuristic: set temp breakpoints at pc+4 AND pc+8 to cover the
			-- delayed .n branch slot, then go(). Temps are cleared on ANY stop.
			local pc = cpu.state["XIP"].value
			temp_bps[cpudebug:bpset(pc + 4)] = true
			temp_bps[cpudebug:bpset(pc + 8)] = true
			cpudebug:go()
			return { state = "running" }
		elseif action == "halt" then
			debugger.execution_state = "stop"
			return { state = "stop" }
		end
		wire_error("bad_args", "exec action must be step/step_over/run/halt")
	end

	ops["load"] = function(args)
		local region_tag = args.region or ":prom"
		local region = manager.machine.memory.regions[region_tag]
		if not region then
			wire_error("not_available", "region '" .. tostring(region_tag) .. "' not found")
		end
		if args.data_b64 == nil then
			wire_error("bad_args", "load requires 'data_b64'")
		end
		local offset = 0
		if args.offset ~= nil then
			offset = to_int(args.offset, "offset")
		end
		local raw = base64_decode(tostring(args.data_b64))
		local len = #raw
		if (offset + len) > region.size then
			wire_error("range_overflow", string.format("offset %d + len %d exceeds region size %d", offset, len, region.size))
		end
		for i = 0, len - 1 do
			region:write_u8(offset + i, raw:byte(i + 1))
		end
		local verify = (args.verify == nil) and true or (args.verify and true or false)
		local verified = false
		if verify then
			-- Read back through the SAME access path as the write
			-- (region:read_u8 per byte). region:read is a raw host-order memcpy
			-- that does NOT apply the ROM_REGION32_BE BYTE4_XOR_BE swizzle, so
			-- comparing it against the file-order bytes would spuriously fail
			-- on a little-endian host. read_u8 matches write_u8 exactly.
			for i = 0, len - 1 do
				if (region:read_u8(offset + i) & 0xff) ~= raw:byte(i + 1) then
					wire_error("io_error", string.format("verify mismatch at offset %d", offset + i))
				end
			end
			verified = true
		end
		return { written = len, verified = verified, region = region.tag }
	end

	ops["screenshot"] = function(args)
		if args.path == nil then
			wire_error("bad_args", "screenshot requires 'path' (absolute)")
		end
		local path = tostring(args.path)
		local scr = resolve_screen()
		if not scr then
			wire_error("not_available", "no screen device")
		end
		local err = scr:snapshot(path)
		if err ~= nil then
			wire_error("io_error", "snapshot failed: " .. tostring(err))
		end
		local result = { path = path }
		if args.inline then
			local w, h = manager.machine.video:snapshot_size()
			w = math.floor(tonumber(w) or 0)
			h = math.floor(tonumber(h) or 0)
			result.width = w
			result.height = h
			local expected = w * h * 4
			-- Bound first: never materialize or base64-encode a payload larger
			-- than the inline cap. On large-screen targets (e.g. ncd19c) this
			-- always degrades to a note while still handing back the on-disk PNG.
			if w <= 0 or h <= 0 then
				result.inline = false
				result.note = "inline image omitted: snapshot size unavailable; read the PNG at 'path'"
			elseif expected > MAX_INLINE_BYTES then
				result.inline = false
				result.note = string.format(
					"inline image omitted: %d bytes exceeds plugin inline cap %d; read the PNG at 'path'",
					expected, MAX_INLINE_BYTES)
			else
				local pixels = manager.machine.video:snapshot_pixels()
				-- Validate the buffer rather than base64-encoding garbage: the
				-- raw RGBA must be a string of exactly width*height*4 bytes.
				if type(pixels) ~= "string" or #pixels ~= expected then
					result.inline = false
					result.note = string.format(
						"inline image omitted: snapshot_pixels returned %s (expected %d-byte RGBA); read the PNG at 'path'",
						(type(pixels) == "string") and (#pixels .. " bytes") or type(pixels),
						expected)
				else
					result.image_rgba = base64_encode(pixels)
					result.inline = true
				end
			end
		end
		return result
	end

	ops["info"] = function(_args)
		local cpus = { [JSON_ARRAY] = true }
		for _, dev in pairs(manager.machine.devices) do
			local ok, has = pcall(function() return dev.state ~= nil and dev.debug ~= nil end)
			if ok and has then
				cpus[#cpus + 1] = { tag = dev.tag, shortname = dev.shortname, name = dev.name }
			end
		end
		local screens = { [JSON_ARRAY] = true }
		for _, scr in pairs(manager.machine.screens) do
			screens[#screens + 1] = {
				tag = scr.tag,
				width = scr.width,
				height = scr.height,
				refresh = math.floor((scr.refresh or 0) + 0.5),
			}
		end
		local sp_out = { [JSON_ARRAY] = true }
		for name, sp in pairs(cpu.spaces) do
			sp_out[#sp_out + 1] = {
				name = name,
				address_mask = hex(sp.address_mask),
				data_width = sp.data_width,
			}
		end
		return { cpus = cpus, screens = screens, spaces = sp_out }
	end

	ops["dasm"] = function(args)
		-- Best-effort: issue the console 'dasm' command to a server-chosen temp
		-- file; the Python server reads the file back (FEAT-002). The plugin only
		-- issues the command and cannot return the text in-band.
		if args.path == nil or args.addr == nil then
			wire_error("bad_args", "dasm requires 'path' and 'addr'")
		end
		local count = 1
		if args.count ~= nil then
			count = to_int(args.count, "count")
		end
		local addr = to_int(args.addr, "addr")
		local path = tostring(args.path)
		local ok = pcall(function()
			manager.machine.debugger:command(string.format("dasm %s,%s,%d", path, hex(addr), count))
		end)
		if not ok then
			wire_error("not_available", "dasm console command failed")
		end
		return { path = path, addr = hex(addr), count = count }
	end

	----------------------------------------------------------------------------
	-- socket + service loop
	----------------------------------------------------------------------------

	local socket = emu.file("", 7)
	socket:open("socket.127.0.0.1:" .. MCP_PORT)
	print(string.format("mcpbridge: listening on 127.0.0.1:%d", MCP_PORT))

	-- The OSD socket is non-blocking: socket:write performs a single raw
	-- ::write and returns the byte count the kernel accepted, silently dropping
	-- the remainder on EAGAIN (see src/osd/modules/file/posixsocket.cpp and
	-- src/emu/fileio.cpp emu_file::write, which discards the short-write error).
	-- A naive single socket:write of an oversized line therefore half-writes and
	-- corrupts the wire stream, wedging the one-client listener. txbuf holds any
	-- unflushed tail; it is drained at the top of each periodic tick before new
	-- requests are read. tx_failed records an unrecoverable write error so the
	-- loop can stop appending without throwing out of the periodic callback.
	local txbuf = ""
	local tx_failed = false

	-- Push bytes onto the outbound queue; the actual draining happens in
	-- socket_flush so that both fresh writes and the carried-over tail go
	-- through one resumable path.
	local function socket_enqueue(s)
		if s ~= nil and #s > 0 then
			txbuf = txbuf .. s
		end
	end

	-- Drain as much of txbuf as the kernel will accept this tick. socket:write
	-- returns the number of bytes accepted; a short write leaves the remainder
	-- in txbuf for the next tick. Guarded so a binding error flips tx_failed
	-- rather than propagating out of the periodic callback.
	local function socket_flush()
		if tx_failed or #txbuf == 0 then
			return
		end
		local ok, written = pcall(function() return socket:write(txbuf) end)
		if not ok then
			tx_failed = true
			print("mcpbridge: socket write error, dropping outbound buffer: " .. tostring(written))
			txbuf = ""
			return
		end
		written = tonumber(written) or 0
		if written >= #txbuf then
			txbuf = ""
		elseif written > 0 then
			txbuf = txbuf:sub(written + 1)
		end
		-- written == 0: kernel send buffer is full this tick; keep txbuf and
		-- retry on the next tick (the listener stays serviceable meanwhile).
	end

	local function handle_line(line)
		if line:match("^%s*$") then
			return nil
		end
		local ok, req = pcall(json_decode, line)
		if not ok or type(req) ~= "table" then
			return json_encode({ ok = false, error = { code = "bad_args", message = "malformed JSON request" } })
		end
		local id = req.id
		if not debugger or not cpu then
			return json_encode({ id = id, ok = false, error = { code = "not_available", message = "debugger/cpu not available (is -debug set?)" } })
		end
		local handler = ops[req.op]
		if not handler then
			return json_encode({ id = id, ok = false, error = { code = "unknown_op", message = "unknown op '" .. tostring(req.op) .. "'" } })
		end
		local hok, result = pcall(handler, req.args or {})
		if hok then
			return json_encode({ id = id, ok = true, result = result })
		else
			if type(result) == "table" and result.__wire then
				return json_encode({ id = id, ok = false, error = { code = result.code, message = result.message } })
			else
				return json_encode({ id = id, ok = false, error = { code = "internal", message = tostring(result) } })
			end
		end
	end

	local function service_tick()
		-- Always try to drain any unflushed outbound tail first, so a large
		-- response (or a backed-up kernel send buffer) is delivered across
		-- successive ticks instead of being dropped.
		socket_flush()

		if not cpu then
			return
		end

		-- Clear step_over temp breakpoints on ANY observed stop, and emit the
		-- unsolicited stop note on a running -> stop edge.
		--
		-- Temp breakpoints must be dropped whenever the CPU is stopped and some
		-- are still pending, NOT only on the running -> stop edge: a fast
		-- step_over immediately followed by an explicit halt can transition
		-- run -> stop between two periodic ticks, so the loop may never observe
		-- execution_state == 'run' and 'running' would stay false. Gating the
		-- cleanup on that edge alone leaked the temps, which then re-halted the
		-- CPU on the next run. Keying the cleanup on 'stopped and temps exist'
		-- makes it robust to that race.
		local stopped = (debugger.execution_state == "stop")
		local had_temp = next(temp_bps) ~= nil
		if stopped and had_temp then
			for idx in pairs(temp_bps) do
				cpudebug:bpclear(idx)
			end
			temp_bps = {}
		end
		if running and stopped then
			running = false
			local reason = had_temp and "step" or "halt"
			socket_enqueue(json_encode({ event = "stopped", pc = hex(cpu.state["CURPC"].value), reason = reason }) .. "\n")
		elseif debugger.execution_state == "run" then
			running = true
		end

		-- Drain the socket non-blocking into the persistent rxbuf. The first
		-- accept read returns 0 bytes; #r == 0 means 'drained this tick', NOT
		-- connection-closed.
		repeat
			local r = socket:read(4096)
			rxbuf = rxbuf .. r
		until #r == 0

		-- Process complete lines.
		while true do
			local nl = rxbuf:find("\n", 1, true)
			if not nl then
				break
			end
			local line = rxbuf:sub(1, nl - 1)
			rxbuf = rxbuf:sub(nl + 1)
			-- strip trailing CR if present
			line = line:gsub("\r$", "")
			-- handle_line already wraps the op handler in pcall and returns a
			-- JSON string (success OR a wire-error line). Guard the call itself
			-- as a final backstop so a framing/encode surprise becomes a wire
			-- error on this id rather than an uncaught raise out of the loop.
			local hok, resp = pcall(handle_line, line)
			if not hok then
				resp = json_encode({ ok = false, error = { code = "internal", message = "handler crashed: " .. tostring(resp) } })
			end
			if resp then
				socket_enqueue(resp .. "\n")
			end
			-- Flush eagerly so a response starts going out the same tick it was
			-- produced; any tail that does not fit is carried in txbuf and
			-- drained on subsequent ticks by the socket_flush at the top.
			socket_flush()
		end
	end

	-- The periodic callback MUST always return normally: an uncaught raise here
	-- (e.g. from a binding) would stop MAME servicing the socket and the
	-- one-client listener would be wedged with no path to recovery. Wrap the
	-- whole body so any surprise is logged and swallowed, keeping the listener
	-- serviceable on the next tick.
	emu.register_periodic(function ()
		local ok, err = pcall(service_tick)
		if not ok then
			print("mcpbridge: periodic tick error (swallowed): " .. tostring(err))
		end
	end)
end

return exports
