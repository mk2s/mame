// license:BSD-3-Clause
// copyright-holders:AJR
/****************************************************************************

    Skeleton driver for MC88100-based NCD X terminals.

****************************************************************************/
/*
 * WIP notes
 *
 * There are two basic machines, NCD88k and Modular Color X (MCX). They share
 * the same firmware and have very similar hardware, however the system memory
 * maps differ. Marketing material for the MCX systems describes 3D and audio
 * hardware as enhancements over the prior NCD88k, and the latter system board
 * includes an additional custom ASIC. Various models of terminal differ only
 * by the type of monitor supplied.
 *
 * 88k "base" (19c, 19g, 17cr, 17g, 19cp)
 *  - no on-board memory
 *  - J6 and J7 are code memory SIMM sockets (up to 64M)
 *  - J8, J9 and J10 are data memory SIMM sockets (up to 96M)
 *  - 19c shipped with 2M code memory (1991)
 *  - 17g 1280x1024 gray-scale (1992)
 *  - 17cr 1280x1024 color (1992)
 *
 * MCX
 *  - 2MB code and 4MB data memory on motherboard
 *  - J10 SIMM slot for code, J11/J12 for data
 *  - Code memory can be added as 256Kx32, 512Kx32, 1Mx32, 2Mx32, 4Mx32,
 *    or 8Mx32 SIMMs. Data memory can be added as 1Mx32, 2Mx32, 4Mx32,
 *    or 8Mx32 SIMMs.
 *  - 256Kx32 and 512Kx32 SIMMs are only supported as code memory
 *  - ports: ethernet (TP & AUI), monitor, aux, mouse, keyboard, audio in, audio out
 *  - 50kHz 16-bit sound
 *
 * Model    Type, Colors/Grayscales           Res.      Mem.  CPU/GCC     List US$
 * -------------------------------------------------------------------------------
 * MCX-L   base only, VGA color, 100dpi       1152x900  6.0   88100-20       2,295
 * MCX14   14" color, 103dpi/70Hz     640x480,1024x768  6.0   88100-20       3,295
 * MCX15   15" color, 100dpi/70Hz     640x480,1152x900  6.0   88100-20       3,495
 * MCX17   17" color, 87dpi/75Hz     1024x768,1152x900  6.0   88100-20       4,295
 * MCX-L19 19" color, 84dpi/72Hz              1152x900  6.0   88100-20       4,695
 *
 * Sources:
 *  - https://web-docs.gsi.de/~kraemer/COLLECTION/ftp.ncd.com/pub/ncd/Archive/NCD-Articles/NCD_X_Terminals/Memory_specs/NCD_88k_family_memory_specs
 *  - http://books.google.com/books?id=ujsEAAAAMBAJ&lpg=PA24&pg=PA24#v=onepage&q&f=false
 *
 * TODO:
 *  - 19c nvram panic
 *  - nvram defaults
 *  - mcx ramdac issues (red background at reset)
 *  - video clocks and timing
 *  - mouse
 *  - audio
 */

#include "emu.h"

#include "ncd88k_ram.h"

#include "bus/pc_kbd/keyboards.h"
#include "bus/pc_kbd/pc_kbdc.h"
#include "bus/rs232/hlemouse.h"
#include "bus/rs232/rs232.h"
#include "cpu/m88000/m88000.h"
#include "machine/am79c90.h"
#include "machine/at_ssrt.h"
#include "machine/eepromser.h"
#include "machine/icd2061a.h"
#include "machine/mc68681.h"
#include "machine/pckeybrd.h"
#include "video/bt45x.h"
#include "video/bt47x.h"

#include "screen.h"
#include "video.h" // diagnostic: machine().video().save_active_screen_snapshots()

#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace {

/*
 * ROM-less high-level PC/AT keyboard for the pc_kbdc bus.
 *
 * The ncd19c uses the glue-ASIC keyboard path: an at_ssrt synchronous serial
 * receiver/transmitter talks the PC/AT keyboard protocol over the pc_kbdc bus.
 * All of MAME's selectable pc_at_keyboards require an MCU ROM dump that is not
 * present in the ncd romset, so a default boot would fatally fail with
 * "Required files are missing". This device provides a keyboard with no ROM
 * requirement: the PS/2 serial state machine (modelled on hle_ps2_mouse_device)
 * is coupled to a command handler for the subset of the AT keyboard command set
 * that the ncd firmware's keyboard init uses (reset, set scan code set 3,
 * per-key typematic programming, read ID, enable/disable, set LEDs/rate). Key
 * scancode generation is delegated to the stock at_keyboard_device running in
 * scan code set 3, which is what the firmware selects (init string at ROM data
 * 0x0800cf70: f5 f0 03 fa fc.. f4 f2 f2).
 */
class hle_at_keyboard_device
	: public device_t
	, public device_pc_kbd_interface
{
public:
	hle_at_keyboard_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_pc_kbd_interface overrides
	virtual void clock_write(int state) override;

private:
	void resume();
	TIMER_CALLBACK_MEMBER(serial);
	void keypress(int state);

	void tx_enqueue(u8 data) { if (m_tx_len < std::size(m_tx_buf)) m_tx_buf[m_tx_len++] = data; }
	void command(u8 data);

	bool const clock_held(unsigned usec) const { return (machine().time() - m_clock_changed) >= attotime::from_usec(usec); }

	required_device<at_keyboard_device> m_kbd;

	emu_timer *m_serial;
	attotime m_clock_changed;

	enum : u8
	{
		IDLE,
		COMMAND,

		RX_START,
		RX_CLOCK_LO0,
		RX_CLOCK_LO1,
		RX_CLOCK_HI0,
		RX_CLOCK_HI1,

		TX_START,
		TX_CLOCK_LO0,
		TX_CLOCK_LO1,
		TX_CLOCK_HI0,
		TX_CLOCK_HI1,
	};
	u8 m_state;
	unsigned m_bit;

	u8 m_data;
	unsigned m_parity;
	u8 m_rx_cmd;
	bool m_rx_pending;

	// command handler state
	u8 m_expect_param; // command awaiting a parameter byte (0 = none)

	// response fifo (ACKs, BAT, keyboard id)
	u8 m_tx_buf[8];
	unsigned m_tx_len;
	unsigned m_tx_pos;
};

DEFINE_DEVICE_TYPE_PRIVATE(HLE_AT_KEYBOARD, device_pc_kbd_interface, hle_at_keyboard_device, "ncd_hle_at_kbd", "HLE PC/AT Keyboard (NCD)")

static constexpr attotime kbd_serial_cycle = attotime::from_usec(25);

hle_at_keyboard_device::hle_at_keyboard_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, HLE_AT_KEYBOARD, tag, owner, clock)
	, device_pc_kbd_interface(mconfig, *this)
	, m_kbd(*this, "kbd")
{
}

void hle_at_keyboard_device::device_add_mconfig(machine_config &config)
{
	// the firmware selects scan code set 3 (0xF0 0x03), so generate those codes
	AT_KEYB(config, m_kbd, pc_keyboard_device::KEYBOARD_TYPE::AT, 3);
	m_kbd->keypress().set(FUNC(hle_at_keyboard_device::keypress));
}

void hle_at_keyboard_device::device_start()
{
	save_item(NAME(m_state));
	save_item(NAME(m_bit));
	save_item(NAME(m_data));
	save_item(NAME(m_parity));
	save_item(NAME(m_rx_cmd));
	save_item(NAME(m_rx_pending));
	save_item(NAME(m_expect_param));
	save_item(NAME(m_tx_buf));
	save_item(NAME(m_tx_len));
	save_item(NAME(m_tx_pos));

	set_pc_kbdc_device();

	m_serial = timer_alloc(FUNC(hle_at_keyboard_device::serial), this);
}

void hle_at_keyboard_device::device_reset()
{
	m_state = IDLE;
	m_bit = 0;
	m_data = 0;
	m_parity = 0;
	m_rx_cmd = 0;
	m_rx_pending = false;
	m_expect_param = 0;

	// the stock at_keyboard enqueues its own 0xAA on reset; this device generates
	// the BAT result itself, so discard anything the at_keyboard has queued
	while (m_kbd->read())
		;

	// power-on: BAT result
	m_tx_len = 0;
	m_tx_pos = 0;
	tx_enqueue(0xaa);

	// release clock and data lines
	m_pc_kbdc->data_write_from_kb(1);
	m_pc_kbdc->clock_write_from_kb(1);

	// kick the serial engine so the BAT result is transmitted once the host
	// releases the clock line
	resume();
}

void hle_at_keyboard_device::keypress(int state)
{
	// the at_keyboard has data available; transmit it to the host
	if (state)
		resume();
}

void hle_at_keyboard_device::clock_write(int state)
{
	// record when the clock signal last changed state
	m_clock_changed = machine().time();

	// resume serial communication
	resume();
}

void hle_at_keyboard_device::resume()
{
	if (clock_signal() && m_state == IDLE)
	{
		// check if the host is sending a start bit
		if (!data_signal())
			m_state = RX_START;

		// start serial communication
		if (!m_serial->enabled())
			m_serial->adjust(kbd_serial_cycle, 0, kbd_serial_cycle);
	}
}

void hle_at_keyboard_device::serial(s32 param)
{
	// host may inhibit device communication by holding the clock low for 100µs
	if (!clock_signal() && clock_held(100))
	{
		m_state = IDLE;

		// release clock and data lines
		m_pc_kbdc->data_write_from_kb(1);
		m_pc_kbdc->clock_write_from_kb(1);

		// stop serial communication
		m_serial->enable(false);
		return;
	}

	switch (m_state)
	{
	case IDLE:
		if (clock_signal())
		{
			// transmit a queued command response first, then any key scancode
			// produced by the delegate at_keyboard
			u8 pending = 0;
			if (m_tx_pos < m_tx_len)
			{
				pending = m_tx_buf[m_tx_pos++];
				if (m_tx_pos == m_tx_len)
				{
					m_tx_len = 0;
					m_tx_pos = 0;
				}
			}
			else
			{
				// read a key scancode from the delegate keyboard, discarding any
				// protocol bytes it emits on its own (its power-on 0xAA BAT and
				// command ACKs are handled by this device's command handler). The
				// make codes the at_keyboard produces already match the scan codes
				// the ncd firmware decodes against its keymap, so they are passed
				// through unchanged (0xF0 break prefix included).
				do
					pending = m_kbd->read();
				while (pending == 0xaa || pending == 0xfa);
			}

			if (pending)
			{
				m_data = pending;
				m_state = TX_START;
			}
			else if (!m_rx_pending)
				m_serial->enable(false);
		}
		break;

	case RX_START:
		// check for start bit
		if (!data_signal())
		{
			m_state = RX_CLOCK_LO0;

			m_data = 0;
			m_parity = 1;
			m_bit = 0;
		}
		break;

	case RX_CLOCK_LO0:
		// assert clock
		m_state = RX_CLOCK_LO1;
		m_pc_kbdc->clock_write_from_kb(0);
		break;

	case RX_CLOCK_LO1:
		// hold clock
		m_state = RX_CLOCK_HI0;
		break;

	case RX_CLOCK_HI0:
		// release clock
		m_state = RX_CLOCK_HI1;
		m_pc_kbdc->clock_write_from_kb(1);
		break;

	case RX_CLOCK_HI1:
		switch (m_bit)
		{
		case 8: // parity bit
			m_state = RX_CLOCK_LO0;
			if (data_signal() == (m_parity & 1))
			{
				m_rx_cmd = m_data;
				m_rx_pending = true;
			}
			m_bit++;
			break;

		case 9: // acknowledge
			if (data_signal())
			{
				m_state = RX_CLOCK_LO0;
				m_pc_kbdc->data_write_from_kb(0);
				m_bit++;
			}
			break;

		case 10: // finished
			m_state = m_rx_pending ? COMMAND : IDLE;
			m_pc_kbdc->data_write_from_kb(1);
			break;

		default: // data bit
			m_state = RX_CLOCK_LO0;
			m_parity += data_signal();
			m_data |= (data_signal() << m_bit++);
			break;
		}
		break;

	case COMMAND:
		m_state = IDLE;
		m_rx_pending = false;
		command(m_rx_cmd);
		resume();
		break;

	case TX_START:
		m_parity = 1;
		m_bit = 0;

		// start bit
		m_state = TX_CLOCK_LO0;
		m_pc_kbdc->data_write_from_kb(0);
		break;

	case TX_CLOCK_LO0:
		// assert clock
		m_state = TX_CLOCK_LO1;
		m_pc_kbdc->clock_write_from_kb(0);
		break;

	case TX_CLOCK_LO1:
		// hold clock
		m_state = TX_CLOCK_HI0;
		break;

	case TX_CLOCK_HI0:
		// release clock
		m_state = TX_CLOCK_HI1;
		m_pc_kbdc->clock_write_from_kb(1);
		break;

	case TX_CLOCK_HI1:
		switch (m_bit)
		{
		case 8: // parity bit
			m_state = TX_CLOCK_LO0;
			m_pc_kbdc->data_write_from_kb(m_parity & 1);
			m_bit++;
			break;

		case 9: // stop bit
			m_state = TX_CLOCK_LO0;
			m_pc_kbdc->data_write_from_kb(1);
			m_bit++;
			break;

		case 10: // finished
			m_state = IDLE;
			break;

		default: // data bit
			m_state = TX_CLOCK_LO0;
			m_parity += BIT(m_data, m_bit);
			m_pc_kbdc->data_write_from_kb(BIT(m_data, m_bit));
			m_bit++;
			break;
		}
		break;
	}
}

void hle_at_keyboard_device::command(u8 data)
{
	// a pending multi-byte command consumes this byte as its parameter
	if (m_expect_param)
	{
		u8 const cmd = m_expect_param;
		m_expect_param = 0;

		// every parameter byte is acknowledged
		tx_enqueue(0xfa);

		// select scan code set in the delegate keyboard so generated scancodes
		// match what the firmware programmed (0xF0 <set>)
		if (cmd == 0xf0 && data >= 1 && data <= 3)
			m_kbd->set_type(pc_keyboard_device::KEYBOARD_TYPE::AT, data);

		return;
	}

	switch (data)
	{
	case 0xed: // set/reset LEDs (one parameter byte)
	case 0xf0: // get/set scan code set (one parameter byte)
	case 0xf3: // set typematic rate/delay (one parameter byte)
	case 0xfb: // MCA: set specific key typematic (one parameter byte)
	case 0xfc: // MCA: set specific key make/release (one parameter byte)
	case 0xfd: // MCA: set specific key make only (one parameter byte)
		m_expect_param = data;
		tx_enqueue(0xfa);
		break;

	case 0xee: // echo
		tx_enqueue(0xee);
		break;

	case 0xf2: // read keyboard id
		tx_enqueue(0xfa);
		tx_enqueue(0xab); // MF2 keyboard id, high byte
		tx_enqueue(0x83); // ... low byte
		break;

	case 0xf4: // enable scanning
		tx_enqueue(0xfa);
		m_kbd->enable(1);
		break;

	case 0xf5: // disable scanning (and set defaults)
	case 0xf6: // set defaults
		tx_enqueue(0xfa);
		m_kbd->enable(data == 0xf6);
		break;

	case 0xf7: case 0xf8: case 0xf9: case 0xfa:
		// MCA: set all keys typematic / make-release / make-only / all three
		tx_enqueue(0xfa);
		break;

	case 0xfe: // resend (not tracked; acknowledge)
		tx_enqueue(0xfa);
		break;

	case 0xff: // reset: ack then BAT result
		m_expect_param = 0;
		tx_enqueue(0xfa);
		tx_enqueue(0xaa);
		break;

	default:
		// acknowledge unrecognised commands so init does not stall
		tx_enqueue(0xfa);
		break;
	}
}

/*
 * Retuned relative Logitech 3-button serial mouse (driver-local).
 *
 * The ncd X server drives a RELATIVE serial pointer: the MS/Logitech 3-button
 * protocol (1200 baud 7N1, identify string "M3", 3-byte reports plus an optional
 * 4th byte for the middle button). The stock bus::rs232::hle_logitech_mouse_device
 * (LOGITECH_HLE_SERIAL_MOUSE) already implements that protocol correctly, reading
 * MAME's relative IPT_MOUSE_X/IPT_MOUSE_Y accumulators and emitting host deltas.
 * Its only shortcoming here is feel: the stock logitech ports use PORT_SENSITIVITY
 * (100), which translates host mouse motion into guest deltas too coarsely, so the
 * guest cursor jumps and is hard to settle on a target.
 *
 * This device IS the stock relative Logitech mouse - it inherits the entire wire
 * protocol (read_axis<12>, check_inputs, report packing, 1200 baud) unchanged from
 * hle_msmouse_device_base, and reproduces the two tiny logitech-specific virtuals
 * verbatim (the "M3" identify and the middle-button extension byte). The ports are
 * overridden in device_input_ports(): we replicate the stock logitech port layout
 * exactly (same
 * BTN/X/Y ports, same 12-bit IPT_MOUSE_X/IPT_MOUSE_Y relative axes with
 * PORT_CODE(MOUSECODE_X/Y) implied, same three buttons) but raise PORT_SENSITIVITY
 * so each unit of host motion produces a smaller, smoother guest delta - finer
 * control, less jerk. The port names ("BTN", "X", "Y") match what the base class
 * resolves its m_buttons/m_x_axis/m_y_axis members against, and the PORT_CHANGED
 * handler is the base's own input_changed, so nothing in the inherited logic has
 * to change.
 *
 * Tuning knob: NCD_MOUSE_SENSITIVITY below. Higher => finer/slower guest motion
 * per unit of host motion (stock logitech uses 100). Lower => faster/coarser.
 *
 * Report cadence (the other potential source of jerk) is fixed by the inherited
 * base: reports are gated on fifo_empty() + transmit idle at 1200 baud 7N1, so a
 * 3-byte report takes ~25 ms => ~40 reports/sec. That pacing lives in the shared
 * device (hle_msmouse_device_base) and is inherited; it cannot be retuned here
 * without editing the shared device, which other drivers use, so it is left alone.
 */

// Host->guest motion scale for the relative Logitech mouse. The stock logitech
// ports in hlemouse.cpp use PORT_SENSITIVITY(100); raising it to 150 makes the
// guest cursor move ~2/3 as far per unit of host motion, which is smoother and
// easier to control. Lower this toward 100 for faster motion, raise it for finer.
static constexpr int NCD_MOUSE_SENSITIVITY = 150;

// Subclass hle_msmouse_device_base (not hle_logitech_mouse_device) so this device
// carries its OWN device type (NCD_SERIAL_MOUSE) rather than reporting as the stock
// LOGITECH_HLE_SERIAL_MOUSE - the concrete logitech class only forwards its own type
// to the base, so there is no way to re-type it from a subclass of it. The logitech
// behaviour is just two tiny private virtuals (the "M3" identify and the middle-
// button extension byte), replicated verbatim here; every other piece of the
// relative Logitech protocol (read_axis<12>, check_inputs, report packing, 1200 baud
// 7N1, DTR/RTS enable) is inherited unchanged from the shared base.
class ncd_mouse_device : public bus::rs232::hle_msmouse_device_base
{
public:
	ncd_mouse_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	virtual void reset_and_identify() override;
	virtual void transmit_extensions(uint8_t btn_val, uint8_t btn_sent) override;
};

DEFINE_DEVICE_TYPE_PRIVATE(NCD_SERIAL_MOUSE, device_rs232_port_interface, ncd_mouse_device, "ncd_serial_mouse", "NCD Relative Logitech Serial Mouse (HLE, retuned)")

// Identical to the stock logitech ports (INPUT_PORTS_NAME(logitech) in
// hlemouse.cpp: BTN with 3 buttons, plus 12-bit relative IPT_MOUSE_X/IPT_MOUSE_Y),
// but with a tuned PORT_SENSITIVITY on both axes for a smoother host->guest feel.
// The PORT_CHANGED handler is the base class's own input_changed, exactly as the
// stock ports use, so the inherited report logic is driven unchanged.
INPUT_PORTS_START(ncd_mouse)
	PORT_START("BTN")
	PORT_BIT( 0xfff8, IP_ACTIVE_HIGH, IPT_UNUSED )
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_CODE(MOUSECODE_BUTTON1) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bus::rs232::hle_msmouse_device_base::input_changed), 0)
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_CODE(MOUSECODE_BUTTON3) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bus::rs232::hle_msmouse_device_base::input_changed), 0)
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_CODE(MOUSECODE_BUTTON2) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bus::rs232::hle_msmouse_device_base::input_changed), 0)

	PORT_START("X")
	PORT_BIT( 0xf000, IP_ACTIVE_HIGH, IPT_UNUSED )
	PORT_BIT( 0x0fff, 0x00, IPT_MOUSE_X ) PORT_SENSITIVITY(NCD_MOUSE_SENSITIVITY) PORT_KEYDELTA(0) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bus::rs232::hle_msmouse_device_base::input_changed), 0)

	PORT_START("Y")
	PORT_BIT( 0xf000, IP_ACTIVE_HIGH, IPT_UNUSED )
	PORT_BIT( 0x0fff, 0x00, IPT_MOUSE_Y ) PORT_SENSITIVITY(NCD_MOUSE_SENSITIVITY) PORT_KEYDELTA(0) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(bus::rs232::hle_msmouse_device_base::input_changed), 0)
INPUT_PORTS_END

ncd_mouse_device::ncd_mouse_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: bus::rs232::hle_msmouse_device_base(mconfig, NCD_SERIAL_MOUSE, tag, owner, clock)
{
}

ioport_constructor ncd_mouse_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(ncd_mouse);
}

void ncd_mouse_device::reset_and_identify()
{
	// identify as a Logitech 3-button mouse ("M3"), exactly as the stock device does
	transmit_byte('M');
	transmit_byte('3');
}

void ncd_mouse_device::transmit_extensions(uint8_t btn_val, uint8_t btn_sent)
{
	// Logitech middle-button extension byte, sent only on a middle-button change
	if (BIT(btn_val | btn_sent, 2))
		transmit_byte(BIT(btn_val, 2) << 5);
}

class ncd88k_base : public driver_device
{
public:
	ncd88k_base(machine_config const &mconfig, device_type type, char const *tag)
		: driver_device(mconfig, type, tag)
		, m_cpu(*this, "cpu")
		, m_ram(*this, "ram")
		, m_eeprom(*this, "eeprom")
		, m_lance(*this, "lance")
		, m_kbds(*this, "kbds")
		, m_kbdc(*this, "kbdc")
		, m_duart(*this, "duart")
		, m_serial(*this, "serial%u", 0U)
		, m_screen(*this, "screen")
		, m_gclk(*this, "gclk")
		, m_vram(*this, "vram")
	{
	}

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void common(machine_config &config, u32 clock);

	virtual void code_map(address_map &map) ATTR_COLD;
	virtual void data_map(address_map &map) ATTR_COLD;

	template <unsigned N> void irq_w(int state);

	required_device<cpu_device> m_cpu;
	required_device<ncd88k_ram_device> m_ram;
	required_device<eeprom_serial_93cxx_device> m_eeprom;

	required_device<am7990_device> m_lance;
	required_device<at_ssrt_device> m_kbds;
	required_device<pc_kbdc_device> m_kbdc;
	required_device<scn2681_device> m_duart;
	required_device_array<rs232_port_device, 2> m_serial;

	required_device<screen_device> m_screen;
	required_device<icd2061a_device> m_gclk;

	required_shared_ptr<u32> m_vram;

	u8 m_int;
	u8 m_msk;
	u8 m_kbd;
	u8 m_clk;
	u8 m_vidid; // video board id latch (0x01d8'0001 bit 7); ncd19c color-vs-greyscale probe

	u32 m_vreg[3];

private:
	void vreg1_w(u32 data);

	void timer_update();
	void timer_tick(s32 param);
	emu_timer *m_timer;

	// Glue interrupt bit 4 (0x10) is the vertical-retrace (vsync) interrupt, the
	// ~70 Hz periodic clock both firmwares consume: the boot ROM (glue_irq_dispatch
	// @0x47C0 -> timer_tick_isr @0x5030, which increments g_dwTickCount, paces the
	// keyboard command pump, and sets the "Vertical interrupt" flag) and the X server
	// (dispatcher FUN_041d5800 @0x041d59c8 -> hardclock FUN_041c2950, the scheduler
	// clock). It is driven by the screen's vblank (see common()), but as a LATCHED
	// interrupt: only the leading edge sets m_int bit 0x10, and it is cleared only by
	// the firmware's software ack (ctl_w, control bit 0x04). Modelling it as a
	// self-clearing vblank level lost ticks whenever the X server had bit 4 masked
	// across the short vblank window, starving the scheduler (hang at cursor.snf).
	void vblank_w(int state);

	// The SCN2681 DUART output port drives the serial EEPROM's CS/DI/CLK lines.
	// The ROM's SetEepromLines (@0x62a0) updates these with TWO back-to-back DUART
	// OPR writes per call (clear-mask to Set-Output-Port-Bits reg then set-mask to
	// Reset-Output-Port-Bits reg), and mc68681 fires outport_cb after EACH write, so
	// the inline handler would see the transient intermediate state and feed the
	// edge-triggered eeprom a spurious CS/CLK edge mid-frame. Latch the raw outport
	// byte and apply it to the eeprom once, from a zero-delay timer, so only the
	// settled value reaches the device.
	TIMER_CALLBACK_MEMBER(eeprom_settle);
	emu_timer *m_eeprom_timer;
	u8 m_eeprom_opr;

	u16 m_tmr_ctrl;
	u16 m_tmr_period;
};

class ncd88k_state : public ncd88k_base
{
public:
	ncd88k_state(machine_config const &mconfig, device_type type, char const *tag)
		: ncd88k_base(mconfig, type, tag)
		, m_ramdac(*this, "ramdac")
		, m_hwaccel(*this, "HWACCEL")
	{
	}

	void ncd19c(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	virtual void data_map(address_map &map) override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	void kbd_irq();

	// NCD19c hardware 2-D blitter (see implementation notes above blt_window_r)
	u32 blt_window_r(offs_t offset, u32 mem_mask);

	required_device<bt458_device> m_ramdac;

	// ---- EXPERIMENT: FORCE SOFTWARE (CPU) RENDERING -------------------------
	// Config-selectable toggle (input port "HWACCEL", DEFAULT = hardware accel
	// ON, i.e. normal/unchanged behaviour). When the user selects "Force
	// software rendering", machine_start installs a write tap that forces the
	// firmware board-param accel byte at absolute DATA-space address 0x08000188
	// to read back 0, which makes the Xncd19c X server install and keep the
	// stock cfb SOFTWARE primitives (CPU stores to the 0x0e000000 framebuffer)
	// for fills/glyphs/lines/cursor, sidestepping the broken hardware blitter.
	// Full rationale and address derivation: see .agents/tasks/
	// ncd19c-blitter-enable-investigation-report.md (sections 4-5 and the
	// "Follow-up" section). TO DISABLE THE EXPERIMENT: leave the HWACCEL config
	// at its default ("2D acceleration (normal)"); the tap is only installed
	// when the toggle is on, so default-off is byte-identical to today.
	optional_ioport m_hwaccel;
	memory_passthrough_handler m_hwaccel_tap;
	void install_hwaccel_tap();

	// DIAGNOSTIC: observe the X server's accelerator-enable global
	// g_blit_accel_enabled at 0x080949a0 (DATA_BASE+0x949a0), written once by
	// FUN_04021190 (init_display_mode) from ROM config 0x08000188. Logging its
	// runtime value settles whether NCDware in this mode takes the HW accelerated
	// blit path (!=0) or the pure-CPU software path (0) - the question that
	// decides the MAME blitter model. Re-installed after ctrl_w remaps (the
	// data-RAM window re-install_ram()s and wipes taps), like m_hwaccel_tap.
	memory_passthrough_handler m_accelflag_tap;
	void install_accelflag_tap();

	// ---- DUAL-PATH VRAM WRITE WATCHPOINT (diagnostic) -----------------------
	// Determines whether the visible X11 software mouse cursor reaches VRAM via
	// DIRECT CPU stores (which bypass the blitter handler entirely, because VRAM
	// is a plain .ram() share) or through the blitter read-trigger window
	// (blt_window_r). Two feeds converge on one small-cluster auto-detector:
	//   (1) vram_cpu_watch(): a write-tap on the CPU AS_DATA over the full visible
	//       framebuffer 0x0e000000..0x0e1fffff logs DIRECT CPU stores ('vramcpu').
	//   (2) blt_window_r: dest writes (0x2e/0x36) are counted and fed in ('vramblt').
	// Both call vram_watch_note(), which groups spatially-tight write bursts and,
	// for bursts that look like a cursor (<= ~40 px spanning <= ~24 rows), emits a
	// 'cursor-cluster' line with the bounding box, pixel count, path, and PCs.
	void vram_cpu_watch(offs_t offset, u32 data, u32 mem_mask);
	void vram_watch_note(bool from_cpu, u32 x, u32 y, offs_t off, u32 pc);
	void vram_watch_flush();

	memory_passthrough_handler m_vram_watch_tap;

	// per-row write-density table for the current refresh, used by the 'vramcpu'
	// sparse-row heuristic: a cursor row receives only a handful of pixel writes,
	// whereas a UI fill blasts hundreds across a row. A store is logged only while
	// its row count is still below VRAM_WATCH_ROW_DENSE. The table is cleared each
	// vblank (see vblank feed) so density is measured per refresh.
	std::unique_ptr<u32[]> m_vram_watch_rowcount; // one counter per 1024 visible rows
	u64 m_vram_watch_refresh;                     // refresh serial (bumped per vblank)

	// current spatial write-burst accumulator for the cursor-cluster detector
	u32 m_vram_watch_minx, m_vram_watch_maxx;
	u32 m_vram_watch_miny, m_vram_watch_maxy;
	u32 m_vram_watch_count;     // pixels written into the current burst
	bool m_vram_watch_from_cpu; // path that opened the current burst
	u32  m_vram_watch_pc0, m_vram_watch_pc1; // first + last distinct PC in the burst
	u64 m_vram_watch_last_serial; // write serial of the last note (gap detection)
	u64 m_vram_watch_serial;      // monotonically increasing note serial
	u32 m_vram_watch_cursor_logs; // count of cursor-cluster lines emitted (cap)

	// ---- RAMDAC / Bt458 CLUT PALETTE-PATH DIAGNOSTIC (diagnostic only) ------
	// A WRITE TAP over the Bt458 register window 0x01400000..0x0140001f on CPU
	// AS_DATA (the same space the two .m(bt458_device::map) aliases live in, see
	// data_map). It OBSERVES every CPU store to the RAMDAC registers WITHOUT
	// modifying `data`, so delivery to the device and the Bt458 write-address /
	// palette-data / auto-increment protocol are byte-identical to before.
	//
	// Purpose (leading hypothesis Q2 - dual byte-lane alias double-write):
	//   The Bt458 is mapped TWICE over the same 0x20-byte window, once on the top
	//   byte lane (umask 0xff000000, device regs at 0x..00/04/08/0c) and once on
	//   the low byte lane (umask 0x000000ff, device regs at 0x..03/07/0b/0f). For
	//   a big-endian BYTE store each lane is a disjoint address, so exactly ONE
	//   alias fires and the protocol is clean. For a 32-bit WORD store (mem_mask
	//   0xffffffff) BOTH lane aliases fire on the SAME logical access, delivering
	//   the write to the device TWICE and desyncing its m_address / m_address_rgb
	//   auto-increment -> monochrome / no-color / unreadable while the blitter
	//   writes correct indices. The decisive signal this tap records per store is
	//   mem_mask: single-lane (0xff000000 or 0x000000ff) => clean; multi-lane /
	//   0xffffffff => the double-write hazard is real. The tap canNOT change which
	//   aliases fire (that is the memory system's job); it only reports the store.
	memory_passthrough_handler m_clut_watch_tap;
	u32 m_clut_write_logs; // count of 'clutwrite' lines emitted so far (cap)
	bool m_clutdump_done;  // one-shot guard for the late-frame CLUT contents dump

	// blitter control-register latches (all write-only on real hw, no status/IRQ).
	// Register semantics proven from the Xncd19c fill engines (Ghidra 0412cde4 /
	// 0412ebc8, reading the X11 GC struct): see .agents/tasks/
	// ncd19c-bltfunc-planemask-investigation-report.md.
	u32 m_blt_fg;   // 0x01c00000: the PLANE / WRITE MASK (GC planemask byte replicated x4),
	                // NOT the fill color. Usually 0xffffffff (all planes).
	u32 m_blt_func; // 0x01c40000 BLT_FUNC: bits 0..3 = X11 GXfunction (rop);
	                // bits 4..7 = hw control/"go" nibble (ignored for rendering);
	                // bits 8..15 = FOREGROUND PIXEL index (replicated into bits 16..23).
	u32 m_blt_geom; // 0x01c80000 BLT_GEOM     (rows<<16 | (words-1)<<13 | end_bit<<8 | start_bit; arms the op)

	// ---- PER-ROW GLYPH DEST-ARM (geom-store-write-spec.md, Phase 2) ---------
	// The glyph-dispatch engine (Ghidra BlitImageGlyphDispatchEngine @0x0412ccd0)
	// does NOT program an op-level BLT_GEOM run and then stream pixels. Instead it
	// loops over scanlines, and per row it STORES a freshly computed dest-arm word
	// to BLT_GEOM (0x01c80000) = `end_lane<<8 | (0x1f-start_lane)` with the
	// (words-1) count in bits 15..13, then issues the per-row word READ-TRIGGER(s)
	// `ld r0,r2,k*4` at the 0x2e/0x28 window cursor r2 (the dest VRAM row address).
	// That read-trigger is what CLOCKS the pixel emission (spec section 2(b),
	// option (b), proven by raw disassembly); the preceding BLT_GEOM store only
	// ARMS the row's lane range + word count.
	//
	// MAME cannot observe the engine's r2 cursor directly, so the faithful and
	// trace-confirmable approach (spec section 3) is to take the dest word address
	// straight from the 0x2e read-trigger EA that follows each per-row store (that
	// EA == r2 == the real cursor) and perform the lane-clipped fg/pmask write
	// there, using the (start,end) range the per-row BLT_GEOM store latched. The
	// glyph source word (0x20/0x26) is INERT for this op class (probe E1/E3), so
	// the write must fire even when the op streamed NO source read - which is why
	// it is gated on this per-row arm flag, NOT on m_blt_src_seen.
	//
	// Discriminating a per-row glyph dest-arm from the op-level COPY geom program
	// (spec section 2(c)): a per-row glyph arm has high half (bits 16+) == 0 and
	// the (words-1) field in bits 15..13 is NOT the saturated 0xe000 op-level
	// pattern (observed glyph arms 0x00000f17 / 0x00001f07 / 0x00002707; the
	// op-level copy geom carries 0x…e01f). The BLT_FUNC "go" bit 0x10 gates the op
	// as glyph-dispatch class (copy class is func 0x0000000x, no go bit).
	bool m_blt_glyph_armed; // a per-row glyph dest-arm is live (set by blt_geom_w)
	// CHANGE 1 (geomwr-analysis.md): a per-row glyph arm paints only `words` word(s)
	// (the geom (words-1) field), NOT every 0x2e trigger until the next arm. Without
	// this, a words=1 arm stamped its [start,end] lane clip onto ~16 consecutive
	// words = the fixed vertical stripe. m_blt_glyph_words is the arm's word budget;
	// m_blt_glyph_written counts triggers painted since the arm; when they reach the
	// budget the arm DISARMS so later triggers fall through to the normal path.
	u32  m_blt_glyph_words;   // words-per-row budget from the current glyph arm
	u32  m_blt_glyph_written; // glyph word-writes emitted since the current arm

	// 1bpp COLOUR-EXPAND glyph op (BLT_FUNC bit 0x20, e.g. 0x00010033 from the glyph run
	// walker FUN_04135e50). Verified pixel-exact on a real NCD 19c with the guest debug
	// stub (ncd-88k-xterm/gdbstub/NOTES.md "Glyph-run colour-expand model"):
	//   BLT_GEOM bits 16..23 = funnel shift; the 0x20 source window streams 1bpp font
	//   rows (one 32-bit word per row); each row's bits are the top 32 bits of
	//   (prev_word:cur_word) << shift; dest 0x2e word j of the row expands bits
	//   31-4j..28-4j to 4 pixels (MSB = leftmost); set bit -> fg (BLT_FUNC bits 16..23)
	//   through the planemask, clear bit -> destination unchanged (transparent).
	bool m_blt_cexp;       // colour-expand op armed (BLT_FUNC bit 0x20 at the GEOM write)
	bool m_blt_cexp_cand;  // go-bit op that becomes colour-expand at its first source read

	// COPY class (no go bit, source streamed: CopyArea FUN_04128000, FUNC 3/7/c). Per row the
	// engine reads words+1 source words, then writes `words` dest words; dest word j = top 32
	// bits of (s[j]:s[j+1]) << (BLT_GEOM bits 16..23), first/last word clipped to the GEOM
	// lanes, combined with the destination by the X11 rop in BLT_FUNC bits 0..3. Needed for
	// the cfb tile-doubling copies (GEOM 00000f1f, 00101f0f, 00001f1f, ...) seen on hardware;
	// with shift 0 it is the old dest[i]=source[i-1] verbatim copy.
	static constexpr unsigned CPY_Q = 16;
	u32  m_cpy_q[CPY_Q];
	void cpy_row_reset() { m_cpy_rowj = 0; m_cpy_row_dest = m_cpy_marked = m_cpy_w0_prov = false; m_cpy_mark_lo = m_cpy_mark_hi = 0; }
	u32  m_cpy_n;          // source words queued for the current row
	u32  m_cpy_j;          // dest words written in the current row
	bool m_cpy_after_dest; // a dest write happened since the last source read (row boundary)
	bool m_cpy_consumed;   // a dest write used the queued source row (new source reads replace it)
	// row-relative edge state for the copy class. The wide copy loop (0x04128950) works in
	// chunks of <= 8 words that each restart the source queue, so the chunk word index
	// m_cpy_j cannot drive the edge clip. Rows are delimited by NARROW (byte/half) 0x36
	// accesses: one on the first word before the row's dest writes, and on the last word
	// (before the dest writes for rows <= 8 words, right before the final write otherwise).
	u32  m_cpy_rowj;       // dest words written in the current row
	bool m_cpy_row_dest;   // a dest write happened since the row was opened
	bool m_cpy_marked;     // narrow markers seen in this row
	u32  m_cpy_mark_lo, m_cpy_mark_hi; // their word offsets
	u32  m_cpy_last_off;   // byte offset of the last dest word written
	bool m_cpy_w0_prov;    // word 0 was end-clipped provisionally (1-word GEOM field)
	bool m_cpy_w0_ram;
	u32  m_cpy_w0_off, m_cpy_w0_dst, m_cpy_w0_res, m_cpy_w0_lanes;
	// FILL edge markers (source-less ops): per row the fill blocks make narrow 0x36 accesses at
	// the row's first and last word (ld.h for a 1-word row, ld.b + ld.b otherwise), then write
	// first word, last word, middle words through 0x2e. The 0x36 accesses write nothing; the
	// marked first/last words are clipped to the GEOM start/end lanes. Real-NCD screen
	// comparison: 2-pixel bevel lines and mitred corners only come out right this way.
	u32  m_fill_mark_lo, m_fill_mark_hi;
	bool m_fill_marked, m_fill_after_write;
	u32  m_cexp_prev;      // previous 0x20 source word (funnel high half)
	u32  m_cexp_cur;       // most recent 0x20 source word (funnel low half)
	u32  m_cexp_word;      // dest word index within the current row (reset on each source read)
	// Row-edge markers of the colour-expand ops. The stipple walker (0x04134f20) makes narrow
	// 0x36/0x30 loads before a row's dest loads: ld.b +3 on the row's first word, ld.b +2 on
	// its last word, ld.h +2 on a 1-word row. Rows wider than 8 words go in 8-word chunks that
	// each restart the source pair, so the chunk word index cannot place the edge clips: once
	// an op has made a marker, only the marked words are clipped. Ops without markers (glyph
	// run, icon engine) keep the GEOM-words-field clip.
	bool m_cexp_marks_op;  // a narrow marker was seen since the GEOM write
	bool m_cexp_start_marked, m_cexp_end_marked; // markers seen for the current row / chunk
	u32  m_cexp_start_off, m_cexp_end_off;       // their word offsets

	// Per-op classification derived once from the BLT_FUNC arm (0x01c40000 write).
	// The NCD X server drives THREE distinct engines through these windows: a
	// solid-color FILL (Ghidra FUN_0412ccd0->FUN_0412cb00->FUN_0412c900, arm PC
	// 0412CDE8), the CopyArea pixel-stream copy (FUN_04128000, arm PC 04128140), and
	// the glyph engine (04135xxx). The FILL writes a CONSTANT replicated foreground
	// word and reads ZERO pixel source - the handful of 0x20 reads it issues are its
	// X11 rectangle-DESCRIPTOR list, not pixels. The discriminator is the BLT_FUNC
	// value itself, armed once per op: a FILL arms with FUNC = fg*0x10100 + (rop+0x10),
	// i.e. bit 4 (the +0x10 marker) SET and the fg byte replicated into BOTH bits 8..15
	// AND bits 16..23 (observed 0x00c0c010 / 0x00101010 / 0x00606010 / 0x00020213). A
	// CopyArea arms with a bare X11 GXfunction in the low nibble, bit 4 CLEAR and no
	// replicated fg (observed 0x00000003 / 0x00000007 / 0x0000000c). Classifying from
	// this once-per-op signal lets a FILL paint its constant fg while CopyArea keeps the
	// one-stage source delay. See .agents/tasks/ncd19c-blitter-tile-fill-report.md.
	//
	// CONSTANT-FILL vs SOURCE-STREAMING is classified DYNAMICALLY by whether the op
	// streams a pixel source, NOT by the arming PC. The general image/fill engine
	// FUN_0412ccd0 (arm PC 0x0412cde8) has TWO inner paths - a constant fast-fill AND
	// a source-streamed ImageText/glyph copy - and BOTH arm BLT_FUNC from that same PC,
	// so a PC check misclassifies the glyph path as a fill (every column painted solid
	// fg = the on-screen comb). The hardware-faithful rule: a dest write rop-combines
	// whatever the source register last latched, and uses the constant foreground ONLY
	// when NO source word has been latched for this op. A true solid fill issues no
	// 0x20/0x26 reads, so m_blt_src_seen stays false and the write falls back to
	// fg_word (preserving the correct solid backgrounds); a glyph/image/copy op streams
	// source, so m_blt_src_seen is true and the write consumes the streamed pixels. See
	// .agents/tasks/ncd19c-glyph-engine-report.md section 7 Part B option 1.
	bool m_blt_src_seen; // true once any 0x20/0x26 source read has occurred for the current op
	u32 m_blt_arm_pc;    // PC that armed the current op's BLT_FUNC (diagnostics only)
	// Source-fetch pipeline. GROUND TRUTH from bare-metal probes on real NCD 19c
	// hardware (see ncd-88k-xterm/probe/blitter-pipeline-finding.md): the blitter's
	// source fetch is pipelined one stage deep. A source-window read (0x20/0x26)
	// enqueues a word; a dest write (0x2e/0x36) consumes the word at the FRONT of
	// the queue (the one latched on the PRIOR source read), i.e. dest[i] =
	// source[i-1]. The X server primes the pipeline with one extra source read per
	// run (N+1 reads for N writes), so dest[i] = source[i] on real hardware. Our
	// old model used the just-read word immediately (dest[i] = source[i]), which is
	// one word AHEAD of the hardware - the exact off-by-one that garbled the cursor
	// and the dialog/menu glyph text. Model it as a small FIFO: push on source
	// read, pop-front on dest write.
	// The hardware source register is ONE stage deep (not a queue): a source read
	// latches a new word into "cur" and shifts the old "cur" into "prev"; a
	// source-consuming dest write uses "prev" (= source[i-1]) and, if no newer read
	// has arrived, HOLDS that value (the latch retains its content - it does NOT
	// clear to the foreground pixel). Only source-less rops (GXclear/GXset, or a
	// solid fg fill that issues no source read) use the fg word. The latch is NOT
	// flushed on a BLT_GEOM re-arm: the X server re-arms geom per scanline between
	// the source reads and the dest writes, so flushing there would discard a
	// legitimately latched word. See .agents/tasks/ncd19c-glyph-fifo-balance-report.md
	// and ncd-88k-xterm/probe/blitter-pipeline-finding.md.
	//
	// SMALL ORDERED SOURCE FIFO (replaces the old cur/prev two-latch model). The X
	// server bursts a run of source reads up front and then drains a long run of
	// dest writes with no interleaved reads (glyph/stipple ops), so a one-deep latch
	// freezes on a single stale word and tiles it across the whole run (the on-screen
	// comb/hatch). Buffer reads in ISSUE ORDER and pop the OLDEST word per
	// source-using dest write. The hardware one-stage delay (dest[i]=source[i-1]) is
	// honoured by the X server's N+1 priming read sitting at the head of the queue,
	// NOT by limiting the depth to one. The largest observed real burst was tiny (8
	// reads); 16 entries is ample and matches the shallow hardware source-latch chain,
	// which is overwritten by each run's leading reads and never accumulates.
	static constexpr unsigned BLT_SRC_Q = 16;
	u32 m_blt_src_q[BLT_SRC_Q]; // ordered ring of buffered source reads
	unsigned m_blt_src_q_head;  // next pop index (free-running counter, index = % BLT_SRC_Q)
	unsigned m_blt_src_q_tail;  // next push index (free-running counter); count = tail - head
	u32 m_blt_src;        // the word actually used by the last dest write (diagnostics)
	bool m_blt_src_valid; // at least one real source word has been delivered to a write
	u32 m_blt_src_last;   // last popped word, held on an empty queue (source reg retains value)
	bool m_blt_prev_was_dest; // retained for save-state compatibility; reset per op in
	                          // blt_func_w. No longer gates any FIFO drain: the op
	                          // boundary is now the BLT_FUNC arm (see
	                          // ncd19c-blitter-tile-fill-report.md), which replaced the
	                          // read-after-write drain that misfired mid-fill.

	// Monochrome (1bpp) glyph/stipple expansion state. The X server streams a
	// 1-bit-per-pixel glyph/stipple bitmap through the 0x20 window (one 32-bit
	// MSB-first word per destination row); the engine expands each set bit into a
	// full 8bpp foreground pixel on the following 0x2e/0x36 destination write(s).

	// ---- GROUND-TRUTH GLYPH/TEXT DIAGNOSTICS (instrumentation only) ----------
	// Two one-shot/bounded diagnostics for the garbled-text investigation. Neither
	// alters rendering: the dump reads m_vram read-only, and the blit trace only
	// logs the operands the existing blit path already computes.
	//
	// (1) VRAM TEXT-REGION DUMP ('textdump'): at a fixed frame, read the 8bpp pixel
	//     INDEX values m_vram actually holds over a known on-screen text strip (the
	//     top-left menu bar, always at y=0..17 / x=0..479) and print, per row, a
	//     per-index histogram plus a coarse ASCII rendering (background index ->
	//     space, everything else -> '#') so glyph shapes are directly visible. Lets
	//     us tell apart: legible glyphs in the wrong color (rop/color bug) vs.
	//     scattered pixels (placement bug) vs. a single collapsed index (expansion
	//     /rop collapse).
	void dump_text_region(u32 x0, u32 y0, u32 w, u32 h, char const *tag);
	bool m_textdump_done; // one-shot guard so the dump fires a single time

	// (2) GLYPH-BLIT TRACE ('glyphblt'): for each 0x2e/0x36 dest write landing in
	//     the menu-bar region, log the armed BLT_FUNC, plane mask, chosen source
	//     word + where it came from, validity, dst, result, mem_mask and derived
	//     x,y. A small rolling buffer records the most recent 0x20 (heap) / 0x26
	//     (VRAM) source-window reads that feed each dest write, mirroring the cursor
	//     traces.
	struct glyph_src_evt { u8 mode; offs_t off; u32 word; u64 serial; };
	static constexpr unsigned GLYPH_SRC_RING = 8;
	glyph_src_evt m_glyph_src_ring[GLYPH_SRC_RING];
	unsigned m_glyph_src_ring_pos; // next write slot (ring)
	u64 m_glyph_src_serial;        // monotonically increasing source-read serial
	u32 m_glyphblt_logs;           // count of 'glyphblt' lines emitted (cap)

	// ---- (4) BEFORE/AFTER OP-TRANSCRIPT RECORDER ('optx') --------------------
	// Capture, per blitter op (op boundary = the BLT_FUNC arm at 0x01c40000), the
	// FULL issue-order transcript of window accesses that op performs, with the
	// VRAM word BEFORE and AFTER each dest write. This is the before/after oracle
	// for the "Sort" draw: for a glyph op we can read off exactly which VRAM words
	// changed, from what to what, and compare that against the BLT_GEOM-programmed
	// (words x rows) the op armed. Gated spatially to the menu-bar band (where the
	// leftmost label "Sort" lives) and capped, so it records the first few glyph
	// ops that touch that band rather than the whole boot.
	struct op_evt
	{
		u8  kind;      // 0 = source read, 1 = dest write
		u8  mode;      // window top byte (0x20/0x26/0x2e/0x36)
		offs_t off;    // linear VRAM byte offset (dest) or heap/VRAM src offset
		u32 before;    // dest: VRAM word before the write (0 for a source read)
		u32 after;     // dest: VRAM word after the write (source word for a read)
		u32 x, y;      // derived screen x,y for a dest write
	};
	static constexpr unsigned OP_TX_MAX_EVTS = 512; // events recorded per op
	static constexpr unsigned OP_TX_MAX_OPS  = 24;  // ops transcribed total (cap)
	op_evt m_op_tx[OP_TX_MAX_EVTS];
	unsigned m_op_tx_n;          // events buffered for the current op
	u32      m_op_tx_geom;       // BLT_GEOM latched when this op first wrote/read
	u32      m_op_tx_func;       // BLT_FUNC of the current op
	u32      m_op_tx_arm_pc;     // arming PC of the current op
	bool     m_op_tx_geom_seen;  // a BLT_GEOM arm was seen during this op
	bool     m_op_tx_in_band;    // this op has touched the menu-bar band
	u32      m_op_tx_ops_done;   // ops already flushed (cap OP_TX_MAX_OPS)
	bool     m_op_tx_overflow;   // event buffer overflowed for this op
	void op_tx_reset();          // called on the BLT_FUNC arm (op boundary)
	void op_tx_flush();          // emit the transcript if it qualifies

	// ---- (5) STAGING-SOURCE CAPTURE ('stagesrc') ----------------------------
	// Validate whether the PRE-RENDERED glyph strip (the off-screen staging/backing
	// pixmap the X server copies FROM into the menu bar) already spells "Sort", i.e.
	// whether the residual illegibility is in the copy or upstream in the render.
	// The copy reads its source through the 0x26 (VRAM) window at offsets like
	// 0x1baf30, 0x1baf34, ... then +0x40 to the next row - so the staging pixmap has
	// its OWN stride (~0x40 bytes), NOT the visible 0x800 framebuffer stride, and
	// cannot be read as y*0x800+x. Instead we record the 0x26 source-read offset
	// RANGE and the inferred row stride of the FIRST sourced copy op that targets the
	// menu-bar band, then at the settled frame dump that staging region using its own
	// stride as an art map (bg->space, else '#') so the pre-rendered glyph shapes are
	// directly readable and can be compared against "Sort".
	bool   m_stagesrc_armed;     // a menu-bar-band sourced op is in progress
	bool   m_stagesrc_captured;  // base/stride have been locked from the first such op
	offs_t m_stagesrc_base;      // smallest 0x26 source offset of that op
	offs_t m_stagesrc_max;       // largest 0x26 source offset of that op
	u32    m_stagesrc_stride;    // inferred byte stride between staging rows (e.g. 0x40)
	offs_t m_stagesrc_prev_off;  // previous 0x26 read offset (to infer the stride jump)
	bool   m_stagesrc_dumped;    // one-shot guard for the settled-frame dump
	void dump_staging_source();  // settled-frame art-map dump of the staging pixmap
	// per-op accumulators for the 0x26 source-read offset range + inferred stride.
	// Reset in op_tx_reset(); locked into m_stagesrc_* on the first in-band dest
	// write of the op (so we capture the staging source of a menu-bar copy only).
	bool   m_stagesrc_op_has26;  // this op issued at least one 0x26 read
	offs_t m_stagesrc_op_min;    // smallest 0x26 off this op
	offs_t m_stagesrc_op_max;    // largest 0x26 off this op
	u32    m_stagesrc_op_stride; // inferred row stride (first forward jump > one word)
	offs_t m_stagesrc_op_prev;   // previous 0x26 off this op

	// running total of blitter dest writes to visible VRAM (diagnostic), plus the
	// value at which the last auto-snapshot fired. Used by screen_update to capture
	// the X server's chooser on CONTENT (blitter activity), not an arbitrary frame.
	u64 m_vramblt_count;
	u64 m_last_snap_blt;       // blitter-write total seen on the previous frame
	u32 m_snap_idle_frames;    // consecutive frames with no new blitter writes
	u32 m_snap_shots;          // auto-snapshots taken so far (cap)

	// (3) STROKE TRACE ('stroke') + ONE-SHOT GLYPHCELL DUMP ('glyphcell'):
	//     retargeted at the GLYPH-STROKE pass - the menu-bar dest writes whose
	//     SOURCE is a real fetched 0x20/0x26 source word (src_valid == true), NOT
	//     the fg-fallback background fill. For each such write we print the latched
	//     source word in BINARY and the result word as 4 index bytes, so the
	//     1bpp-word -> 4-dest-pixel mapping is directly visible: whether the engine
	//     copies the 1bpp word verbatim as 8bpp bytes (wrong - sparse strokes),
	//     expands bit->pixel, or the source is already 8bpp. We also report the
	//     SOURCE window (0x20 heap vs 0x26 VRAM) and the BLT_FUNC control nibble
	//     (bits 4..7) that would be the claimed 1bpp-expand signal.
	//
	//     The one-shot glyphcell dump captures ~32 consecutive blitter accesses
	//     (source reads + paired dest writes) starting at the FIRST menu-bar stroke
	//     write with a latched source, so one character cell's source->dest mapping
	//     is visible end to end.
	u32 m_stroke_logs;             // count of 'stroke' lines emitted (cap)
	bool m_glyphcell_armed;        // one-shot glyphcell capture currently recording
	bool m_glyphcell_done;         // one-shot glyphcell capture already finished
	u32 m_glyphcell_count;         // accesses logged so far in the glyphcell capture

	// ---- (6) GLYPH-DISPATCH BEFORE/AFTER TRACER ('strace' - "the S of Sort") -
	// The existing optx/glyphblt/stroke/glyphcell diagnostics SATURATE on the early
	// background FILLs and zero-staging COPYs (their 2000-op / 24-op caps fill long
	// before the real glyph-dispatch draws fire), so they never cleanly capture the
	// primitive that actually paints the 'S' in "Sort". This focused one-shot tracer
	// targets the GLYPH-DISPATCH op class SPECIFICALLY: it records ONLY dest writes
	// whose BLT_FUNC carries the 0x10 "go" bit (fg<<16|fg<<8|rop|0x10 encoding) AND
	// that land in the top menu-bar band (y < 40) where "Sort" is drawn. That gate
	// skips fills (source-less, fg in func but we still require 0x10) and copies
	// (func has no 0x10 bit) entirely, so the ring fills with the exact glyph-paint
	// primitives. For each captured op we log the dest off (x,y), BLT_FUNC + decoded
	// fg, BLT_FGCOLOR pmask, BLT_GEOM + decoded start/end lanes + in-range bytes, the
	// latched 1bpp source word from the 0x20/0x26 ring, and the VRAM word BEFORE and
	// AFTER the store. If text is still illegible after this fix, these lines give the
	// per-glyph-op before/after VRAM + registers to diagnose from a SINGLE boot.
	static constexpr unsigned STRACE_MAX = 400; // glyph-dispatch dest writes to log (cap)
	u32 m_strace_logs;             // count of 'strace' lines emitted (cap, separate from glyphblt)

	// ---- (7) "Sort" DRAW-ENGINE CALL TAP ('sortcall'/'sortglyph') -----------
	// PURE INSTRUMENTATION (no rendering change) to answer the user's question:
	// is the glyph source the "Sort" draw passes a PRE-RENDERED BITMAP or a
	// POINTER TO FONT DATA for a single character? It taps the DRAWING-ENGINE
	// call directly (NOT the high-level X11 request), per
	// .agents/tasks/sort-glyph-draw/sort-call-instrument-spec.md.
	//
	// Two CODE-space (AS_PROGRAM) READ taps fire on instruction fetch:
	//   (a) 'sortcall' at the engine entry BlitImageGlyphDispatchEngine
	//       @0x0412ccd0 - all six args are live in r2..r7 (spec sections 1,2).
	//       r2 = dest drawable, r3 = glyph-cell count, r4 = glyph-cell RECT array
	//       ptr, r7 = GC/op descriptor ptr; r5/r6 unused; r8/r9 scratch.
	//   (b) 'sortglyph' at the per-glyph-cell point @0x0412ce94 (after the row
	//       count is computed at 0412ce90) - r2 holds the computed per-cell
	//       DEST/STAGING trigger base = (fbbase|0x28000000)+y1*stride+x_word_off,
	//       r23 = current rect ptr, r25 = stride, r5 = row count (spec section 1
	//       tap #2). This is the CLOSEST per-cell "glyph source" pointer the
	//       engine ever holds - and the spec's headline finding is that it points
	//       into the DESTINATION/STAGING framebuffer window, NOT font data.
	//
	// Both gate on the "Sort" / top-left menu-bar cell (dest y1 < 40, small x1;
	// spec section 5) and are capped so they cannot flood the log. The entry PC
	// 0x0412ccd0 lives in the CODE RAM window (CODE_BASE+0x12ccd0), which
	// ncd88k_ram_device::map() re-install_ram()s on every ctrl_w remap and
	// thereby WIPES the tap - so install_sortcall_tap() is called again after
	// each remap (the wrapped ram_ctrl_w), exactly like the hwaccel/accelflag
	// data-space taps. Guest memory behind the pointers is read through the CPU
	// AS_DATA space (big-endian), per spec section 7.
	memory_passthrough_handler m_sortcall_tap;  // entry @0x0412ccd0
	memory_passthrough_handler m_sortglyph_tap; // per-cell @0x0412ce94
	void install_sortcall_tap();
	u32 m_sortcall_logs;   // 'sortcall' lines emitted (cap)
	u32 m_sortglyph_logs;  // 'sortglyph' lines emitted (cap)
	u32 m_stageprod_logs;  // 'stageprod:' lines emitted (shared CPU+blt cap)

	// 'glyphcells' — capture the fbbase of every glyph-dispatch (Sort-class) cell the
	// sortcall tap sees, then at the settled frame render each as a 1bpp bitmap
	// (stride 4 bytes, one word/row, MSB=leftmost) to PROVE the rasterized glyph and
	// read off the S-o-r-t letters directly from VRAM. One cell = one depth-1 pixmap.
	static constexpr unsigned GLYPHCELLS_MAX = 64;
	u32  m_glyphcell_fb[GLYPHCELLS_MAX]; // captured fbbase per cell (VRAM addr)
	unsigned m_glyphcell_fb_n;           // count captured
	bool m_glyphcells_dumped;            // one-shot settled-frame render guard
	void dump_glyph_cells();             // render captured cells as 1bpp art
	static constexpr unsigned SORTCALL_MAX = 32;  // entry fires to dump
	static constexpr unsigned SORTGLYPH_MAX = 64; // per-cell fires to dump
};

class ncdmcx_state : public ncd88k_base
{
public:
	ncdmcx_state(machine_config const &mconfig, device_type type, char const *tag)
		: ncd88k_base(mconfig, type, tag)
		, m_ramdac(*this, "ramdac")
		, m_monitor(*this, "MONITOR")
		, m_ramdac_view(*this, "ramdac_view")
	{
	}

	void ncdmcx(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	virtual void data_map(address_map &map) override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	void kbd_irq();
	void kbd_ctrl_w(u8 data);
	void vreg0_w(u32 data);
	void vreg2_w(u32 data);

	required_device<bt477_device> m_ramdac;
	required_ioport m_monitor;
	memory_view m_ramdac_view;

	u8 m_msk2;
	u8 m_ack;
	u8 m_vctrl;
	u8 m_mid;
};

void ncd88k_base::machine_start()
{
	save_item(NAME(m_int));
	save_item(NAME(m_msk));
	save_item(NAME(m_kbd));
	save_item(NAME(m_clk));
	save_item(NAME(m_vidid));

	save_item(NAME(m_tmr_ctrl));
	save_item(NAME(m_tmr_period));

	save_item(NAME(m_vreg));

	save_item(NAME(m_eeprom_opr));

	m_timer = timer_alloc(FUNC(ncd88k_base::timer_tick), this);
	m_eeprom_timer = timer_alloc(FUNC(ncd88k_base::eeprom_settle), this);
}

void ncd88k_state::machine_start()
{
	ncd88k_base::machine_start();

	save_item(NAME(m_blt_fg));
	save_item(NAME(m_blt_func));
	save_item(NAME(m_blt_src_seen));
	save_item(NAME(m_blt_arm_pc));
	save_item(NAME(m_blt_geom));
	save_item(NAME(m_blt_glyph_armed));
	save_item(NAME(m_blt_glyph_words));
	save_item(NAME(m_blt_glyph_written));
	save_item(NAME(m_blt_cexp));
	save_item(NAME(m_blt_cexp_cand));
	save_item(NAME(m_cpy_q));
	save_item(NAME(m_cpy_n));
	save_item(NAME(m_cpy_j));
	save_item(NAME(m_cpy_after_dest));
	save_item(NAME(m_cpy_consumed));
	save_item(NAME(m_cpy_rowj));
	save_item(NAME(m_cpy_row_dest));
	save_item(NAME(m_cpy_marked));
	save_item(NAME(m_cpy_mark_lo));
	save_item(NAME(m_cpy_mark_hi));
	save_item(NAME(m_cpy_last_off));
	save_item(NAME(m_cpy_w0_prov));
	save_item(NAME(m_cpy_w0_ram));
	save_item(NAME(m_cpy_w0_off));
	save_item(NAME(m_cpy_w0_dst));
	save_item(NAME(m_cpy_w0_res));
	save_item(NAME(m_cpy_w0_lanes));
	save_item(NAME(m_fill_mark_lo));
	save_item(NAME(m_fill_mark_hi));
	save_item(NAME(m_fill_marked));
	save_item(NAME(m_fill_after_write));
	save_item(NAME(m_cexp_prev));
	save_item(NAME(m_cexp_cur));
	save_item(NAME(m_cexp_word));
	save_item(NAME(m_cexp_marks_op));
	save_item(NAME(m_cexp_start_marked));
	save_item(NAME(m_cexp_end_marked));
	save_item(NAME(m_cexp_start_off));
	save_item(NAME(m_cexp_end_off));
	save_item(NAME(m_blt_src));
	save_item(NAME(m_blt_src_valid));
	save_item(NAME(m_blt_src_q));
	save_item(NAME(m_blt_src_q_head));
	save_item(NAME(m_blt_src_q_tail));
	save_item(NAME(m_blt_src_last));
	save_item(NAME(m_blt_prev_was_dest));

	// ---- DUAL-PATH VRAM WRITE WATCHPOINT install (diagnostic) ---------------
	// VRAM is reached by the CPU through AS_DATA (the same space the blitter
	// window, RAMDAC, LANCE DMA helpers and the framebuffer share live in; see
	// ncd88k_state::data_map, where 0x0e000000..0x0e1fffff .ram().share("vram")
	// and the 0x20000000 blitter window are both AS_DATA mappings). A u32 write
	// tap layered over the plain .ram() framebuffer sees every DIRECT CPU store
	// WITHOUT disturbing normal reads/writes: the tap only observes `data` (it is
	// not modified), so rendering is unchanged and the store still lands in VRAM.
	// The tap `offset` is a byte offset relative to the install base 0x0e000000,
	// i.e. a direct linear VRAM byte offset (0..0x1fffff), matching blt_window_r.
	m_vram_watch_rowcount = std::make_unique<u32[]>(1024);
	m_vram_watch_tap = m_cpu->space(AS_DATA).install_write_tap(
			0x0e00'0000, 0x0e1f'ffff, "vram_cpu_watch",
			[this](offs_t offset, u32 &data, u32 mem_mask)
			{
				vram_cpu_watch(offset, data, mem_mask);
			});

	// ---- RAMDAC / Bt458 CLUT PALETTE-WRITE TAP ('clutwrite') (diagnostic) ---
	// Observe every CPU store that reaches the Bt458 register window
	// 0x01400000..0x0140001f (the two .m(bt458_device::map) byte-lane aliases in
	// data_map). `data` is NEVER modified, so the store is delivered to the
	// device unchanged and the Bt458 protocol/auto-increment is untouched.
	//
	// `offset` is the byte offset relative to the install base 0x01400000. The
	// Bt458 register decoded by (offset>>2) is: 0=address, 1=palette-data,
	// 2=register (read-mask/blink/command/control), 3=overlay; the top-lane alias
	// places these at 0x..00/04/08/0c, the low-lane alias at 0x..03/07/0b/0f. The
	// DECISIVE
	// field is mem_mask: a single active byte lane (0xff000000 OR 0x000000ff) is
	// a clean single-alias write; any multi-lane store (notably 0xffffffff) fires
	// BOTH aliases and double-delivers to the device (the dual-alias hazard, Q2).
	// Capped so a legitimate 256*3-entry CLUT reload cannot flood the log.
	m_clut_watch_tap = m_cpu->space(AS_DATA).install_write_tap(
			0x0140'0000, 0x0140'001f, "clut_write_watch",
			[this](offs_t offset, u32 &data, u32 mem_mask)
			{
				if (m_clut_write_logs < 4096)
				{
					++m_clut_write_logs;
					unsigned const reg = (offset >> 2) & 3;      // Bt458 map: 0=addr 1=palette 2=register 3=overlay
					char const *lane =
						(mem_mask == 0xff00'0000u) ? "TOP(be-hi,clean)" :
						(mem_mask == 0x0000'00ffu) ? "LOW(be-lo,clean)" :
						(mem_mask == 0xffff'ffffu) ? "WORD(ALL-LANES:DOUBLE-WRITE-HAZARD)" :
						"MULTI-LANE(hazard?)";
					LOG("clutwrite: frame=%llu off=0x%02x reg=%u(%s) data=0x%08x mem_mask=0x%08x lane=%s pc=0x%08x\n",
						(unsigned long long)m_screen->frame_number(),
						(unsigned)offset, reg,
						(reg == 0) ? "addr" : (reg == 1) ? "palette" : (reg == 2) ? "register" : "overlay",
						data, mem_mask, lane, m_cpu->pcbase());
				}
			});

	// ---- EXPERIMENT: FORCE SOFTWARE (CPU) RENDERING install -----------------
	// Only wire anything up when the HWACCEL config port selects the "force
	// software" setting; otherwise behaviour is byte-identical to before.
	//
	// Mechanism: a WRITE TAP on CPU AS_DATA covering the single board-param word
	// at 0x08000188 (== ncd88k_ram_device::DATA_BASE + 0x188). A MAME write tap
	// receives `data` by reference and the dispatcher stores the (possibly
	// modified) `data` to the backing RAM afterwards (see
	// src/emu/emumem_het.cpp handler_entry_write_tap::write, which calls
	// m_tap(offset, data, mem_mask) then m_next->write(offset, data, ...)). So
	// clearing the 0x188 byte lane in `data` here makes the ROM's
	// PowerOnSelfTest memcpy(&DAT_08000000,&DAT_04002000,0x1cf0) land a 0 at
	// 0x08000188, and every subsequent CPU READ of that byte returns 0. A read
	// tap is NOT needed because the write tap can alter the value actually
	// stored. Only the 0x188 lane is masked; neighbouring bytes (0x189 second
	// probe flag, 0x194 monitor id, geometry) pass through UNCHANGED so the
	// machine still detects geometry/keyboard correctly.
	// Install the force-software-render tap now AND after every RAM remap (see
	// install_hwaccel_tap / the wrapped ctrl_w). Installing a tap does not read a
	// port (reading a port at init is illegal); the config port is read inside the
	// callback at run time. With the default setting the callback is a no-op.
	install_hwaccel_tap();
	install_accelflag_tap();

	// ---- "Sort" DRAW-ENGINE CALL TAP install ('sortcall'/'sortglyph') -------
	// Instrument the glyph drawing engine entry + per-cell point. Like the
	// hwaccel/accelflag taps this must be re-installed after every RAM-controller
	// remap, because the engine lives in the CODE RAM window that ctrl_w wipes
	// (see install_sortcall_tap and the wrapped ram_ctrl_w).
	install_sortcall_tap();
}

void ncd88k_state::install_hwaccel_tap()
{
	// EXPERIMENT: force the Xncd19c server into pure-CPU/software rendering by
	// making the firmware board-param accel byte at 0x08000188 read 0 when the
	// HWACCEL config port is set to "Force software rendering". The byte lives in
	// the data-RAM window, which ncd88k_ram_device::map() re-install_ram()s on
	// every control-register write, wiping any tap - so this is called again after
	// each ctrl_w remap. Guarded by the toggle at run time inside the callback;
	// default = inert (identical to normal behaviour).
	offs_t const param_byte = ncd88k_ram_device::DATA_BASE + 0x188; // 0x08000188
	offs_t const tap_base = param_byte & ~offs_t(3);                // word-aligned
	unsigned const target_lane = param_byte - tap_base;            // 0 (word-aligned)
	// AS_DATA is big-endian: lowest address = most significant lane. lane 0 -> 0xff000000.
	u32 const lane_mask = 0xffu << ((3 - target_lane) * 8);
	m_hwaccel_tap.remove();
	m_hwaccel_tap = m_cpu->space(AS_DATA).install_write_tap(
			tap_base, tap_base + 3, "hwaccel_force_sw",
			[this, lane_mask](offs_t offset, u32 &data, u32 mem_mask)
			{
				(void)offset;
				static unsigned s_hww = 0;
				bool const on = (m_hwaccel.read_safe(0) != 0);
				u32 const before = data;
				// Only force the accel byte to 0 when the value being written is a
				// plausible BOOLEAN accel flag (the byte == 0x01). The board-param
				// accel byte is a 0/1 flag; during POST the ROM also memory-tests
				// this region by writing patterns (0x5a5a5a5a, etc.) and reading
				// them back expecting them UNCHANGED - masking those corrupts the
				// POST memory test and hangs boot (observed). Masking only the
				// 0x01-valued write flips the real "accelerator present" flag to 0
				// while leaving every test pattern intact.
				u32 const accel_set = 0x01u << ((lane_mask == 0xff000000u) ? 24 :
					(lane_mask == 0x00ff0000u) ? 16 : (lane_mask == 0x0000ff00u) ? 8 : 0);
				if (on && (mem_mask & lane_mask) && ((before & lane_mask) == accel_set))
					data &= ~lane_mask; // accel flag == 1 in this lane -> force 0
				if (s_hww < 60)
				{
					s_hww++;
					LOG("hwaccel-w: pc=0x%08x toggle=%d mem_mask=0x%08x before=0x%08x after=0x%08x\n",
						m_cpu->pcbase(), on ? 1 : 0, mem_mask, before, data);
				}
			});
}

void ncd88k_state::install_accelflag_tap()
{
	// DIAGNOSTIC (observe-only): log every CPU write to g_blit_accel_enabled at
	// 0x080949a0. Its runtime value tells us whether NCDware enables the HW
	// accelerated blit path (!=0) or runs the pure-CPU software path (0). The word
	// is written once by init_display_mode (FUN_04021190) at X-server bring-up.
	// Read-only: data is not modified, so behaviour is byte-identical.
	offs_t const flag_word = ncd88k_ram_device::DATA_BASE + 0x949a0; // 0x080949a0
	m_accelflag_tap.remove();
	m_accelflag_tap = m_cpu->space(AS_DATA).install_write_tap(
			flag_word, flag_word + 3, "accelflag_watch",
			[this](offs_t offset, u32 &data, u32 mem_mask)
			{
				(void)offset;
				static unsigned s_afw = 0;
				if (s_afw < 40)
				{
					s_afw++;
					LOG("accelflag-w: pc=0x%08x g_blit_accel_enabled <- 0x%08x (mem_mask=0x%08x) %s\n",
						m_cpu->pcbase(), data, mem_mask,
						(data & mem_mask) ? "ACCEL PATH (!=0)" : "SOFTWARE PATH (==0)");
				}
			});
}

void ncd88k_state::install_sortcall_tap()
{
	// PURE INSTRUMENTATION: tap the glyph drawing engine to answer "pre-rendered
	// bitmap vs pointer to font data for a single character?" at the DRAWING-ENGINE
	// level (not the X11 request). See sort-call-instrument-spec.md. Both taps are
	// CODE-space (AS_PROGRAM) READ taps that fire on instruction fetch; they only
	// OBSERVE registers/guest memory and never modify the fetched opcode word, so
	// execution is byte-identical. The engine lives in the CODE RAM window that
	// ncd88k_ram_device::map() re-install_ram()s on every ctrl_w remap, so this is
	// re-called after each remap (the wrapped ram_ctrl_w).
	//
	// Entry/inner PCs are code-RAM virtual addresses (CODE_BASE=0x04000000 relative;
	// the Ghidra image bases the X-server code at 0x0412xxxx, which maps 1:1 into the
	// code window). Taps cover the 4-byte instruction word at each PC.
	static constexpr offs_t SORTCALL_ENTRY_PC  = 0x0412ccd0; // BlitImageGlyphDispatchEngine entry
	static constexpr offs_t SORTGLYPH_INNER_PC = 0x0412ce94; // per-glyph-cell point (after row count)

	m_sortcall_tap.remove();
	m_sortcall_tap = m_cpu->space(AS_PROGRAM).install_read_tap(
			SORTCALL_ENTRY_PC, SORTCALL_ENTRY_PC + 3, "sortcall",
			[this](offs_t offset, u32 &data, u32 mem_mask)
			{
				(void)offset; (void)data; (void)mem_mask;
				// Incoming m88k args (plain integer register indices; there is NO
				// M88000_R2 enum - see spec section 7).
				u32 const r2 = m_cpu->state_int(2); // param_1: DEST drawable ptr
				u32 const r3 = m_cpu->state_int(3); // param_2: glyph-cell COUNT
				u32 const r4 = m_cpu->state_int(4); // param_3: glyph-cell RECT array ptr
				u32 const r5 = m_cpu->state_int(5); // unused (caller passes 0)
				u32 const r6 = m_cpu->state_int(6); // unused (caller passes 0)
				u32 const r7 = m_cpu->state_int(7); // param_6: GC/op DESCRIPTOR ptr
				u32 const r8 = m_cpu->state_int(8); // scratch (not an arg)
				u32 const r9 = m_cpu->state_int(9); // scratch (not an arg)

				// First glyph-cell dest coords from the rect array (big-endian):
				// x1 = *(short*)(r4+0), y1 = *(short*)(r4+2). Gate on the top-left
				// menu-bar band (spec section 5): y1 < 40 and a small x1.
				address_space &data_space = m_cpu->space(AS_DATA);
				u16 const x1 = data_space.read_word(r4 + 0);
				u16 const y1 = data_space.read_word(r4 + 2);
				bool const in_band = (s16(y1) >= 0 && y1 < 40 && s16(x1) >= 0 && x1 < 512);
				if (!in_band || m_sortcall_logs >= SORTCALL_MAX)
					return;
				++m_sortcall_logs;

				// Descriptor fields at r7 (spec section 4): depth +0x04, rop +0x05,
				// pmask +0x17, fg +0x1b (all single bytes).
				u8 const depth = data_space.read_byte(r7 + 0x04);
				u8 const rop   = data_space.read_byte(r7 + 0x05);
				u8 const pmask = data_space.read_byte(r7 + 0x17);
				u8 const fg    = data_space.read_byte(r7 + 0x1b);

				// THE "glyph source" question: the engine holds NO font/bitmap
				// source pointer as a parameter (spec section 0/4). The closest
				// candidate pointers are the DEST drawable (r2) and the RECT array
				// (r4). Dump the first 16 bytes behind BOTH so the capture settles
				// what each points at: a font/bitmap would show glyph/bitmap bytes;
				// the dest drawable shows an X11 Drawable struct (fb base at +0x20,
				// stride at +0x1c), confirming the source is the dest-frame window,
				// not font data.
				u32 const draw0 = data_space.read_dword(r2 + 0);
				u32 const draw4 = data_space.read_dword(r2 + 4);
				u32 const draw8 = data_space.read_dword(r2 + 8);
				u32 const drawc = data_space.read_dword(r2 + 12);
				u32 const draw_fbbase = data_space.read_dword(r2 + 0x20); // dest framebuffer base (pixmap-direct)
				u32 const draw_stride = data_space.read_dword(r2 + 0x1c); // dest stride (pixmap-direct)

				u32 const rect0 = data_space.read_dword(r4 + 0);
				u32 const rect4 = data_space.read_dword(r4 + 4);
				u32 const rect8 = data_space.read_dword(r4 + 8);
				u32 const rectc = data_space.read_dword(r4 + 12);

				LOG("sortcall: pc=0x%08x entry=0x%08x r2=0x%08x r3=0x%08x r4=0x%08x r5=0x%08x r6=0x%08x r7=0x%08x r8=0x%08x r9=0x%08x\n",
					m_cpu->pcbase(), (unsigned)SORTCALL_ENTRY_PC, r2, r3, r4, r5, r6, r7, r8, r9);
				LOG("sortcall:   decode drawable=0x%08x cellcount=%u rectarray=0x%08x gcdesc=0x%08x dest_x=%d dest_y=%d\n",
					r2, r3, r4, r7, (int)s16(x1), (int)s16(y1));
				LOG("sortcall:   descriptor[+4 depth]=%u [+5 rop]=0x%02x [+0x17 pmask]=0x%02x [+0x1b fg]=0x%02x\n",
					depth, rop, pmask, fg);
				// "GLYPH SOURCE" dumps: first 16 bytes behind the only pointer args.
				// No font-data pointer is passed to this engine (spec finding); these
				// dumps show the dest drawable struct (fb base/stride) and the clipped
				// RECT array, which is how the capture confirms source == dest-frame.
				LOG("sortcall:   src?drawable[r2] +0=0x%08x +4=0x%08x +8=0x%08x +12=0x%08x fbbase[+0x20]=0x%08x stride[+0x1c]=0x%08x\n",
					draw0, draw4, draw8, drawc, draw_fbbase, draw_stride);
				LOG("sortcall:   rectarray[r4] +0=0x%08x +4=0x%08x +8=0x%08x +12=0x%08x\n",
					rect0, rect4, rect8, rectc);

				// capture this cell's fbbase (the depth-1 glyph pixmap in VRAM) so the
				// settled-frame 'glyphcells' dump can render it as a 1bpp bitmap and we
				// can read the S-o-r-t letters straight from VRAM. Only VRAM-resident,
				// depth==1 cells (the menu-bar text), de-duplicated.
				if (depth == 1 && (draw_fbbase & 0xff000000u) == 0x0e000000u &&
					m_glyphcell_fb_n < GLYPHCELLS_MAX)
				{
					bool dup = false;
					for (unsigned k = 0; k < m_glyphcell_fb_n; k++)
						if (m_glyphcell_fb[k] == draw_fbbase) { dup = true; break; }
					if (!dup)
						m_glyphcell_fb[m_glyphcell_fb_n++] = draw_fbbase;
				}
			});

	m_sortglyph_tap.remove();
	m_sortglyph_tap = m_cpu->space(AS_PROGRAM).install_read_tap(
			SORTGLYPH_INNER_PC, SORTGLYPH_INNER_PC + 3, "sortglyph",
			[this](offs_t offset, u32 &data, u32 mem_mask)
			{
				(void)offset; (void)data; (void)mem_mask;
				// Per-glyph-cell point (spec section 1 tap #2): r2 = computed
				// DEST/STAGING trigger base = (fbbase|0x28000000)+y1*stride+x_word;
				// r23 = current rect ptr, r25 = stride, r5 = row count.
				u32 const r2  = m_cpu->state_int(2);  // per-cell dest/staging trigger base
				u32 const r5  = m_cpu->state_int(5);  // row count for this cell
				u32 const r23 = m_cpu->state_int(23); // current rect pointer
				u32 const r25 = m_cpu->state_int(25); // dest stride

				address_space &data_space = m_cpu->space(AS_DATA);
				u16 const x1 = data_space.read_word(r23 + 0);
				u16 const y1 = data_space.read_word(r23 + 2);
				u16 const x2 = data_space.read_word(r23 + 4);
				u16 const y2 = data_space.read_word(r23 + 6);
				bool const in_band = (s16(y1) >= 0 && y1 < 40 && s16(x1) >= 0 && x1 < 512);
				if (!in_band || m_sortglyph_logs >= SORTGLYPH_MAX)
					return;
				++m_sortglyph_logs;

				// The resolved per-cell "glyph source" pointer this engine holds is
				// r2 - a pointer into the DEST/STAGING framebuffer window, NOT font
				// data (spec headline finding). Dump the first 16 bytes it addresses
				// via the raw framebuffer (strip the 0x28000000 trigger-window alias)
				// so the capture shows glyph PIXEL INDICES in the staging frame (a
				// pre-rendered pixmap) rather than font/bitmap bytes.
				u32 const trigger = r2;
				// 0x2e window tag maps to VRAM base 0x0e: strip the top byte to a
				// 24-bit VRAM offset and read m_vram directly (same addressing
				// screen_update uses), rather than the old `r2 & ~0x28000000` which
				// produced the bogus 0x06xxxxxx alias that always read 0.
				u32 const off    = r2 & 0x00ffffffu;   // 24-bit VRAM byte offset
				u32 const fbaddr = 0x0e000000u | off;  // real VRAM address, for the log
				u32 const g0 = (off + 0  < 0x20'0000u) ? m_vram[(off + 0)  >> 2] : 0u;
				u32 const g4 = (off + 4  < 0x20'0000u) ? m_vram[(off + 4)  >> 2] : 0u;
				u32 const g8 = (off + 8  < 0x20'0000u) ? m_vram[(off + 8)  >> 2] : 0u;
				u32 const gc = (off + 12 < 0x20'0000u) ? m_vram[(off + 12) >> 2] : 0u;

				LOG("sortglyph: pc=0x%08x inner=0x%08x r2(trigbase)=0x%08x fbaddr=0x%08x r5(rows)=%u r23(rect)=0x%08x r25(stride)=%u cell=(%d,%d)-(%d,%d)\n",
					m_cpu->pcbase(), (unsigned)SORTGLYPH_INNER_PC, trigger, fbaddr, r5, r23, r25,
					(int)s16(x1), (int)s16(y1), (int)s16(x2), (int)s16(y2));
				LOG("sortglyph:   glyphsrc(dest-frame window)[fbaddr] +0=0x%08x +4=0x%08x +8=0x%08x +12=0x%08x\n",
					g0, g4, g8, gc);
			});
}

void ncd88k_state::machine_reset()
{
	ncd88k_base::machine_reset();

	m_blt_fg = 0;
	m_blt_func = 0;
	m_blt_src_seen = false;
	m_blt_arm_pc = 0;
	m_blt_geom = 0;
	m_blt_glyph_armed = false;
	m_blt_glyph_words = 0;
	m_blt_glyph_written = 0;
	m_blt_cexp = false;
	m_blt_cexp_cand = false;
	m_cexp_prev = m_cexp_cur = 0;
	m_cexp_word = 0;
	m_cexp_marks_op = m_cexp_start_marked = m_cexp_end_marked = false;
	m_cexp_start_off = m_cexp_end_off = 0;
	std::fill(std::begin(m_cpy_q), std::end(m_cpy_q), 0);
	m_cpy_n = m_cpy_j = 0;
	m_cpy_after_dest = false;
	m_cpy_consumed = false;
	cpy_row_reset();
	m_cpy_last_off = 0;
	m_fill_mark_lo = m_fill_mark_hi = 0;
	m_fill_marked = m_fill_after_write = false;
	m_blt_src = 0;
	m_blt_src_valid = false;
	m_blt_src_q_head = 0;
	m_blt_src_q_tail = 0;
	m_blt_src_last = 0;
	m_blt_prev_was_dest = false;
	std::fill(std::begin(m_blt_src_q), std::end(m_blt_src_q), 0u);

	// dual-path VRAM write watchpoint state
	if (m_vram_watch_rowcount)
		std::fill_n(m_vram_watch_rowcount.get(), 1024, 0u);
	m_vram_watch_refresh = 0;
	m_vram_watch_minx = m_vram_watch_maxx = 0;
	m_vram_watch_miny = m_vram_watch_maxy = 0;
	m_vram_watch_count = 0;
	m_vram_watch_from_cpu = false;
	m_vram_watch_pc0 = m_vram_watch_pc1 = 0;
	m_vram_watch_last_serial = 0;
	m_vram_watch_serial = 0;
	m_vram_watch_cursor_logs = 0;

	// RAMDAC / Bt458 CLUT palette-path diagnostics
	m_clut_write_logs = 0;
	m_clutdump_done = false;

	// ground-truth glyph/text diagnostics
	m_textdump_done = false;
	std::fill(std::begin(m_glyph_src_ring), std::end(m_glyph_src_ring), glyph_src_evt{});
	m_glyph_src_ring_pos = 0;
	m_glyph_src_serial = 0;
	m_glyphblt_logs = 0;
	m_vramblt_count = 0;
	m_last_snap_blt = 0;
	m_snap_idle_frames = 0;
	m_snap_shots = 0;
	m_stroke_logs = 0;
	m_glyphcell_armed = false;
	m_glyphcell_done = false;
	m_glyphcell_count = 0;
	m_strace_logs = 0;

	// "Sort" draw-engine call tap counters
	m_glyphcell_fb_n = 0;
	m_glyphcells_dumped = false;
	m_sortcall_logs = 0;
	m_sortglyph_logs = 0;
	m_stageprod_logs = 0;

	// before/after op-transcript recorder
	m_op_tx_n = 0;
	m_op_tx_geom = 0;
	m_op_tx_func = 0;
	m_op_tx_arm_pc = 0;
	m_op_tx_geom_seen = false;
	m_op_tx_in_band = false;
	m_op_tx_ops_done = 0;
	m_op_tx_overflow = false;

	// staging-source capture
	m_stagesrc_armed = false;
	m_stagesrc_captured = false;
	m_stagesrc_base = 0;
	m_stagesrc_max = 0;
	m_stagesrc_stride = 0;
	m_stagesrc_prev_off = 0;
	m_stagesrc_dumped = false;
	m_stagesrc_op_has26 = false;
	m_stagesrc_op_min = 0;
	m_stagesrc_op_max = 0;
	m_stagesrc_op_stride = 0;
	m_stagesrc_op_prev = 0;
}

void ncdmcx_state::machine_start()
{
	ncd88k_base::machine_start();

	save_item(NAME(m_msk2));
	save_item(NAME(m_ack));
	save_item(NAME(m_vctrl));
	save_item(NAME(m_mid));
}

void ncd88k_base::machine_reset()
{
	m_int = 0;
	m_msk = 0;
	m_kbd = 0;
	m_clk = 0;
	m_vidid = 0;

	m_tmr_ctrl = 0;
	m_tmr_period = 0;
	m_timer->reset();

	m_eeprom_opr = 0;

	std::ranges::fill(m_vreg, 0);
}

void ncdmcx_state::machine_reset()
{
	ncd88k_base::machine_reset();

	m_msk2 = 0;
	m_ack = 0;
	m_vctrl = 0;
	m_mid = 0;

	m_duart->ip2_w(0);
	m_ramdac_view.select(0);
}

void ncd88k_base::common(machine_config &config, u32 clock)
{
	MC88100(config, m_cpu, clock);
	m_cpu->set_addrmap(AS_PROGRAM, &ncd88k_base::code_map);
	m_cpu->set_addrmap(AS_DATA, &ncd88k_base::data_map);

	NCD88K_RAM(config, m_ram);
	m_ram->set_code_space(m_cpu, AS_PROGRAM);
	m_ram->set_data_space(m_cpu, AS_DATA);

	EEPROM_93C66_16BIT(config, m_eeprom); // CAT35C104P
	m_eeprom->do_callback().set(m_duart, FUNC(scn2681_device::ip2_w));

	AM7990(config, m_lance, 20_MHz_XTAL / 2); // 4100004
	m_lance->intr_out().set(FUNC(ncd88k_state::irq_w<2>)).invert();
	m_lance->dma_in().set([this](offs_t offset) { return m_cpu->space(AS_DATA).read_word(ncd88k_ram_device::DATA_BASE + offset); });
	m_lance->dma_out().set([this](offs_t offset, u16 data, u16 mem_mask) { m_cpu->space(AS_DATA).write_word(ncd88k_ram_device::DATA_BASE + offset, data, mem_mask); });

	SCN2681(config, m_duart, 3'686'400);
	m_duart->irq_cb().set(FUNC(ncd88k_base::irq_w<3>));
	m_duart->outport_cb().set(
		[this](u8 data)
		{
			// Latch the raw outport byte and drive the eeprom from a zero-delay
			// timer so the two back-to-back OPR writes in SetEepromLines (@0x62a0)
			// collapse into one settled CS/DI/CLK update, avoiding the spurious
			// mid-frame CS edge that reset the Microwire state machine.
			m_eeprom_opr = data;
			m_eeprom_timer->adjust(attotime::zero);
		});

	// DUART Channel A (RxDA 0x0100000c) carries the pointer: a 3-button serial mouse
	// (MS/Logitech protocol, 1200 baud 7N1), serviced by the downloaded X server, not
	// the boot ROM. Default to the driver-local relative Logitech mouse, which is the
	// stock LOGITECH_HLE_SERIAL_MOUSE protocol with a retuned PORT_SENSITIVITY for a
	// smoother host->guest feel (see ncd_mouse_device / NCD_MOUSE_SENSITIVITY). The
	// stock relative Logitech/MS mice remain selectable via -serial0.
	RS232_PORT(config, m_serial[0], default_rs232_devices, "ncd_mouse");
	m_serial[0]->option_add("ncd_mouse", NCD_SERIAL_MOUSE);
	m_serial[0]->option_add("logitech_mouse", LOGITECH_HLE_SERIAL_MOUSE);
	m_serial[0]->option_add("msft_mouse", MSFT_HLE_SERIAL_MOUSE);
	RS232_PORT(config, m_serial[1], default_rs232_devices, nullptr); // aux?

	m_duart->a_tx_cb().set(m_serial[0], FUNC(rs232_port_device::write_txd));
	m_duart->b_tx_cb().set(m_serial[1], FUNC(rs232_port_device::write_txd));
	m_serial[0]->rxd_handler().set(m_duart, FUNC(scn2681_device::rx_a_w));
	m_serial[1]->rxd_handler().set(m_duart, FUNC(scn2681_device::rx_b_w));

	// ICD2061ASC-1
	ICD2061A(config, m_gclk, 14'318'180);
	m_gclk->mclkout_changed().set(
		[this](u32 data)
		{
			LOG("mclk %d\n", data);
		});
	m_gclk->vclkout_changed().set(
		[this](u32 data)
		{
			LOG("vclk %d\n", data);
		});

	SCREEN(config, m_screen);
	m_screen->set_raw(125'000'000, 1680, 0, 1280, 1063, 0, 1024); // 74.4 kHz horizontal, 70 Hz vertical
	// Vertical-retrace interrupt (glue bit 4, the ~70 Hz clock both firmwares use).
	// Route vblank through vblank_w, which SETs bit 4 on the leading edge only and
	// relies on the firmware's ctl_w ack to clear it (latched), rather than the
	// self-clearing level that irq_w<4> would produce - see vblank_w().
	m_screen->screen_vblank().set(FUNC(ncd88k_base::vblank_w));

	AT_SSRT(config, m_kbds);
	m_kbds->clk().set(m_kbdc, FUNC(pc_kbdc_device::clock_write_from_mb));
	m_kbds->txd().set(m_kbdc, FUNC(pc_kbdc_device::data_write_from_mb));

	PC_KBDC(config, m_kbdc, pc_at_keyboards, STR_KBD_MICROSOFT_NATURAL);
	m_kbdc->out_clock_cb().set(m_kbds, FUNC(at_ssrt_device::clk_w));
	m_kbdc->out_data_cb().set(m_kbds, FUNC(at_ssrt_device::rxd_w));
}

void ncd88k_state::ncd19c(machine_config &config)
{
	common(config, 15'000'000);

	// The glue-ASIC keyboard path (at_ssrt over pc_kbdc) is correct for the 19c,
	// but every pc_at_keyboards option needs an MCU ROM that is not in the romset.
	// Default the keyboard slot to a ROM-less HLE AT keyboard so the terminal boots
	// with a working keyboard by default (no -kbdc "" required). ncdmcx is untouched
	// because this override is applied only here, not in common().
	m_kbdc->option_add("hle_at", HLE_AT_KEYBOARD);
	m_kbdc->set_default_option("hle_at");

	m_ram->slot<0>().set_ioport("J8");
	m_ram->slot<1>().set_ioport("J9");
	m_ram->slot<2>().set_ioport("J10");
	m_ram->slot<3>().set_ioport("J6");
	m_ram->slot<4>().set_ioport("J7");

	m_screen->set_screen_update(FUNC(ncd88k_state::screen_update));

	BT458(config, m_ramdac, 125'000'000);

	m_kbds->rx().set(
		[this](int state)
		{
			if (state)
				m_kbd |= 0x10;
			else
				m_kbd &= ~0x10;

			kbd_irq();
		});
	m_kbds->tx().set(
		[this](int state)
		{
			if (state)
				m_kbd |= 0x20;
			else
				m_kbd &= ~0x20;

			kbd_irq();
		});
}

void ncdmcx_state::ncdmcx(machine_config &config)
{
	common(config, (80_MHz_XTAL / 4).value());

	m_ram->slot<0>().set_ioport("J11");
	m_ram->slot<1>().set_ioport("J12");
	m_ram->slot<2>().set_constant(0x40'0000); // onboard data memory: KM44C1000CLJ-7 x8 (1024kx4 x8)
	m_ram->slot<3>().set_ioport("J10");
	m_ram->slot<4>().set_constant(0x20'0000); // onboard code memory: KM416C256AJ-7 x4 (256kx16 x4)

	m_duart->outport_cb().append(
		[this](u8 data)
		{
			// used for machine identification?
			m_duart->ip6_w(BIT(data, 0));
			m_duart->ip3_w(BIT(data, 1));
		});

	m_screen->set_screen_update(FUNC(ncdmcx_state::screen_update));

	BT477(config, m_ramdac, 125'000'000); // ATT20C497-11

	m_kbds->rx().set(
		[this](int state)
		{
			if (state)
			{
				m_kbd |= 0x40;

				kbd_irq();
			}
		});
	m_kbds->tx().set(
		[this](int state)
		{
			if (state)
			{
				m_kbd |= 0x80;

				kbd_irq();
			}
		});
}

void ncd88k_base::code_map(address_map &map)
{
	map(0x0000'0000, 0x0003'ffff).rom().region("prom", 0);

	//map(0x0400'0000, 0x07ff'ffff); // code ram: dynamically mapped
}

void ncd88k_base::data_map(address_map &map)
{
	map(0x0000'0000, 0x0003'ffff).rom().region("prom", 0);

	map(0x00c0'0000, 0x00c0'0003).rw(m_lance, FUNC(am7990_device::regs_r), FUNC(am7990_device::regs_w)).mirror(0x000fff04);
	map(0x0100'0000, 0x0100'003f).rw(m_duart, FUNC(scn2681_device::read), FUNC(scn2681_device::write)).umask32(0xff00'0000);

	map(0x0158'0001, 0x0158'0001).lw8(
		[this](u8 data)
		{
			if (BIT(m_clk ^ data, 1))
				m_gclk->data_w(BIT(data, 1));

			if (BIT(m_clk ^ data, 0))
				m_gclk->clk_w(BIT(data, 0));

			m_clk = data;
		}, "gclk_w");

	map(0x0180'0000, 0x0180'0003).lw32([this](u32 data) { LOG("kbd en 0x%x\n", data); }, "kbd_enable"); // kbd enable?

	//map(0x01cc'0000, 0x01cc'0003).w(FUNC(ncd88k_base::vreg0_w));
	map(0x01d0'0000, 0x01d0'0003).w(FUNC(ncd88k_base::vreg1_w));
	//map(0x01d4'0000, 0x01d4'0003).w(FUNC(ncd88k_base::vreg2_w));

	map(0x01d8'0000, 0x01d8'0000).lrw8(
		[this]()
		{
			return m_int;
		}, "int_r",
		[this](u8 data)
		{
			LOG("%s: msk_w 0x%02x\n", machine().describe_context(), data);

			m_msk = data;

			m_cpu->set_input_line(INPUT_LINE_IRQ0, bool(m_int & m_msk));
		}, "msk_w");
	map(0x01d8'0001, 0x01d8'0001).lrw8(
		[this]()
		{
			LOG("%s: kbd_r 0x%02x\n", machine().describe_context(), m_kbd ^ 0x10);

			return m_kbd ^ 0x10;
		}, "kbd_r",
		[this](u8 data)
		{
			// soft interrupt set/clear
			if (data & 1)
				m_int |= 0x01;
			else
				m_int &= ~0x01;

			// interval-timer (glue bit 6, 0x40) interrupt clear
			if (data & 2)
				m_int &= ~0x40;

			// periodic scheduler clock-tick (glue bit 4, 0x10) ack/clear - the X
			// server writes control bit 0x04 here after servicing the tick
			if (data & 4)
				m_int &= ~0x10;

			m_cpu->set_input_line(INPUT_LINE_IRQ0, bool(m_int & m_msk));
		}, "ctl_w");

	// different keyboard controllers based on byte at 0x800'0188 (0=NCD88K, 1=MCX)
	// cmd1 r status  1d8'0001  148'0001                             read status
	// cmd2 w ctrl    1d8'0002  148'0001  (store 0x01, store 0x80)   ack tx
	// cmd3 w         1e0'0000  148'0001  (store 0x2001, store 0x40) ack rx
	// cmd4           1d8'0003  144'0001  (store r11^1, store r11)   send byte
	// cmd5           1d8'0003  144'0001                             read byte
	// cmd6                               return r11&0x20, return r11&0x80  tx done?
	// cmd7                               test r11&0x10, test r11&0x40      rx done?
	//
	// machine type at 0x0800'0188 and 0x0800'0189: set sat 0x120f8
	// r19 & r20 evaluated starting at 0x1a00 ramdac_test()
	//
	//

	map(0x01dc'0000, 0x01dc'0001).lw16(
		[this](offs_t offset, u16 data, u16 mem_mask)
		{
			m_tmr_ctrl = data;

			timer_update();
		}, "tmr_ctrl_w");
	map(0x01dc'0002, 0x01dc'0003).lw16(
		[this](offs_t offset, u16 data, u16 mem_mask)
		{
			m_tmr_period = data;

			timer_update();
		}, "tmr_w");
	map(0x01e0'0002, 0x01e0'0003).lw16(
		[this](offs_t offset, u16 data, u16 mem_mask)
		{
			timer_update();
		}, "tmr_start_w");

	map(0x0200'0000, 0x03ff'ffff).w(m_ram, FUNC(ncd88k_ram_device::ctrl_w));

	//map(0x0400'0000, 0x07ff'ffff); // code ram: dynamically mapped
	//map(0x0800'0000, 0x0dff'ffff); // data ram: dynamically mapped
}

void ncd88k_state::data_map(address_map &map)
{
	ncd88k_base::data_map(map);

	// RAM controller: programming a control register re-runs ncd88k_ram_device::map(),
	// which install_ram()s the data/code banks and thereby WIPES any passthrough tap
	// over those regions. The hwaccel force-software tap at 0x08000188 lives inside
	// the data-RAM window, so it must be RE-INSTALLED after every ctrl_w remap or it
	// silently disappears (which is why an early machine_start-only install never
	// fired). Override the base ctrl_w mapping to re-assert the tap afterwards.
	map(0x0200'0000, 0x03ff'ffff).lw8(
		[this](offs_t offset, u8 data)
		{
			m_ram->ctrl_w(offset, data);
			install_hwaccel_tap();
			install_accelflag_tap();
			// The glyph drawing engine lives in the CODE RAM window that this
			// remap re-install_ram()s, wiping the AS_PROGRAM sortcall/sortglyph
			// read taps - re-assert them too (pure instrumentation, no-op if the
			// gate never matches).
			install_sortcall_tap();
		}, "ram_ctrl_w");

	map(0x0140'0000, 0x0140'001f).m(m_ramdac, FUNC(bt458_device::map)).umask32(0xff00'0000);
	// The Bt458 is also reachable on the big-endian low byte-lane aliases at
	// 0x01400003/7/b/f. The firmware's ProbeDacPresence (ROM @0x11d4) writes and
	// reads back the CLUT through these _be lanes to confirm the RAMDAC is present;
	// mapping the same device registers here lets that probe round-trip as on real
	// hardware. The 4 device registers are at device_base + 0/4/8/C with a 4-byte
	// stride, so both lanes auto-increment the address/palette registers identically.
	map(0x0140'0000, 0x0140'001f).m(m_ramdac, FUNC(bt458_device::map)).umask32(0x0000'00ff);

	// 0x01d8'0001: override the base-class kbd_r/ctl_w handler so that bit 7 becomes
	// a read/writable latch. DetectColorVsGreyscale (ROM @0x7d2c) sets bit 7, reads it
	// back as set, clears it and reads it back as clear to decide COLOR (result 1) vs
	// GREYSCALE (result 2); the 19c is a color board, so bit 7 must track writes. The
	// ctl_w side effects on bits 0-2 and the kbd_r value are preserved unchanged.
	map(0x01d8'0001, 0x01d8'0001).lrw8(
		[this]()
		{
			return (m_kbd ^ 0x10) | (m_vidid & 0x80);
		}, "kbd_vidid_r",
		[this](u8 data)
		{
			// soft interrupt set/clear
			if (data & 1)
				m_int |= 0x01;
			else
				m_int &= ~0x01;

			// interval-timer (glue bit 6, 0x40) interrupt clear
			if (data & 2)
				m_int &= ~0x40;

			// periodic scheduler clock-tick (glue bit 4, 0x10) ack/clear - the X
			// server writes control bit 0x04 here after servicing the tick
			if (data & 4)
				m_int &= ~0x10;

			m_cpu->set_input_line(INPUT_LINE_IRQ0, bool(m_int & m_msk));

			// video board id presence latch (color-vs-greyscale probe)
			m_vidid = data & 0x80;
		}, "ctl_vidid_w");

	map(0x01d8'0002, 0x01d8'0002).lw8(
		[this](u8 data)
		{
			if (data == 0x01)
			{
				m_kbd &= ~0x20;

				kbd_irq();
			}
		}, "kbd_tx_ack");
	map(0x01d8'0003, 0x01d8'0003).r(m_kbds, FUNC(at_ssrt_device::data_r));
	map(0x01d8'0003, 0x01d8'0003).lw8([this](u8 data) { m_kbds->data_w(data ^ 1); }, "kbd_data_w");

	map(0x01e0'0000, 0x01e0'0001).lw16(
		[this](offs_t offset, u16 data, u16 mem_mask)
		{
			if (data == 0x2001)
			{
				m_kbd &= ~0x10;

				kbd_irq();
			}
		}, "kbd_rx_ack");

	// NCD19c hardware 2-D blitter control registers (write-only, big-endian).
	// These three latches are set by the X server before each drawing op; the op
	// itself is executed by the read-triggered VRAM window below. 0x01cc'0000 is
	// CRTC video timing (boot-only) and is deliberately left unmapped here.
	map(0x01c0'0000, 0x01c0'0003).lw32(
		[this](u32 data)
		{
			m_blt_fg = data; // plane/write mask (GC planemask byte x4), not fill color
			LOG("%s: blt_pmask 0x%08x\n", machine().describe_context(), data);
		}, "blt_pmask_w");
	map(0x01c4'0000, 0x01c4'0003).lw32(
		[this](u32 data)
		{
			m_blt_func = data;

			// Do NOT classify FILL vs GLYPH/COPY from the arming PC. The general
			// image/fill engine FUN_0412ccd0 arms BLT_FUNC from a single PC (0412CDE8)
			// for BOTH its constant fast-fill path AND its source-streamed ImageText/
			// glyph copy path, so a PC check collapses the two and paints every glyph
			// column solid fg (the comb). Instead classify "constant fill" DYNAMICALLY:
			// a dest write uses the constant foreground only if NO 0x20/0x26 source read
			// has occurred for this op (m_blt_src_seen == false). A true solid fill
			// streams no source, so it falls back to fg_word; a glyph/image/copy op
			// streams source, so it consumes the streamed pixels. Reset that per-op flag
			// here on every arm. See ncd19c-glyph-engine-report.md section 7 Part B.
			m_blt_src_seen = false;

			// Capture the arming PC for diagnostics only (logged on glyph writes so a
			// trace shows which engine armed each op without a CPU-log cross-reference).
			m_blt_arm_pc = m_cpu->pcbase();

			// This FUNC write is the real per-op boundary (replacing the read-after-write
			// drain that misfired mid-fill). Reset the source pipeline so no word from the
			// previous op survives into this one.
			m_blt_src_q_head = m_blt_src_q_tail;
			m_blt_src_valid = false;
			m_blt_prev_was_dest = false;

			// A new op clears any per-row glyph dest-arm left over from the prior op.
			// The per-row arm is (re)asserted by each glyph-dispatch BLT_GEOM store.
			m_blt_glyph_armed = false;
			m_blt_cexp = false;
			m_blt_cexp_cand = false;
			m_cpy_n = m_cpy_j = 0;
			m_cpy_after_dest = false;
			m_cpy_consumed = false;
			m_fill_marked = m_fill_after_write = false;
			cpy_row_reset();

			// before/after op-transcript recorder: the FUNC arm is the op boundary.
			// Flush the previous op's transcript and begin a fresh recording.
			op_tx_reset();

			LOG("%s: blt_func 0x%08x arm_pc=0x%08x\n", machine().describe_context(), data,
				m_blt_arm_pc);
		}, "blt_func_w");
	map(0x01c8'0000, 0x01c8'0003).lw32(
		[this](u32 data)
		{
			m_blt_geom = data; // arms the op.

			// 1bpp colour-expand glyph op: armed per glyph by this GEOM write when the
			// current BLT_FUNC has bit 0x20 set (only the glyph run walker uses it). The
			// source pipeline restarts: the engine primes with one 0x20 read right after.
			// Also the glyph/stipple walker (FUN_04134f20) and any other go-bit (0x10) op that
			// streams a 1bpp source: same engine, OPAQUE when bit 0x20 is clear (hardware op
			// capture: FUNC 0x00080813 wrote bg=fg=8 over mixed source bits, clipped to the
			// GEOM lanes). Such an op becomes colour-expand at its first 0x20/0x26 source read
			// after this GEOM write (m_blt_cexp_cand), so source-less fills keep their own
			// path. Deliberately NOT keyed on the store PC: under a debug-stub logpoint the
			// store executes out of line at a stub address.
			m_blt_cexp = (m_blt_func & 0x20) != 0;
			m_blt_cexp_cand = (m_blt_func & 0x10) != 0;
			// The second tile engine (rows armed per row by the GEOM store at 0x04132aa8, dest
			// loop 0x04132b78) reads the row's source words BEFORE that row's GEOM store; keep
			// a queued but not yet consumed source row (window-manager title-button icons).
			if (m_cpy_consumed || m_cpy_after_dest)
				m_cpy_n = 0;
			m_cpy_j = 0;
			m_cpy_consumed = false;
			m_cpy_after_dest = false;
			m_fill_marked = m_fill_after_write = false;
			cpy_row_reset();
			m_cexp_prev = m_cexp_cur = 0;
			m_cexp_word = 0;
			m_cexp_marks_op = m_cexp_start_marked = m_cexp_end_marked = false;
			// PER-ROW source-FIFO flush. MEASURED ROOT CAUSE (see
			// .agents/tasks/sort-glyph-draw/beforeafter-oracle.md, op #10): the X
			// server arms BLT_FUNC (0x01c40000) ONCE per drawable op, then loops over
			// scanlines re-arming BLT_GEOM (0x01c80000) per row - between that row's
			// source reads (0x20/0x26) and dest writes (0x2e/0x36). Treating the FUNC
			// arm as the whole-op boundary drained a single flat FIFO across ALL rows'
			// writes: the queue held ~one row then UNDERRAN, and every later dest write
			// popped EMPTY and re-wrote the held/last word - the repeated-word smear
			// stacked vertically = the comb that makes text illegible.
			// Fix: the BLT_GEOM arm is the PER-ROW boundary for sourced ops. Flush the
			// source queue here (head = tail) so each row starts empty and refills from
			// that row's reads, pairing writes 1:1 with reads within the row. Drive this
			// off the GEOM write EVENT (this lambda firing), NOT the decoded rows/words
			// field - that field reads 0 on the small copy ops (oracle caveat). The FUNC
			// arm stays the per-OP boundary that resets m_blt_src_seen (unchanged).
			m_blt_src_q_head = m_blt_src_q_tail;
			m_blt_src_valid = false; // per-row scope for the "src came from a real fetch" flag

			// ---- PER-ROW GLYPH DEST-ARM DETECTION (geom-store-write-spec.md) ----
			// Decide whether THIS BLT_GEOM store is a per-row glyph dest-arm (which
			// the following 0x2e/0x28 read-trigger must paint as a lane-clipped
			// fg/pmask glyph word) versus the op-level COPY geom program (which just
			// bounds a verbatim source copy and must NOT trigger a glyph write).
			//
			// PRIMARY discriminator (spec section 2(c), unambiguous): the per-row
			// glyph dest-arm store is issued ONLY from the glyph-dispatch per-row
			// block bodies. The transparent blocks (1..8-word) live at 0x0412d560+
			// (store PCs 0x0412d568 / d594 / d5cc / d60c and the 5..8-word blocks up
			// to ~0x0412d760); the opaque blocks at 0x0412cee8+ (store PCs 0x0412cef0
			// and up through ~0x0412d100). Both the FILL fast-path and the op-level
			// COPY geom program (FUN_04127ee0 @~0x04128164) store BLT_GEOM from PCs
			// OUTSIDE these two windows, so keying on the store PC cleanly separates a
			// per-row glyph dest-arm from a fill/copy geom program and avoids the
			// value-layout collision where a full-width single-word FILL geom
			// (0x00001f1f) looks like a per-row arm.
			u32 const geom_pc = m_cpu->pcbase();
			bool const pc_opaque = (geom_pc >= 0x0412cee0u && geom_pc < 0x0412d100u);
			bool const pc_transp = (geom_pc >= 0x0412d540u && geom_pc < 0x0412d780u);
			bool const pc_glyph_block = pc_opaque || pc_transp;

			// SECONDARY (corroborating) value-layout check (spec section 2(c)):
			//   - BLT_FUNC "go" bit 0x10 set  => glyph-dispatch op class;
			//   - high half (bits 16+) == 0   => a single-row per-row arm (the
			//     op-level glyph/copy geom carries a nonzero rows/shift field up top);
			//   - (words-1) field bits 15..13 != 0x7 (low half is NOT the saturated
			//     0xe000 op-level pattern the copy dispatcher programs).
			// Observed per-row glyph arms: 0x00000f17 / 0x00001f07 / 0x00002707.
			bool const func_go        = (m_blt_func & 0x10) != 0;
			bool const high_half_zero = (data >> 16) == 0;
			bool const not_oplevel    = ((data >> 13) & 0x7) != 0x7;
			if (pc_glyph_block && func_go && high_half_zero && not_oplevel)
			{
				// Arm the row: the next 0x2e/0x28 word read-trigger(s) will clock the
				// lane-clipped glyph write at the trigger EA (the real dest cursor).
				// CHANGE 1: the arm paints only `words` word(s); set the budget and
				// reset the per-arm write counter so the clip does not bleed onto every
				// subsequent trigger (which produced the fixed vertical stripe).
				m_blt_glyph_armed = true;
				m_blt_glyph_words = ((data >> 13) & 0x7) + 1;
				m_blt_glyph_written = 0;

				u32 const g_start = 0x1fu - (data & 0x1f);
				u32 const g_end   = (data >> 8) & 0x1f;
				u32 const g_words = ((data >> 13) & 0x7) + 1;
				u32 const g_fg    = (m_blt_func >> 8) & 0xff;
				LOG("geomwr-arm: pc=0x%08x geom=0x%08x start=%u end=%u words=%u func=0x%08x fg=0x%02x pmask=0x%02x\n",
					geom_pc, data, g_start, g_end, g_words, m_blt_func, g_fg, m_blt_fg & 0xff);
			}
			else
			{
				m_blt_glyph_armed = false;
			}

			// before/after recorder: capture the geom this op armed (first arm wins,
			// so the transcript reports the geometry that bounds the following row).
			if (!m_op_tx_geom_seen)
			{
				m_op_tx_geom = data;
				m_op_tx_geom_seen = true;
			}
			LOG("%s: blt_geom 0x%08x\n", machine().describe_context(), data);
		}, "blt_geom_w");

	map(0x0e00'0000, 0x0e1f'ffff).ram().share("vram");

	// NCD19c blitter read-trigger window. The top address byte selects the mode
	// (0x2E rop r-m-w, 0x20 source fetch, 0x26 dest read-back, 0x36 half-word);
	// the low 24 bits are a direct linear VRAM byte offset. Each read executes the
	// armed op synchronously and returns 0. See blt_window_r.
	map(0x2000'0000, 0x3fff'ffff).lr32(NAME([this](offs_t offset, u32 mem_mask) { return blt_window_r(offset, mem_mask); }));
}

void ncdmcx_state::data_map(address_map &map)
{
	ncd88k_base::data_map(map);

	map(0x0140'0000, 0x0140'001f).view(m_ramdac_view);
	m_ramdac_view[0](0x0140'0000, 0x0140'001f).rw(m_ramdac, FUNC(bt477_device::read), FUNC(bt477_device::write)).umask32(0x0000'00ff);

	map(0x0144'0000, 0x0144'0000).lrw8(
		[this]()
		{
			return BIT(m_mid, 0, 3) << 4;
		}, "mid_210_r",
		[this](u8 data)
		{
			LOG("vctrl_w 0x%02x (%s)\n", data, machine().describe_context());

			if (BIT(data, 7))
				m_ramdac_view.disable();
			else
				m_ramdac_view.select(0);

			m_vctrl = data;
		}, "vctrl_w");

	map(0x0144'0001, 0x0144'0001).rw(m_kbds, FUNC(at_ssrt_device::data_r), FUNC(at_ssrt_device::data_w));

	map(0x0148'0000, 0x0148'0000).lr8([this]() { return (m_kbd & 0xc0) ? 0x01 : 0x00; }, "kbd_int_r");

	map(0x0148'0001, 0x0148'0001).lr8([this]() { return m_kbd; }, "kbd_stat_r");
	map(0x0148'0001, 0x0148'0001).w(FUNC(ncdmcx_state::kbd_ctrl_w));

	// second interrupt mask: gates the sources reported in the summary
	// byte at 0x01480000 (bit 0 = keyboard) onto interrupt 7
	map(0x014c'0000, 0x014c'0000).lrw8(
		[this]()
		{
			return m_msk2;
		}, "msk2_r",
		[this](u8 data)
		{
			m_msk2 = data;

			kbd_irq();
		}, "msk2_w");

	// 0x0168'0000: write 0x0003, wait vsync interrupt?

	map(0x01cc'0000, 0x01cc'0003).w(FUNC(ncdmcx_state::vreg0_w));
	map(0x01d4'0000, 0x01d4'0003).w(FUNC(ncdmcx_state::vreg2_w));

	map(0x01d8'0001, 0x01d8'0001).lrw8(
		[this]()
		{
			return m_ack;
		}, "ack_r",
		[this](u8 data)
		{
			// soft interrupt set/clear
			if (data & 1)
				m_int |= 0x01;
			else
				m_int &= ~0x01;

			// interval-timer (glue bit 6, 0x40) interrupt clear
			if (data & 2)
				m_int &= ~0x40;

			// periodic scheduler clock-tick (glue bit 4, 0x10) ack/clear - the X
			// server writes control bit 0x04 here after servicing the tick
			if (data & 4)
				m_int &= ~0x10;

			m_cpu->set_input_line(INPUT_LINE_IRQ0, bool(m_int & m_msk));

			m_ack = data;
		}, "ctl_w");
	map(0x01d8'0002, 0x01d8'0002).lr8([this]() { return BIT(m_mid, 3) << 6; }, "mid_3_r");

	map(0x0e00'0000, 0x0e3f'ffff).ram().share("vram"); // M5M482256J x4 (256kx8 x4)
}

/*
 * NCD19c hardware 2-D blitter engine.
 *
 * The 19c board carries an undocumented shift-and-rop block mover with three
 * write-only control registers (BLT_FGCOLOR 0x01c00000, BLT_FUNC 0x01c40000,
 * BLT_GEOM 0x01c80000, latched above) and a family of read-triggered VRAM
 * windows in 0x20000000-0x3fffffff. The X server never writes pixels to the
 * plain framebuffer during drawing; it latches fg/func/geom then performs a
 * stream of *reads* in a window, discarding each loaded value (m88k `ld r0`).
 * Each read is a trigger: the engine applies the latched raster-op and writes
 * the result into the same linear VRAM at 0x0e000000 that screen_update reads
 * (0x2e000000 == 0x0e000000 | 0x20000000). There is no busy/status register,
 * no polling and no IRQ, so the op is performed synchronously inside the read
 * and 0 is returned.
 *
 * CONFIRMED COORDINATE DECODE (from ncd19c-blitter-plan.md §0): the low 24 bits
 * of a window read address are a DIRECT linear byte offset into the same 2 MB
 * VRAM screen_update renders; the ASIC does NOT re-scale by stride. The X
 * server already computed base + y*stride + x (2048-byte / 0x800 stride, 1 byte
 * per pixel) in software and OR-ed only the window selector into the high byte.
 * Evidence: (a) Ghidra decompile of the fill routine FUN_0412ccd0 builds the
 * trigger address as (base | 0x28000000) + y*stride + x; (b) the copy routine
 * FUN_04128000 forms dest = base|0x2800<<16, source = base|0x2000<<16 and walks
 * +stride per scanline; (c) the live MMIO log shows 0x2E window low-24 offsets
 * running 0x000..0x4fc (1280 bytes visible) then jumping by 0x800 to the next
 * scanline - exactly screen_update's 1280 visible + 768 gap = 2048 pitch; all
 * sampled offsets are < 0x200000. (d) the same low-24 value appears verbatim in
 * the 0x20/0x26/0x2e/0x36 logs, so the high byte is purely a mode selector.
 *
 * The u32 at a given byte offset holds 4 horizontally-adjacent 8bpp pixels in
 * big-endian lane order (bits 31..24 = leftmost pixel), matching screen_update.
 */

// Apply the X11 GXfunction raster-op (low nibble of BLT_FUNC) over source and
// destination words. src is the foreground pixel (BLT_FUNC bits 8..15 replicated)
// for solid fills, or the latched source word for CopyArea; dst is the current
// VRAM word.
//
// NO LONGER APPLIED on the dest-write path: the operation windows were proven on
// real hardware (probe_fillexact) to be a VERBATIM VRAM data path, not a rop
// combine engine, so blt_window_r writes the source word unchanged. This helper
// is retained (marked maybe_unused) for reference/diagnostics and save-state
// documentation only.
[[maybe_unused]] static u32 blt_rop(u8 func, u32 src, u32 dst)
{
	switch (func & 0x0f)
	{
	case 0x0: return 0;              // GXclear
	case 0x1: return src & dst;      // GXand
	case 0x2: return src & ~dst;     // GXandReverse
	case 0x3: return src;            // GXcopy
	case 0x4: return ~src & dst;     // GXandInverted
	case 0x5: return dst;            // GXnoop
	case 0x6: return src ^ dst;      // GXxor
	case 0x7: return src | dst;      // GXor
	case 0x8: return ~(src | dst);   // GXnor
	case 0x9: return ~(src ^ dst);   // GXequiv
	case 0xa: return ~dst;           // GXinvert
	case 0xb: return src | ~dst;     // GXorReverse
	case 0xc: return ~src;           // GXcopyInverted
	case 0xd: return ~src | dst;     // GXorInverted
	case 0xe: return ~(src & dst);   // GXnand
	default:  return ~u32(0);        // GXset (0xf)
	}
}

// Format a 32-bit word as a 32-char MSB-first binary string into buf[33]
// (diagnostic, used by the glyph-stroke trace). The buffer must be >= 33 bytes.
static char const *blt_bin32(u32 w, char *buf)
{
	for (unsigned i = 0; i < 32; i++)
		buf[i] = BIT(w, 31 - i) ? '1' : '0';
	buf[32] = '\0';
	return buf;
}

// ---- DUAL-PATH VRAM WRITE WATCHPOINT implementation (diagnostic) -----------
//
// Shared small-cluster auto-detector. Both draw paths (direct CPU stores via
// vram_cpu_watch, and blitter dest writes via blt_window_r) funnel each visible
// pixel write through vram_watch_note(from_cpu, x, y, off, pc). The detector
// groups writes that are spatially tight and temporally contiguous into a
// "burst"; when the next write is far from the open burst (or a run of other
// writes has intervened), the burst is flushed. A burst that looks like a
// cursor stamp - a compact blob of at most VRAM_WATCH_CLUSTER_MAX pixels
// spanning at most VRAM_WATCH_CLUSTER_ROWS rows - is logged as 'cursor-cluster'
// with its bounding box, pixel count, originating path, and the PC range. As
// the mouse moves, the X server erases and restamps the cursor a few pixels
// over, so these compact bursts recur at shifting coordinates - exactly the
// signature we are hunting, and it tells us (by the 'cpu'/'blt' tag and PCs)
// which path draws the cursor.
static constexpr u32 VRAM_WATCH_CLUSTER_MAX  = 40; // max pixels in a cursor burst
static constexpr u32 VRAM_WATCH_CLUSTER_ROWS = 24; // max rows a cursor burst spans
static constexpr u32 VRAM_WATCH_CLUSTER_COLS = 64; // max cols a cursor burst spans
static constexpr u64 VRAM_WATCH_GAP          = 8;  // note-serial gap that ends a burst
static constexpr u32 VRAM_WATCH_ROW_DENSE    = 40; // row write count above which 'vramcpu' is suppressed
static constexpr u32 VRAM_WATCH_LOG_CAP      = 2000; // overall 'vramcpu'/'cursor-cluster' line cap

// ---- 'stageprod' PRODUCER WATCHPOINT: 1bpp glyph staging band --------------
// The "Sort" text is drawn one character at a time into small DEPTH-1 off-screen
// pixmaps in the VRAM scratch band. Observed per-cell drawable bases (VRAM-relative,
// strip 0x0e000000): 0x1e1dc0 0x1e0510 0x1d3f20 0x1d0770 0x1d1d10 0x1d1f60 0x1d2f60
// 0x1d3f70 0x1e0560 (fbbase 0x1e1de4). [STAGE_LO,STAGE_HI) brackets them all while
// staying strictly below the 0x200000 visible range yet above the on-screen menu bar.
static constexpr offs_t STAGE_LO = 0x1d0000; // VRAM-relative band low (inclusive)
static constexpr offs_t STAGE_HI = 0x1f4000; // VRAM-relative band high (exclusive)
static constexpr u32    STAGEPROD_LOG_CAP = 2000; // shared 'stageprod' line cap

void ncd88k_state::vram_watch_flush()
{
	// emit the finished burst if it qualifies as a compact cursor-sized cluster
	if (m_vram_watch_count == 0)
		return;

	u32 const w = m_vram_watch_maxx - m_vram_watch_minx + 1;
	u32 const h = m_vram_watch_maxy - m_vram_watch_miny + 1;

	if (m_vram_watch_count <= VRAM_WATCH_CLUSTER_MAX &&
		h <= VRAM_WATCH_CLUSTER_ROWS && w <= VRAM_WATCH_CLUSTER_COLS &&
		m_vram_watch_cursor_logs < VRAM_WATCH_LOG_CAP)
	{
		m_vram_watch_cursor_logs++;
		LOG("cursor-cluster: path=%s box x=[%u,%u] y=[%u,%u] (%ux%u) pixels=%u "
			"pc0=0x%08x pc1=0x%08x\n",
			m_vram_watch_from_cpu ? "cpu" : "blt",
			m_vram_watch_minx, m_vram_watch_maxx,
			m_vram_watch_miny, m_vram_watch_maxy, w, h,
			m_vram_watch_count, m_vram_watch_pc0, m_vram_watch_pc1);
	}

	m_vram_watch_count = 0;
}

void ncd88k_state::vram_watch_note(bool from_cpu, u32 x, u32 y, offs_t off, u32 pc)
{
	u64 const serial = ++m_vram_watch_serial;

	// A burst ends when too many unrelated writes intervened (temporal gap) or
	// the new pixel is outside a cursor-sized neighbourhood of the open burst.
	if (m_vram_watch_count != 0)
	{
		bool const gap = (serial - m_vram_watch_last_serial) > VRAM_WATCH_GAP;
		u32 const nminx = std::min(m_vram_watch_minx, x);
		u32 const nmaxx = std::max(m_vram_watch_maxx, x);
		u32 const nminy = std::min(m_vram_watch_miny, y);
		u32 const nmaxy = std::max(m_vram_watch_maxy, y);
		bool const too_wide =
			(nmaxx - nminx) >= (VRAM_WATCH_CLUSTER_COLS * 2) ||
			(nmaxy - nminy) >= (VRAM_WATCH_CLUSTER_ROWS * 2);
		if (gap || too_wide || from_cpu != m_vram_watch_from_cpu)
			vram_watch_flush();
	}

	if (m_vram_watch_count == 0)
	{
		m_vram_watch_minx = m_vram_watch_maxx = x;
		m_vram_watch_miny = m_vram_watch_maxy = y;
		m_vram_watch_from_cpu = from_cpu;
		m_vram_watch_pc0 = m_vram_watch_pc1 = pc;
	}
	else
	{
		m_vram_watch_minx = std::min(m_vram_watch_minx, x);
		m_vram_watch_maxx = std::max(m_vram_watch_maxx, x);
		m_vram_watch_miny = std::min(m_vram_watch_miny, y);
		m_vram_watch_maxy = std::max(m_vram_watch_maxy, y);
		if (pc != m_vram_watch_pc1)
			m_vram_watch_pc1 = pc;
	}
	m_vram_watch_count++;
	m_vram_watch_last_serial = serial;
}

void ncd88k_state::vram_cpu_watch(offs_t offset, u32 data, u32 mem_mask)
{
	// side-effect-free reads must never be classified as CPU stores
	if (machine().side_effects_disabled())
		return;

	// `offset` is a byte offset relative to the tap base 0x0e000000, i.e. a direct
	// linear VRAM byte offset identical to blt_window_r's `off`.
	offs_t const off = offset;
	if (off >= 0x20'0000)
		return;

	// ---- stageprod: PRODUCER watchpoint (CPU direct store into 1bpp band) ----
	// Placed before the on-screen x/y gate below so staging-band writes whose byte
	// offset maps to the off-screen x gap (x >= 1280) are NOT dropped. NOT gated by
	// the sparse-row heuristic either: a CPU font rasterizer may blast a dense burst
	// into a staging cell, which the heuristic would suppress. Only the staging-band
	// test + shared cap gate this. Observes only; the store lands verbatim.
	if (off >= STAGE_LO && off < STAGE_HI && m_stageprod_logs < STAGEPROD_LOG_CAP)
	{
		++m_stageprod_logs;
		LOG("stageprod: path=cpu pc=0x%08x off=0x%06x vram=0x%08x val=0x%08x mmask=0x%08x\n",
			m_cpu->pcbase(), off, 0x0e000000u | off, data, mem_mask);
	}

	u32 const x = off % 0x800; // stride 2048 bytes, 1 byte/pixel
	u32 const y = off / 0x800;
	if (x >= 1280 || y >= 1024) // off-screen gap (1280..2047) or past visible rows
		return;

	// per-refresh row-density clear: measure sparseness per frame
	u64 const frame = m_screen->frame_number();
	if (frame != m_vram_watch_refresh)
	{
		std::fill_n(m_vram_watch_rowcount.get(), 1024, 0u);
		m_vram_watch_refresh = frame;
	}

	u32 const row_before = m_vram_watch_rowcount[y]++;

	u32 const pc = m_cpu->pcbase();

	// Feed the shared cursor-cluster detector regardless of row density (the
	// detector's own box/count limits reject dense fills); only the direct
	// per-store 'vramcpu' line is gated by the sparse-row heuristic so a
	// full-screen fill does not drown the log.
	vram_watch_note(true, x, y, off, pc);

	if (row_before < VRAM_WATCH_ROW_DENSE && m_vram_watch_cursor_logs < VRAM_WATCH_LOG_CAP)
	{
		m_vram_watch_cursor_logs++;
		LOG("vramcpu: pc=0x%08x off=0x%06x x=%u y=%u val=0x%08x mmask=0x%08x "
			"rowcnt=%u\n",
			pc, off, x, y, data, mem_mask, row_before + 1);
	}
}

// ---- GROUND-TRUTH VRAM TEXT-REGION DUMP (diagnostic) -----------------------
//
// Read-only dump of the actual 8bpp pixel INDEX values m_vram holds over a known
// on-screen text region. For each row it prints:
//   - a per-index histogram (index:count pairs, most-common first), and
//   - a coarse ASCII rendering where the row's most-common index (treated as the
//     background) prints a space and every other index prints '#'.
// Reading m_vram directly uses the SAME addressing screen_update uses: each u32 at
// byte offset (y*0x800 + x) holds four horizontally-adjacent pixels in big-endian
// lane order (bits 31..24 = leftmost, pixel x+0). This touches nothing and does
// not disturb rendering.
void ncd88k_state::dump_text_region(u32 x0, u32 y0, u32 w, u32 h, char const *tag)
{
	LOG("textdump[%s]: region x=%u..%u y=%u..%u (stride 0x800, 8bpp index map)\n",
		tag, x0, x0 + w - 1, y0, y0 + h - 1);

	for (u32 y = y0; y < y0 + h; y++)
	{
		if (y >= 1024)
			break;

		// gather the row's pixel indices
		std::array<u8, 512> idx{};
		u32 const row_w = (w <= idx.size()) ? w : u32(idx.size());
		u32 hist[256] = { 0 };
		for (u32 i = 0; i < row_w; i++)
		{
			u32 const x = x0 + i;
			if (x >= 1280)
			{
				idx[i] = 0;
				continue;
			}
			offs_t const off = u32(y) * 0x800u + x;   // byte offset, matches screen_update
			u32 const word = m_vram[off >> 2];
			// big-endian lane order: lowest address = most significant byte lane
			u8 const pix = u8(word >> (24 - 8 * (x & 3)));
			idx[i] = pix;
			hist[pix]++;
		}

		// background = most-common index on this row
		u32 bg = 0, bgcount = 0;
		for (u32 v = 0; v < 256; v++)
			if (hist[v] > bgcount) { bgcount = hist[v]; bg = v; }

		// compact histogram line (index:count), top entries only, most-common first
		std::string hline;
		for (unsigned n = 0; n < 6; n++)
		{
			u32 best = 0, bestc = 0;
			for (u32 v = 0; v < 256; v++)
				if (hist[v] > bestc) { bestc = hist[v]; best = v; }
			if (bestc == 0)
				break;
			hline += util::string_format(" %u:%u", best, bestc);
			hist[best] = 0; // consume so the next pass finds the next most-common
		}

		// coarse ASCII: background -> space, foreground -> '#'
		std::string art;
		art.reserve(row_w);
		for (u32 i = 0; i < row_w; i++)
			art += (idx[i] == u8(bg)) ? ' ' : '#';

		LOG("textdump[%s]: y=%3u bg=%u hist%s | |%s|\n",
			tag, y, bg, hline.c_str(), art.c_str());
	}
}

// ---- (4) BEFORE/AFTER OP-TRANSCRIPT RECORDER implementation ----------------
//
// op_tx_reset() runs on the BLT_FUNC arm (the per-op boundary). It flushes the
// previous op's transcript (if it qualified) and starts a fresh recording.
//
// op_tx_flush() emits, for an op that touched the menu-bar band, the full
// issue-order list of source reads and dest writes with VRAM before/after, plus
// the decoded BLT_GEOM (words/rows/start/end). That is the before/after oracle:
// it shows exactly which VRAM words changed, from what to what, so we can compare
// against what the armed geometry says SHOULD have changed.
void ncd88k_state::op_tx_flush()
{
	if (!m_op_tx_in_band || m_op_tx_n == 0 || m_op_tx_ops_done >= OP_TX_MAX_OPS)
	{
		// nothing to emit (or cap reached): just drop the buffer
		return;
	}

	m_op_tx_ops_done++;

	// decode the geometry the op armed (findings.md / brief encoding)
	u32 const geom  = m_op_tx_geom;
	u32 const words = ((geom >> 13) & 0x7) + 1;
	u32 const rows  = (geom >> 16) & 0xffff;
	u32 const startb = geom & 0x1f;          // 0x1f - (start&3)*8 as stored
	u32 const endb   = (geom >> 8) & 0xff;

	unsigned nreads = 0, nwrites = 0;
	for (unsigned i = 0; i < m_op_tx_n; i++)
		(m_op_tx[i].kind == 0 ? nreads : nwrites)++;

	LOG("optx: ==== OP #%u (menu-bar band) ==== arm_pc=0x%08x func=0x%08x\n"
		"optx:   geom=0x%08x -> words=%u rows=%u startb=0x%02x endb=0x%02x "
		"(geom_seen=%d)\n"
		"optx:   events=%u  reads=%u writes=%u  expected_dest_words(words*rows)=%u%s\n",
		m_op_tx_ops_done, m_op_tx_arm_pc, m_op_tx_func,
		geom, words, rows, startb, endb, m_op_tx_geom_seen ? 1 : 0,
		m_op_tx_n, nreads, nwrites, words * rows,
		m_op_tx_overflow ? "  [EVENT BUFFER OVERFLOWED]" : "");

	for (unsigned i = 0; i < m_op_tx_n; i++)
	{
		op_evt const &e = m_op_tx[i];
		if (e.kind == 0)
		{
			LOG("optx:   [%3u] READ  win=0x%02x off=0x%06x word=0x%08x\n",
				i, e.mode, e.off, e.after);
		}
		else
		{
			bool const changed = (e.before != e.after);
			LOG("optx:   [%3u] WRITE win=0x%02x off=0x%06x x=%u y=%u "
				"before=0x%08x after=0x%08x %s\n",
				i, e.mode, e.off, e.x, e.y, e.before, e.after,
				changed ? "CHANGED" : "(no-change)");
		}
	}
}

// ---- 'glyphcells' — render the captured depth-1 Sort-class glyph pixmaps -----
// Each fbbase captured by the sortcall tap is a per-character 1bpp pixmap (stride 4
// bytes = one 32-bit word per row, MSB = leftmost pixel). Render ~20 rows of each so
// the actual rasterized letters (S, o, r, t, ...) are directly readable from VRAM.
void ncd88k_state::dump_glyph_cells()
{
	LOG("glyphcells: rendering %u captured depth-1 glyph pixmaps (stride 4, MSB=left)\n",
		m_glyphcell_fb_n);
	for (unsigned c = 0; c < m_glyphcell_fb_n; c++)
	{
		offs_t const fb = m_glyphcell_fb[c];
		offs_t const off = fb & 0x00ffffffu;          // VRAM-relative byte offset
		LOG("glyphcells: cell %u fbbase=0x%08x\n", c, fb);
		for (unsigned r = 0; r < 20; r++)
		{
			offs_t const o = off + r * 4u;             // stride = 4 bytes
			if (o + 3 >= 0x20'0000) break;
			u32 const w = m_vram[o >> 2];
			char line[33];
			for (unsigned i = 0; i < 32; i++)
				line[i] = ((w >> (31 - i)) & 1) ? '#' : ' ';
			line[32] = '\0';
			LOG("glyphcells:   |%.16s|\n", line);     // top 16 bits = the glyph cell
		}
	}
}

void ncd88k_state::op_tx_reset()
{
	op_tx_flush();
	m_op_tx_n = 0;
	m_op_tx_geom_seen = false;
	m_op_tx_in_band = false;
	m_op_tx_overflow = false;
	m_op_tx_geom = m_blt_geom;        // best-effort snapshot; refined on geom arm
	m_op_tx_func = m_blt_func;
	m_op_tx_arm_pc = m_blt_arm_pc;

	// staging-source per-op accumulators reset at the op boundary
	m_stagesrc_op_has26 = false;
	m_stagesrc_op_min = 0;
	m_stagesrc_op_max = 0;
	m_stagesrc_op_stride = 0;
	m_stagesrc_op_prev = 0;
}

// ---- (5) STAGING-SOURCE art-map dump --------------------------------------
//
// Render the pre-rendered glyph strip (the off-screen staging pixmap the copy
// engine reads FROM) using its OWN stride, so we can read whether the bitmap the
// X server hands the blitter already spells "Sort". Reads m_vram read-only at the
// source offset range recorded from the first menu-bar-band sourced copy op. The
// staging pixmap is 8bpp; each u32 holds four horizontally-adjacent pixels in the
// same big-endian lane order screen_update uses (bits 31..24 = leftmost). The row
// stride is the inferred byte jump between consecutive source rows (NOT 0x800).
void ncd88k_state::dump_staging_source()
{
	if (!m_stagesrc_captured || m_stagesrc_stride == 0)
	{
		LOG("stagesrc: no staging source captured (no menu-bar-band sourced copy op seen)\n");
		return;
	}

	// We do NOT actually know the staging pixmap's true row stride or width - the
	// 0x40 inference came from ONE op's read pattern and may be wrong, which would
	// scramble any fixed-stride art map. So instead of guessing a 2D layout here,
	// dump a GENEROUS RAW LINEAR BLOCK of VRAM around the locked source base as hex
	// words (16 words per log line = a fixed 64-byte row for readability only, NOT a
	// claim about stride). The raw block can be reshaped OFFLINE at any candidate
	// stride/width to find the layout that renders coherent glyph strokes - or to
	// prove none does. Anchor a few rows before the base to include the glyph top.
	offs_t const blk_base = (m_stagesrc_base >= 0x400) ? (m_stagesrc_base - 0x400) : 0;
	u32 const    blk_words = 0x800 / 4; // 0x800 bytes = covers ~32 rows at 0x40 stride
	LOG("stagesrc: RAW LINEAR BLOCK base=0x%06x words=%u (locked src base=0x%06x "
		"max=0x%06x inferred_stride=0x%x). Reshape offline at any stride to test "
		"for 'Sort'.\n",
		blk_base, blk_words, m_stagesrc_base, m_stagesrc_max, m_stagesrc_stride);
	for (u32 w = 0; w < blk_words; w += 16)
	{
		std::string raw;
		for (u32 k = 0; k < 16; k++)
		{
			offs_t const off = blk_base + (w + k) * 4;
			if (off + 3 >= 0x20'0000) { raw += " --------"; continue; }
			raw += util::string_format(" %08x", m_vram[off >> 2]);
		}
		LOG("stagesrc: raw off=0x%06x%s\n", blk_base + w * 4, raw.c_str());
	}

	// Also keep a best-effort art map at the inferred stride (may be scrambled if the
	// stride guess is wrong - the raw block above is the ground truth).
	u32 const    stride = m_stagesrc_stride ? m_stagesrc_stride : 0x40; // bytes/row
	offs_t       base   = (m_stagesrc_base >= 2 * stride)
							? (m_stagesrc_base - 2 * stride) : m_stagesrc_base;
	u32 const    wpr    = (stride / 4 < 64) ? (stride / 4) : 64; // 32-bit words/row (cap)
	u32 const    pxw    = wpr * 4;                                 // pixels per row
	u32 const    rows   = 28;                                      // fixed, generous

	LOG("stagesrc: staging pixmap dump base=0x%06x stride=0x%x (%u px/row) "
		"rows~%u (source range 0x%06x..0x%06x)\n",
		base, stride, pxw, rows, base, m_stagesrc_max);

	// Build a per-index histogram across the whole region to pick the background
	// index (most common), so the art map uses the real bg of the staging pixmap.
	u32 hist[256] = { 0 };
	for (u32 r = 0; r < rows; r++)
	{
		for (u32 w = 0; w < wpr; w++)
		{
			offs_t const off = base + r * stride + w * 4;
			if (off + 3 >= 0x20'0000) continue;
			u32 const word = m_vram[off >> 2];
			for (int b = 0; b < 4; b++)
				hist[(word >> (24 - 8 * b)) & 0xff]++;
		}
	}
	u32 bg = 0, bgc = 0;
	for (u32 v = 0; v < 256; v++)
		if (hist[v] > bgc) { bgc = hist[v]; bg = v; }

	LOG("stagesrc: background index=%u; art map (bg=space, else '#') + raw words:\n", bg);
	for (u32 r = 0; r < rows; r++)
	{
		std::string art, raw;
		for (u32 w = 0; w < wpr; w++)
		{
			offs_t const off = base + r * stride + w * 4;
			if (off + 3 >= 0x20'0000) { art += "...."; continue; }
			u32 const word = m_vram[off >> 2];
			for (int b = 0; b < 4; b++)
			{
				u8 const pix = (word >> (24 - 8 * b)) & 0xff;
				art += (pix == u8(bg)) ? ' ' : '#';
			}
			raw += util::string_format(" %08x", word);
		}
		LOG("stagesrc: row%2u off=0x%06x |%s|%s\n",
			r, base + r * stride, art.c_str(), raw.c_str());
	}
}

// X11 GXfunction (BLT_FUNC bits 0..3) applied to a source and destination word
static u32 blt_rop(unsigned f, u32 s, u32 d)
{
	switch (f & 0x0f)
	{
	case 0x0: return 0;
	case 0x1: return s & d;
	case 0x2: return s & ~d;
	case 0x3: return s;
	case 0x4: return ~s & d;
	case 0x5: return d;
	case 0x6: return s ^ d;
	case 0x7: return s | d;
	case 0x8: return ~(s | d);
	case 0x9: return ~(s ^ d);
	case 0xa: return ~d;
	case 0xb: return s | ~d;
	case 0xc: return ~s;
	case 0xd: return ~s | d;
	case 0xe: return ~(s & d);
	default:  return 0xffff'ffffu;
	}
}

u32 ncd88k_state::blt_window_r(offs_t offset, u32 mem_mask)
{
	// the trigger performs writes, so do nothing for debugger/side-effect-free reads
	if (machine().side_effects_disabled())
		return 0;

	u32 const addr = 0x2000'0000 + (offset << 2);
	u8 const mode = addr >> 24;             // 0x2e / 0x20 / 0x26 / 0x36
	offs_t const off = addr & 0x00ff'ffff;  // DIRECT linear VRAM byte offset

	// ---- DUAL-PATH VRAM WRITE WATCHPOINT: blitter feed ('vramblt') ----------
	// Lightweight counterpart to the AS_DATA CPU write tap. Every blitter DEST
	// write (0x2e / 0x36) that lands on a visible pixel is counted and fed into
	// the SAME small-cluster auto-detector the CPU path uses, tagged as the 'blt'
	// path. If the X11 software cursor is drawn through the blitter rather than by
	// direct CPU stores, its compact write bursts surface here as 'cursor-cluster
	// path=blt' lines (and the periodic 'vramblt' counter confirms blitter dest
	// traffic at all). The PC fed in is pcbase(); note the CopyArea engine aliases
	// many load PCs onto one pcbase value, so for the blitter path pc0/pc1 identify
	// the engine, not the exact instruction - the DECISIVE signal is simply WHICH
	// path (cpu vs blt) produces the moving cursor cluster.
	if ((mode == 0x2e || mode == 0x36) && off < 0x20'0000)
	{
		u32 const bx = off % 0x800;
		u32 const by = off / 0x800;
		if (bx < 1280 && by < 1024)
		{
			if ((++m_vramblt_count % 50000) == 0)
				LOG("vramblt: blitter dest writes so far=%llu (last x=%u y=%u)\n",
					(unsigned long long)m_vramblt_count, bx, by);
			vram_watch_note(false, bx, by, off, m_cpu->pcbase());
		}
	}

	switch (mode)
	{
	case 0x20:
		// HEAP source-fetch window (DATA-RAM -> VRAM CopyArea, e.g. the software
		// mouse cursor and other pixmap->screen blits). The CopyArea engine
		// (Ghidra FUN_04128000) forms the source trigger as
		// (srcbase & 0xe7ffffff) | 0x20000000; for a pixmap in the X server heap
		// (ncd88k_ram_device::DATA_BASE = 0x08000000) the & 0xe7ffffff clears bit
		// 0x08000000, so the window top byte lands on 0x20 and the low 24 bits are
		// the RAW heap byte offset. The source therefore lives in CPU DATA space,
		// NOT in VRAM, and the heap offset can legitimately exceed the 2 MB VRAM
		// extent - so this case must NOT be subject to the VRAM clamp below and must
		// read from AS_DATA, not m_vram. (Reading m_vram here produced the solid
		// cursor square: the heap source was dropped/misread, m_blt_src_valid stayed
		// false, and the paired 0x2e dest write flooded the box with fg_word.
		// Confirmed by -oslog capture: 0x20-top reads carry heap offsets at
		// DATA_BASE; see .agents/tasks/ncd19c-cursor-square-investigation-report.md.)
		// Same AS_DATA idiom the LANCE DMA helpers use to reach main RAM.
		// ordered source FIFO: push the fetched heap word to the tail in issue order.
		// A dest write pops the oldest buffered word (= source[i-1] given the X
		// server's N+1 priming read at the head of the queue).
		{
			u32 const w = m_cpu->space(AS_DATA).read_dword(ncd88k_ram_device::DATA_BASE + off);
			if (!(m_blt_func & 0x10))
			{
				// copy class: a source read after a dest write starts the next row
				if (m_cpy_after_dest || m_cpy_consumed)
				{
					m_cpy_n = m_cpy_j = 0;
					m_cpy_after_dest = false;
					m_cpy_consumed = false;
				}
				if (m_cpy_n < CPY_Q)
					m_cpy_q[m_cpy_n++] = w;
			}
			if (m_blt_cexp_cand)
				m_blt_cexp = true;
			if (m_blt_cexp)
			{
				// colour-expand: two-stage source latch feeding the funnel shifter; the
				// dest words that follow belong to a new row
				m_cexp_prev = m_cexp_cur;
				m_cexp_cur = w;
				m_cexp_word = 0;
				m_cexp_start_marked = m_cexp_end_marked = false;
			}
			// Any 0x20 read is a real streamed pixel source: ALWAYS push it to the
			// source FIFO (subject only to capacity) and mark that this op has streamed
			// a source. The op cannot be a constant fill once a source word is latched -
			// a glyph/image/copy op streams here, a true fill issues no 0x20/0x26 reads.
			// The dest write consumes the oldest buffered word (dest[i]=source[i-1] with
			// the X server's N+1 priming read at the head). Still latch w for diagnostics.
			m_blt_src_seen = true;
			if (m_blt_src_q_tail - m_blt_src_q_head < BLT_SRC_Q)
			{
				m_blt_src_q[m_blt_src_q_tail % BLT_SRC_Q] = w;
				m_blt_src_q_tail++;
			}
			m_blt_src = w; // diagnostics
		}
		// glyph-blit trace: record this heap (0x20) source read in the rolling buffer
		m_glyph_src_ring[m_glyph_src_ring_pos] = glyph_src_evt{ 0x20, off, m_blt_src, ++m_glyph_src_serial };
		m_glyph_src_ring_pos = (m_glyph_src_ring_pos + 1) % GLYPH_SRC_RING;
		// before/after op-transcript: record the source read in issue order.
		if (m_op_tx_ops_done < OP_TX_MAX_OPS)
		{
			if (m_op_tx_n < OP_TX_MAX_EVTS)
				m_op_tx[m_op_tx_n++] = op_evt{ 0, 0x20, off, 0, m_blt_src, 0, 0 };
			else
				m_op_tx_overflow = true;
		}
		// glyphcell one-shot: record source reads interleaved with the dest writes
		if (m_glyphcell_armed)
		{
			char sbin[33];
			LOG("glyphcell: [%2u] SRC  win=0x20(heap/AS_DATA) off=0x%06x\n"
				"glyphcell:      word=0x%08x bin=%s\n",
				m_glyphcell_count, off, m_blt_src, blt_bin32(m_blt_src, sbin));
		}
		return 0;
	}

	// clamp to the 2 MB VRAM extent screen_update renders (VRAM source/dest only;
	// the 0x20 heap-source case above is handled before this and must bypass it)
	// 0x28 / 0x30 are the 0x2e / 0x36 dest windows for a pixmap in DATA RAM (base
	// 0x08000000 | 0x20000000 = 0x28; the 0x36-style alias is +0x08000000 = 0x30). The menu
	// save-under copies the screen into such a pixmap and back (dest 0x281300e4 ->
	// source 0x201300e4). Same engine, the word lives in AS_DATA instead of m_vram.
	bool const ram_dest = (mode == 0x28 || mode == 0x30);
	if (!ram_dest && off >= 0x20'0000)
		return 0;

	offs_t const widx = off >> 2;           // u32 index into m_vram
	u32 ram_word = 0;
	if (ram_dest)
		ram_word = m_cpu->space(AS_DATA).read_dword(ncd88k_ram_device::DATA_BASE + (off & ~3u));
	u32 const ram_word_in = ram_word;
	u32 &dw = ram_dest ? ram_word : m_vram[widx];
	struct ram_writeback
	{
		ncd88k_state &st; bool on; offs_t a; u32 &w; u32 const &in;
		~ram_writeback() { if (on && w != in) st.m_cpu->space(AS_DATA).write_dword(ncd88k_ram_device::DATA_BASE + a, w); }
	} const ram_wb{ *this, ram_dest, off & ~3u, ram_word, ram_word_in };

	switch (mode)
	{
	case 0x26:
		// VRAM source-fetch window (VRAM->VRAM CopyArea, e.g. screen->screen scroll
		// / window moves). The CopyArea engine forms this source trigger from a VRAM
		// base 0x0e000000: (0x0e000000 & 0xe7ffffff) | 0x20000000 = 0x26000000, so a
		// VRAM copy source arrives with top byte 0x26 (bit 0x04000000 survives the
		// mask). Latch the 8bpp source word from VRAM for the paired 0x2e dest write,
		// mirroring the heap case above. Confirmed by -oslog capture: 0x26-top reads
		// carry VRAM offsets (< 0x200000) from the CopyArea engine PC. Self-sourced
		// fills/glyphs never emit a 0x26 read, so this does not affect that path.
		// ordered source FIFO: push the fetched VRAM word to the tail in issue order,
		// mirroring the heap case above; a dest write pops the oldest buffered word.
		{
			u32 const w = m_vram[widx];
			if (!(m_blt_func & 0x10))
			{
				// copy class: a source read after a dest write starts the next row
				if (m_cpy_after_dest || m_cpy_consumed)
				{
					m_cpy_n = m_cpy_j = 0;
					m_cpy_after_dest = false;
					m_cpy_consumed = false;
				}
				if (m_cpy_n < CPY_Q)
					m_cpy_q[m_cpy_n++] = w;
			}
			if (m_blt_cexp_cand)
				m_blt_cexp = true;
			if (m_blt_cexp)
			{
				// colour-expand with the 1bpp source in (off-screen) VRAM: same two-stage
				// latch as the 0x20 data-RAM case (seen on hardware for menu text)
				m_cexp_prev = m_cexp_cur;
				m_cexp_cur = w;
				m_cexp_word = 0;
				m_cexp_start_marked = m_cexp_end_marked = false;
			}
			// Any 0x26 read is a real streamed VRAM pixel source: ALWAYS push it to the
			// source FIFO (subject only to capacity) and mark that this op has streamed a
			// source, mirroring the 0x20 heap case. A true fill never emits a 0x26 read,
			// so this never affects the constant-fill path. Still latch w for diagnostics.
			m_blt_src_seen = true;

			// staging-source capture: accumulate this op's 0x26 source-read range and
			// infer the staging pixmap row stride. The stride is the first FORWARD jump
			// larger than a single word (the engine reads a row of consecutive words,
			// then jumps +stride to the next row). Locked into m_stagesrc_* when this
			// op's first in-band dest write happens (see 0x2e/0x36 below).
			if (!m_stagesrc_op_has26)
			{
				m_stagesrc_op_has26 = true;
				m_stagesrc_op_min = m_stagesrc_op_max = off;
				m_stagesrc_op_prev = off;
			}
			else
			{
				if (off < m_stagesrc_op_min) m_stagesrc_op_min = off;
				if (off > m_stagesrc_op_max) m_stagesrc_op_max = off;
				// infer stride from the first forward jump of more than one word
				if (m_stagesrc_op_stride == 0 && off > m_stagesrc_op_prev + 4)
					m_stagesrc_op_stride = off - m_stagesrc_op_prev;
				m_stagesrc_op_prev = off;
			}
			if (m_blt_src_q_tail - m_blt_src_q_head < BLT_SRC_Q)
			{
				m_blt_src_q[m_blt_src_q_tail % BLT_SRC_Q] = w;
				m_blt_src_q_tail++;
			}
			m_blt_src = w; // diagnostics
		}
		// glyph-blit trace: record this VRAM (0x26) source read in the rolling buffer
		m_glyph_src_ring[m_glyph_src_ring_pos] = glyph_src_evt{ 0x26, off, m_blt_src, ++m_glyph_src_serial };
		m_glyph_src_ring_pos = (m_glyph_src_ring_pos + 1) % GLYPH_SRC_RING;
		// before/after op-transcript: record the VRAM source read in issue order.
		if (m_op_tx_ops_done < OP_TX_MAX_OPS)
		{
			if (m_op_tx_n < OP_TX_MAX_EVTS)
				m_op_tx[m_op_tx_n++] = op_evt{ 0, 0x26, off, 0, m_blt_src, 0, 0 };
			else
				m_op_tx_overflow = true;
		}
		// glyphcell one-shot: record source reads interleaved with the dest writes
		if (m_glyphcell_armed)
		{
			char sbin[33];
			LOG("glyphcell: [%2u] SRC  win=0x26(VRAM) off=0x%06x\n"
				"glyphcell:      word=0x%08x bin=%s\n",
				m_glyphcell_count, off, m_blt_src, blt_bin32(m_blt_src, sbin));
		}
		return 0;

	case 0x2e:
	case 0x36:
	case 0x28:
	case 0x30:
	{
		// PER-ROW GLYPH MASK READ (spec section 1): while a per-row glyph dest-arm
		// is live, the dispatch block issues a half-word MASK read (ld.h) at the
		// 0x36 region (dest cursor + 0x08000000) BEFORE the full-word 0x2e word
		// read-trigger that actually clocks the pixel. The mask read's value is
		// discarded into r0 on real hardware; it must NOT paint anything. The glyph
		// pixel write fires ONLY on the full-word 0x2e trigger (ragged first/last-
		// word edges come from the BLT_GEOM start/end LANE clip, never a half-word
		// CPU access), so swallow the 0x36 mask read as a no-op here. Copy/fill 0x36
		// ragged-edge writes are unaffected: those ops are not glyph-armed.
		// A colour-expand op (BLT_FUNC bit 0x20) touches the dest windows before its first GEOM
		// write (glyph run: full-word 0x36 load at 0x0413635c right after the FUNC store). On
		// hardware that writes nothing; falling through to the fill path wrote BLT_FUNC
		// bits 8..15 (= 0, white) next to the first glyph row of every label.
		if ((m_blt_func & 0x20) && !m_blt_cexp)
			return 0;

		if (!m_blt_src_seen && !(m_blt_func & 0x20))
		{
			// source-less FILL, edge-marker model (see m_fill_mark_lo)
			u32 const w = off & ~3u;
			if ((mode == 0x36 || mode == 0x30))
			{
				if (m_fill_after_write)
				{
					m_fill_marked = false;
					m_fill_after_write = false;
				}
				if (!m_fill_marked)
				{
					m_fill_mark_lo = m_fill_mark_hi = w;
					m_fill_marked = true;
				}
				else
				{
					m_fill_mark_lo = std::min(m_fill_mark_lo, w);
					m_fill_mark_hi = std::max(m_fill_mark_hi, w);
				}
				return 0;
			}
			m_fill_after_write = true;
			u32 const fgw = ((m_blt_func >> 8) & 0xff) * 0x01010101u;
			u32 const sl = 0x1fu - (m_blt_geom & 0x1f);
			u32 const el = (m_blt_geom >> 8) & 0x1f;
			u32 lanes = 0;
			for (unsigned k = 0; k < 4; k++)
			{
				u32 const lane_lo = k * 8, lane_hi = lane_lo + 7;
				// unmarked write with a single-word GEOM (e.g. the line engine armed at
				// 0x0416b67c: one 0x2e word, no 0x36 marker): clipped on both edges. Unmarked
				// multi-word fills stay unclipped (clipping them cut real pixels).
				bool const oneword = ((m_blt_geom >> 13) & 0x7) == 0;
				bool const first = m_fill_marked ? (w == m_fill_mark_lo) : oneword;
				bool const last  = m_fill_marked ? (w == m_fill_mark_hi) : oneword;
				if (first && lane_hi < sl)
					continue;
				if (last && lane_lo > el)
					continue;
				lanes |= 0xff000000u >> (8 * k);
			}
			// byte/half accesses through 0x2e (the line engine at 0x0416bbb0 plots single pixels
			// with ld.b) write only the lanes they cover
			lanes &= mem_mask;
			u32 const dst = dw;
			// the fill colour is combined with the destination by the X11 rop: the cursor
			// bitmaps are cleared with FUNC 00c0c010 / 00b0b010 (GXclear, colour bytes junk)
			u32 const res = blt_rop(m_blt_func & 0x0f, fgw, dst);
			dw = (res & lanes) | (dst & ~lanes);
			return 0;
		}

		if (m_blt_glyph_armed && (mode == 0x36 || mode == 0x30))
			return 0;

		// A go-bit op that has not streamed its source yet (colour-expand candidate) opens with
		// a FULL-WORD access through 0x36 (walker `ld r0,r8,r17` right after the GEOM write).
		// On hardware it writes nothing; the fill engine's ragged-edge 0x36 accesses are
		// byte/half width and are not affected.
		if (m_blt_cexp_cand && !m_blt_cexp && (mode == 0x36 || mode == 0x30) && mem_mask == 0xffff'ffffu)
			return 0;

		if (!(m_blt_func & 0x10) && m_blt_src_seen && m_cpy_n)
		{
			// COPY class funnel-shift write (see m_cpy_q). The 0x36 byte/half accesses the
			// loops make before each row's dest words write nothing. In the tile-fill engine
			// (GEOM stores 0x04132030 / 0x041324f8) one queued tile row is reused for many dest
			// rows, each opened by 0x36 accesses: a 0x36 access after a dest write therefore
			// starts a new DEST row (word index 0) but keeps the queued source row.
			if ((mode == 0x36 || mode == 0x30))
			{
				bool const narrow = mem_mask != 0xffff'ffffu;
				u32 const woff = off & ~3u;
				if (m_cpy_after_dest)
				{
					// right after a dest write: a narrow access on the NEXT word is the wide
					// loop's last-word marker (same row); anything else opens a new dest row
					// (tile-fill engine)
					if (narrow && woff == m_cpy_last_off + 4)
					{
						m_cpy_mark_hi = std::max(m_cpy_mark_hi, woff);
						return 0;
					}
					m_cpy_j = 0;
					m_cpy_after_dest = false;
					cpy_row_reset();
				}
				if (narrow)
				{
					// The row-start marker is `ld.b +3` (byte 3; `ld.h +2` for 1-word rows).
					// The end marker sits on the end lane's byte and, for the last chunk of a
					// wide row, comes BEFORE that chunk's dest writes (menu restore: ld.b on
					// byte 2 of x616 ahead of x592..x616). Only a byte-3 access opens a new row;
					// when the end lane is itself in byte 3, a marker within the next chunk
					// (<= 8 words ahead of the last dest word) is still taken as the end marker.
					u32 const end_lane = (m_blt_geom >> 8) & 0x1f;
					bool const near_ahead = woff > m_cpy_last_off && woff - m_cpy_last_off <= 32;
					bool const row_start = (mem_mask & 0xffu) && !(end_lane >= 24 && near_ahead);
					if (m_cpy_row_dest && row_start)
						cpy_row_reset();      // first marker of the next row
					if (!m_cpy_marked)
					{
						m_cpy_marked = true;
						m_cpy_mark_lo = m_cpy_mark_hi = woff;
					}
					else
					{
						m_cpy_mark_lo = std::min(m_cpy_mark_lo, woff);
						m_cpy_mark_hi = std::max(m_cpy_mark_hi, woff);
					}
				}
				return 0;
			}
			unsigned const j = m_cpy_j++;
			unsigned const rj = m_cpy_rowj++;
			m_cpy_row_dest = true;
			m_cpy_after_dest = true;
			m_cpy_consumed = true;
			u32 const woff = off & ~3u;
			m_cpy_last_off = woff;
			// the GEOM words field bounds the CopyArea rows, but the tile fill writes up to 8
			// words per row with a 1-word GEOM, so only the end-lane clip uses it
			unsigned const words = ((m_blt_geom >> 13) & 0x7) + 1;
			{
				// A row wider than the queued source wraps around it: the tile fill queues one
				// 8-word tile row (+1 for the funnel) and stamps it across up to 152 words
				// (hardware op capture: one tile-fill op painted x12..619 solid). For CopyArea
				// rows j stays below m_cpy_n-1, so the index is unchanged there.
				unsigned const period = (m_cpy_n > 1) ? (m_cpy_n - 1) : 1;
				unsigned const idx = j % period;
				unsigned const sh = (m_blt_geom >> 16) & 0xff;
				u32 const hi = m_cpy_q[idx];
				u32 const lo = (idx + 1 < m_cpy_n) ? m_cpy_q[idx + 1] : 0;
				u64 const pair = (u64(hi) << 32) | lo;
				u32 const srcw = (sh < 64) ? u32((pair << sh) >> 32) : 0;
				u32 const dst = dw;
				u32 const res = blt_rop(m_blt_func & 0x0f, srcw, dst);
				u32 const start_lane = 0x1fu - (m_blt_geom & 0x1f);
				u32 const end_lane   = (m_blt_geom >> 8) & 0x1f;
				u32 const pm = (m_blt_fg & 0xff) * 0x01010101u;
				auto lanes_for = [&](bool first, bool last) {
					u32 l = 0;
					for (unsigned k = 0; k < 4; k++)
					{
						u32 const lane_lo = k * 8, lane_hi = lane_lo + 7;
						if (first && lane_hi < start_lane)
							continue;
						if (last && lane_lo > end_lane)
							continue;
						l |= 0xff000000u >> (8 * k);
					}
					return l;
				};
				bool const first = (rj == 0);
				bool last;
				bool prov = false;
				if (!m_cpy_marked)
					last = (rj == words - 1);                    // unmarked rows: as before
				else if (woff == m_cpy_mark_hi && m_cpy_mark_hi != m_cpy_mark_lo)
					last = true;                                 // last-word marker
				else if (rj == 0 && words == 1)
					last = prov = true;                          // 1-word field: maybe a 9/17/.. wide row
				else
					last = false;
				// a second word in a row whose word 0 was end-clipped on the 1-word assumption:
				// the row is wider, redo word 0 with the start clip only
				if (rj == 1 && m_cpy_w0_prov)
				{
					u32 const l0 = m_cpy_w0_lanes & pm;
					u32 const v0 = (m_cpy_w0_res & l0) | (m_cpy_w0_dst & ~l0);
					if (m_cpy_w0_ram)
						m_cpu->space(AS_DATA).write_dword(ncd88k_ram_device::DATA_BASE + m_cpy_w0_off, v0);
					else if (m_cpy_w0_off < 0x20'0000)
						m_vram[m_cpy_w0_off >> 2] = v0;
					m_cpy_w0_prov = false;
				}
				if (rj == 0)
				{
					m_cpy_w0_prov = prov;
					m_cpy_w0_ram = ram_dest;
					m_cpy_w0_off = woff;
					m_cpy_w0_dst = dst;
					m_cpy_w0_res = res;
					m_cpy_w0_lanes = lanes_for(true, false);
				}
				u32 const wmask = lanes_for(first, last) & pm;
				dw = (res & wmask) | (dst & ~wmask);
			}
			return 0;
		}

		if (m_blt_cexp)
		{
			// 1bpp colour-expand glyph write (see m_blt_cexp). The byte/half accesses the
			// engine makes through 0x36 during these ops produced no pixels on hardware
			// beyond this model, so they are ignored here.
			if ((mode == 0x36 || mode == 0x30))
			{
				// narrow loads mark the row's first / last word (see m_cexp_marks_op);
				// full-word loads open the op or row and do nothing
				if (mem_mask != 0xffff'ffffu)
				{
					bool const half = (mem_mask == 0x0000'ffffu) || (mem_mask == 0xffff'0000u);
					bool const start = half || mem_mask == 0x0000'00ffu;   // ld.b +3 (big-endian)
					bool const end = half || mem_mask != 0x0000'00ffu;
					m_cexp_marks_op = true;
					if (start)
					{
						m_cexp_start_marked = true;
						m_cexp_start_off = off & ~3u;
					}
					if (end)
					{
						m_cexp_end_marked = true;
						m_cexp_end_off = off & ~3u;
					}
				}
				return 0;
			}
			unsigned const sh = (m_blt_geom >> 16) & 0xff;
			u64 const pair = (u64(m_cexp_prev) << 32) | m_cexp_cur;
			u32 const bits = (sh < 64) ? u32((pair << sh) >> 32) : 0;
			unsigned const j = m_cexp_word++;
			unsigned const words = ((m_blt_geom >> 13) & 0x7) + 1;
			// One 32-bit source word expands to 8 dest words (4 pixels each). The glyph run
			// issues exactly `words` dest accesses per row, but the icon/bitmap engine
			// (FUNC 000b0133 armed @0412ec28, e.g. the NCD logo in Statistics > Show Version)
			// writes 8 dest words per row with a 1-word GEOM field (00001f1f), so the bound is
			// the source width, not the 3-bit GEOM words field.
			if (j < 8)
			{
				// fg = BLT_FUNC bits 16..23, bg = bits 8..15, bit 0x20 = transparent (clear
				// bits leave the destination alone). The first/last word of each row is
				// clipped to the BLT_GEOM start/end lanes (same encoding as the fills).
				u32 const nib   = (bits >> (28 - 4 * j)) & 0x0f;
				bool const transparent = (m_blt_func & 0x20) != 0;
				u32 const fg    = (m_blt_func >> 16) & 0xff;
				u32 const bg    = (m_blt_func >> 8) & 0xff;
				u32 const pmask = (m_blt_fg & 0xff) * 0x01010101u;
				u32 const start_lane = 0x1fu - (m_blt_geom & 0x1f);
				u32 const end_lane   = (m_blt_geom >> 8) & 0x1f;
				bool const clip_start = m_cexp_marks_op
						? (m_cexp_start_marked && (off & ~3u) == m_cexp_start_off) : (j == 0);
				bool const clip_end = m_cexp_marks_op
						? (m_cexp_end_marked && (off & ~3u) == m_cexp_end_off) : (j == words - 1);
				u32 val = 0, lanes = 0;
				for (unsigned k = 0; k < 4; k++)
				{
					u32 const lane_lo = k * 8, lane_hi = lane_lo + 7;
					if (clip_start && lane_hi < start_lane)
						continue;
					if (clip_end && lane_lo > end_lane)
						continue;
					u32 const shift = 24 - 8 * k;     // big-endian: k=0 = leftmost pixel
					if (BIT(nib, 3 - k))
						val |= fg << shift;
					else if (!transparent)
						val |= bg << shift;
					else
						continue;
					lanes |= 0xffu << shift;
				}
				u32 const wmask = lanes & pmask;
				u32 const dst = dw;
				// the expanded fg/bg pixels are combined with the destination by the X11 rop:
				// the software cursor's source/mask tables are built with copy, copyInverted,
				// and and or passes (walker FUNC 0000ff13, 0000ff1c, 00000111, 00000117)
				u32 const res = blt_rop(m_blt_func & 0x0f, val, dst);
				dw = (res & wmask) | (dst & ~wmask);
			}
			return 0;
		}


		u8 const func = m_blt_func & 0x0f;
		u32 const dst = dw;

		// HARDWARE-PROVEN VERBATIM DATA PATH (probe_fillexact + probe_span on a real
		// NCD 19c; see ncd-88k-xterm/probe/fill-verbatim-finding.md "Net model for
		// the MAME rewrite"). The ASIC operation windows are a PER-WORD VERBATIM
		// VRAM write path, NOT a rop/color/plane COMBINE engine and NOT a span/bulk
		// engine. The X server/engine supplies the EXACT 32-bit word (already 8bpp
		// pixel data, edge-trimmed in software when needed); the hardware stores it
		// to VRAM unchanged. Proven facts the dest write embodies:
		//   - A write to a dest window stores the given word VERBATIM at the low-24-bit
		//     linear offset: NO rop, NO color latch, NO plane mask, NO edge mask applied
		//     by MAME (probe_fillexact T1: color=0x12121212 + word 0xFFFFFFFF -> VRAM
		//     got 0xFFFFFFFF; T2: 0x0000FFFF -> 0x0000FFFF; rop/pmask/order all inert).
		//   - ONE trigger = ONE word; no span fan-out from BLT_GEOM (probe_span: one
		//     0xc0 store with an 8-word geom run changed exactly one word).
		//   - config[0x188]=0 / g_use_hw_blit_engine=0 on the real 19c, so the 0x40/
		//     0x80 latches, the 0x015c command and the 0x01c0/0x01c4/0x01c8 config regs
		//     are inert for the dest write. They are accepted-and-stored (for save-state
		//     and diagnostics) but NOT applied here as combine inputs.
		//
		// fg_pixel/fg_word are retained for the diagnostic traces below ONLY; they are
		// NOT used to synthesize the written word (the old fill-vs-copy fg synthesis is
		// gone).
		u32 const fg_pixel = (m_blt_func >> 8) & 0xff;
		u32 const fg_word  = fg_pixel * 0x01010101u;

		// Source operand (DIAGNOSTICS ONLY now). Reads are buffered in an ORDERED
		// FIFO in issue order (pushed on each 0x20/0x26 read). A sourced dest write
		// still POPS the oldest buffered word so the trace lines (glyphblt / stroke /
		// glyphcell) keep a meaningful "last source read" value, BUT the popped word
		// is NEVER the value written to VRAM any more - the written word is derived
		// entirely from the latched registers (see the lane-clip model below). On a
		// source-less op the FIFO is empty and src stays fg_word for the traces.
		u32 src;
		if (m_blt_src_q_head != m_blt_src_q_tail)
		{
			src = m_blt_src_q[m_blt_src_q_head % BLT_SRC_Q]; // pop oldest (diagnostics)
			m_blt_src_q_head++;
			m_blt_src_last = src;
			m_blt_src_valid = true;
			m_blt_src = src;                // reflect the consumed word (diagnostics)
		}
		else if (m_blt_src_seen)
		{
			// Sourced op whose FIFO is momentarily empty: keep the last read word as a
			// diagnostic value only. It is NOT written (the lane-clip model derives the
			// written word from registers, not from any source word).
			src = m_blt_src_last; // diagnostic value only (not stored)
			m_blt_src = src;
		}
		else
		{
			// Source-less op (m_blt_src_seen == false): no source read occurred. The
			// traces reference the constant foreground word.
			src = fg_word;
			m_blt_src = src;
		}

		// HARDWARE-PROVEN DEST-WRITE MODEL - TWO SOURCED OP CLASSES + FILL.
		// The POST-IMPLEMENTATION BOOT TRACE (probe-plan.md) showed the prior single
		// model (fg plane-combine lane-clip for ALL sourced ops) is CORRECT for glyph
		// ops but WRONG for copy ops. Sourced ops split by the BLT_FUNC "go" bit 0x10:
		//
		//   (1) GLYPH-DISPATCH class  (m_blt_glyph_armed, set by the per-row BLT_GEOM
		//       store in blt_geom_w): BLT_FUNC = fg<<16 | fg<<8 | rop | 0x10, carrying a
		//       real fg in bits 8..15 (0x000b0b13, 0x00090913, ...). PROVEN model (4 HW
		//       probe runs): the written word is the latched FOREGROUND word plane-
		//       combined with dst and CLIPPED to the BLT_GEOM byte lanes; the 0x20/0x26
		//       source word is INERT.  E2 pmask-combine: combined = (fg & pmask)|(dst &
		//       ~pmask); B1-B5 lane clip: per byte lane k in [start..end] result_lane =
		//       combined_lane, lanes outside [start..end] = dst; A1-A6 no per-bit mask.
		//       This fires on the 0x2e/0x28 word read-trigger that FOLLOWS each per-row
		//       BLT_GEOM store (spec option (b)); the trigger EA (`off`) is the dest
		//       cursor r2 (spec section 3). It is gated on the per-row ARM flag, NOT on
		//       m_blt_src_seen, because a glyph op may stream NO 0x20/0x26 source at all.
		//
		//   (2) COPY class  (m_blt_src_seen && !glyph-armed):
		//       BLT_FUNC = 0x00000003 / 0x00000007 / 0x0000000c - rop only, NO 0x10 go
		//       bit, fg field = 0. These are GENUINE source copies (VRAM->VRAM 0x26 or
		//       heap->VRAM 0x20: window moves, backing-store save/restore, relocating
		//       the pre-rendered text strip). The written value is the POPPED 0x20/0x26
		//       SOURCE WORD, NOT fg (writing fg=0 here erased content to black = the
		//       near-invisible-text bug). Plane-combine with dst ONLY if pmask != 0xff
		//       ((src & pmask)|(dst & ~pmask)); with pmask=0xff the copy is verbatim.
		//       Copies move whole words, so DO NOT lane-clip (verbatim-copy was correct
		//       for window moves). On FIFO underrun leave dst unchanged (no smear).
		//
		//   (3) SOURCE-LESS FILL  (m_blt_src_seen == false):
		//       proven verbatim foreground write (probe_fillexact / probe_span). pmask
		//       INERT, NO lane clip - the whole covered word is written as fg_word.
		//
		//   Lane->byte mapping is big-endian, matching screen_update (bits 31..24 =
		//   leftmost pixel x+0): lane 0..7 = byte0 (bits 31..24), 8..15 = byte1,
		//   16..23 = byte2, 24..31 = byte3 (rightmost). A byte lane k (0..3) is in range
		//   iff [k*8, k*8+7] intersects [start_lane, end_lane].
		u32 const pmask_byte  = m_blt_fg & 0xff;           // BLT_FGCOLOR plane/write mask
		u32 const pmask_word  = pmask_byte * 0x01010101u;
		u32 const start_lane  = 0x1fu - (m_blt_geom & 0x1f);
		u32 const end_lane    = (m_blt_geom >> 8) & 0x1f;

		// GLYPH-DISPATCH per-row store: the write is clocked here, at the 0x2e/0x28
		// word read-trigger that FOLLOWS each per-row BLT_GEOM store (spec section
		// 2(b), option (b)). The dest word address is this trigger's EA (`off` =
		// r2 = the engine's real per-row cursor, spec section 3), and the lane range
		// is the one the per-row store latched into m_blt_geom. m_blt_glyph_armed is
		// asserted by blt_geom_w when that store is a per-row glyph dest-arm. Gate on
		// the ARM flag, NOT on m_blt_src_seen: the glyph source word (0x20/0x26) is
		// INERT for this op class (probe E1/E3), and a glyph op can issue no source
		// read at all - gating on m_blt_src_seen dropped those rows into the verbatim-
		// fill branch and painted whole words instead of lane-clipped strokes (the
		// illegible-text / zero-glyph-stroke symptom spec section 2(b) explains).
		bool const glyph_dispatch = m_blt_glyph_armed;

		u32 result;
		if (glyph_dispatch)
		{
			// (1) GLYPH-DISPATCH: fg word plane-combined with dst, clipped to BLT_GEOM
			// lanes; out-of-range byte lanes keep dst unchanged.
			u32 const combined = (fg_word & pmask_word) | (dst & ~pmask_word);
			result = dst; // start from dst; overwrite only in-range byte lanes
			for (unsigned k = 0; k < 4; k++)
			{
				u32 const lane_lo = k * 8;
				u32 const lane_hi = lane_lo + 7;
				bool const in_range = (lane_lo <= end_lane) && (lane_hi >= start_lane);
				if (in_range)
				{
					// big-endian: byte lane 0 = bits 31..24 (leftmost pixel)
					u32 const shift = 24 - 8 * k;
					u32 const bmask = 0xffu << shift;
					result = (result & ~bmask) | (combined & bmask);
				}
			}

			// one-line geom-store-write log so the next boot trace shows the per-row
			// glyph pixel write firing, and confirms the spec section 3 dest-cursor
			// interpretation (the trigger EA `off` should step by `stride` between
			// rows and by 4 within a row). Capped with the strace diagnostics.
			//
			// Phase 1 (glyph-source-addr.md) SOURCE-ADDRESS FLAG for boot-trace
			// confirmation: the glyph write is REGISTER-DERIVED, not sourced from any
			// bitmap word. The hardware mask read at dest+0x08000000 (the 0x36 alias)
			// is side-effect-only (loads into r0/discard on HW); there is no real
			// glyph bitmap for MAME to read there, so this write must NOT source from
			// the dest cell (the SOURCE==DEST stripe bug in cursor-corruption-finding).
			// src_win/src_word below are the most-recent 0x20/0x26 ring value and are
			// INERT for this write - logged only so the boot trace proves the written
			// word tracks fg/pmask/[start,end], never that aliased source value. If the
			// boot trace ever shows result following src_word, the Phase 1 source
			// address interpretation is wrong and must be revisited.
			if (m_strace_logs < STRACE_MAX)
			{
				u8  src_win_mode = 0;
				u32 src_win_word = 0;
				u64 best_serial  = 0;
				for (unsigned n = 0; n < GLYPH_SRC_RING; n++)
				{
					glyph_src_evt const &e = m_glyph_src_ring[n];
					if (e.serial > best_serial)
					{
						best_serial  = e.serial;
						src_win_mode = e.mode;
						src_win_word = e.word;
					}
				}
				LOG("geomwr: off=0x%06x geom=0x%08x start=%u end=%u fg=0x%02x pmask=0x%02x "
					"dst=0x%08x result=0x%08x words=%u/%u src=reg-derived(no-bitmap) "
					"inert_src_win=0x%02x inert_src_word=0x%08x\n",
					off, m_blt_geom, start_lane, end_lane, fg_pixel, pmask_byte, dst, result,
					m_blt_glyph_written + 1, m_blt_glyph_words,
					src_win_mode, src_win_word);
			}

			// CHANGE 1: this arm paints only `words` word(s). Once the budget is spent,
			// DISARM so subsequent 0x2e triggers do NOT reuse this arm's lane clip (the
			// bug that stamped a 1-word arm's [start,end] onto ~16 consecutive words =
			// the fixed vertical stripe). The X server re-arms BLT_GEOM for the next
			// word/row; that fresh arm re-enables the glyph write with its own range.
			if (++m_blt_glyph_written >= m_blt_glyph_words)
				m_blt_glyph_armed = false;
		}
		else if (m_blt_src_seen)
		{
			// (2) COPY: write the popped SOURCE word, NOT fg. On FIFO underrun (no real
			// source word delivered for this write) leave dst unchanged (no smear).
			// m_blt_src_valid is set true above only when a word was actually popped
			// this write; otherwise src holds a stale diagnostic value we must not store.
			if (m_blt_src_valid)
			{
				// pmask plane-combine applies only when not all planes write; with
				// pmask=0xff (pmask_word=0xffffffff) this reduces to a verbatim copy.
				// Copies move whole words - NO lane clipping.
				result = (src & pmask_word) | (dst & ~pmask_word);
			}
			else
			{
				result = dst; // underrun: leave dst unchanged (no smear)
			}
		}
		else
		{
			// (3) SOURCE-LESS FILL fallback (normally handled by the edge-marker fill model
			// above).
			result = fg_word;
		}

		// Lane selection follows the CPU ACCESS WIDTH, not a per-word BLT_GEOM mask.
		// This is a legitimate CPU-access-width artifact (the X server issues
		// ld/ld.h/ld.b of the exact width for each lane group), NOT a hardware
		// combine. In this MAME big-endian 32-bit space the lowest address maps to
		// the most-significant byte lane (matching screen_update, where BIT(pixel,24,8)
		// is the leftmost pixel x+0):
		//   ld.b +0 -> mem_mask 0xFF000000 (bits 31..24, pixel x+0, leftmost)
		//   ld.b +1 -> mem_mask 0x00FF0000 (bits 23..16, pixel x+1)
		//   ld.b +2 -> mem_mask 0x0000FF00 (bits 15..8,  pixel x+2)
		//   ld.b +3 -> mem_mask 0x000000FF (bits 7..0,   pixel x+3, rightmost)
		//   ld.h +0 -> 0xFFFF0000   ld.h +2 -> 0x0000FFFF   ld -> 0xFFFFFFFF
		//
		//   0x2e: full word -> write all four lanes (write_mask = 0xFFFFFFFF).
		//   0x36: ragged left/right edge trim (read with ld.h/ld.b) -> write only
		//         the byte lanes covered by mem_mask.
		u32 const write_mask = ((mode == 0x36 || mode == 0x30)) ? mem_mask : 0xffff'ffffu;

		// ---- GLYPH-DISPATCH BEFORE/AFTER TRACER ('strace' - "the S of Sort") ----
		// Targeted one-shot tracer for the GLYPH-DISPATCH op class (BLT_FUNC go bit
		// 0x10 set) that lands in the top menu-bar band (y < 40) where "Sort" is
		// drawn. This gate skips the early background fills and zero-staging copies
		// that saturate the glyphblt/optx caps, so the ring captures the actual 'S'
		// draw. For each such op: dest off (x,y), BLT_FUNC + decoded fg, BLT_FGCOLOR
		// pmask, BLT_GEOM + decoded start/end lanes + in-range byte lanes, the latched
		// 1bpp source word from the 0x20/0x26 ring, and the VRAM word BEFORE and AFTER
		// the store. If text is still illegible, these lines give exact per-glyph-op
		// before/after VRAM + registers from a single boot. Diagnostics only; the cap
		// is separate from m_glyphblt_logs so neither starves the other.
		{
			u32 const sx = off % 0x800;
			u32 const sy = off / 0x800;
			// Capture only REAL GLYPH STROKES, not background fills: require a source
			// read this op (m_blt_src_seen, the 1bpp font stream) AND a foreground
			// index that is NOT one of the background/fill indices (0x00/0x01/0x02)
			// that the menu-bar rectangle fills use. This finally skips the fills that
			// saturated every prior cap. Full screen (text is in the dialog too).
			bool const text_fg = (fg_pixel != 0x00 && fg_pixel != 0x01 && fg_pixel != 0x02);
			if (glyph_dispatch && m_blt_src_seen && text_fg &&
				sy < 1024 && sx < 1280 && m_strace_logs < STRACE_MAX)
			{
				m_strace_logs++;
				// what actually lands in VRAM for this access (post write_mask merge)
				u32 const landed = (result & write_mask) | (dst & ~write_mask);
				char sbin[33];
				LOG("strace: [%u] mode=0x%02x off=0x%06x x=%u y=%u "
					"BLT_FUNC=0x%08x fg=0x%02x pmask(blt_fg)=0x%02x\n"
					"strace:   BLT_GEOM=0x%08x start_lane=%u end_lane=%u in_range_bytes=[%c%c%c%c]\n"
					"strace:   src(1bpp 0x20/0x26)=0x%08x bin=%s src_valid=%d\n"
					"strace:   dst BEFORE=0x%08x  result AFTER=0x%08x  mem_mask=0x%08x write_mask=0x%08x\n",
					m_strace_logs, mode, off, sx, sy,
					m_blt_func, fg_pixel, pmask_byte,
					m_blt_geom, start_lane, end_lane,
					(start_lane <= 7u)                     ? '0' : '-',
					(end_lane >= 8u  && start_lane <= 15u) ? '1' : '-',
					(end_lane >= 16u && start_lane <= 23u) ? '2' : '-',
					(end_lane >= 24u && start_lane <= 31u) ? '3' : '-',
					src, blt_bin32(src, sbin), m_blt_src_valid ? 1 : 0,
					dst, landed, mem_mask, write_mask);
			}
		}

		// ---- GLYPH-BLIT TRACE ('glyphblt') ----------------------------------
		// Capture the blitter ops drawing into the menu-bar text region so we can
		// see the rop, fg/bg and source feeding real on-screen text. Derived x,y
		// are for human reading only (the pixel lands at the RAW linear offset
		// m_vram[off>>2], NOT at any x=off%0x800 fiction). Also dump the recent
		// 0x20/0x26 source-window reads from the rolling buffer that fed this op.
		{
			u32 const gx = off % 0x800;
			u32 const gy = off / 0x800;
			// Capture ONLY sourced ops (m_blt_src_seen) so the 2000 cap fills with
			// actual GLYPH STROKES instead of saturating on the menu-bar background
			// FILLS (arm_pc 0x0412cde8, source-less). The near-empty-text symptom is
			// in the sourced glyph/copy path, which is what we must see. Diagnostics only.
			if (m_blt_src_seen && gy < 1024 && gx < 1280 && m_glyphblt_logs < 2000)
			{
				m_glyphblt_logs++;
				char const *srcfrom = m_blt_src_valid ? "latched(0x20/0x26)" : "fg_fallback";
				LOG("glyphblt: mode=0x%02x off=0x%06x x=%u y=%u arm_pc=0x%08x func=0x%08x rop=0x%x "
					"pmask(blt_fg)=0x%08x fg_pixel=0x%02x fg_word=0x%08x "
					"src=0x%08x src_from=%s src_valid=%d src_seen=%d dst=0x%08x result=0x%08x "
					"mem_mask=0x%08x write_mask=0x%08x\n",
					mode, off, gx, gy, m_blt_arm_pc, m_blt_func, func,
					m_blt_fg, fg_pixel, fg_word,
					src, srcfrom, m_blt_src_valid ? 1 : 0, m_blt_src_seen ? 1 : 0, dst, result,
					mem_mask, write_mask);
				// lane-clip diagnostic: show the LIVE geom and the decoded [start,end]
				// lane range this dest write clipped to, plus which byte lanes were
				// in-range. If interior words of a multi-word row show a narrow range
				// (so most lanes keep dst), that is the "almost no ink" bug.
				LOG("glyphblt:   geom=0x%08x start_lane=%u end_lane=%u in_range_bytes=[%c%c%c%c]\n",
					m_blt_geom, start_lane, end_lane,
					(start_lane <= 7u)                     ? '0' : '-',
					(end_lane >= 8u  && start_lane <= 15u) ? '1' : '-',
					(end_lane >= 16u && start_lane <= 23u) ? '2' : '-',
					(end_lane >= 24u && start_lane <= 31u) ? '3' : '-');

				// dump the rolling source-read buffer in chronological order so the
				// 0x20 (heap) / 0x26 (VRAM) read that fed this op is visible.
				for (unsigned n = 0; n < GLYPH_SRC_RING; n++)
				{
					glyph_src_evt const &e =
						m_glyph_src_ring[(m_glyph_src_ring_pos + n) % GLYPH_SRC_RING];
					if (e.serial == 0)
						continue;
					LOG("glyphblt:   srcread[%llu] mode=0x%02x off=0x%06x word=0x%08x\n",
						(unsigned long long)e.serial, e.mode, e.off, e.word);
				}
			}
		}

		// ---- GLYPH-STROKE TRACE ('stroke') + ONE-SHOT 'glyphcell' -----------
		// Retarget the glyph trace onto the STROKE pass: menu-bar dest writes whose
		// SOURCE is a real fetched source word (src_valid == true), i.e. src came
		// from a 0x20 heap read or a 0x26 VRAM read - NOT the fg_fallback used by the
		// background fill. For each such write, print the latched source word in
		// BINARY and the (write-masked) result that actually lands in VRAM as 4 index
		// bytes, so the 32-bit-source -> 4-dest-pixel mapping is directly visible.
		//
		// The glyphcell one-shot (below) is armed the first time this fires with a
		// 1bpp-looking source, and records the next ~32 blitter accesses end to end.
		{
			u32 const gx = off % 0x800;
			u32 const gy = off / 0x800;
			// Widened to the full visible screen (was gy<=17 && gx<480) so dialog/
			// button glyph strokes are captured, not just the menu bar. Diagnostics only.
			bool const in_band = (gy < 480 && gx < 640);

			if (in_band && m_blt_src_valid)
			{
				// what actually lands in VRAM for this access (post write_mask)
				u32 const written = (result & write_mask) | (dst & ~write_mask);

				// identify the source window that produced the latch: scan the
				// rolling source-read ring for the most recent entry (0x20 heap or
				// 0x26 VRAM). Mode 0x20 == read from CPU AS_DATA heap; 0x26 == VRAM.
				u8 src_win_mode = 0;
				offs_t src_win_off = 0;
				u64 best_serial = 0;
				for (unsigned n = 0; n < GLYPH_SRC_RING; n++)
				{
					glyph_src_evt const &e = m_glyph_src_ring[n];
					if (e.serial > best_serial)
					{
						best_serial = e.serial;
						src_win_mode = e.mode;
						src_win_off = e.off;
					}
				}

				u32 const ctrl_nibble = (m_blt_func >> 4) & 0x0f; // claimed 1bpp-expand signal
				u32 const fg_hi_8_15  = (m_blt_func >> 8) & 0xff;
				u32 const fg_hi_16_23 = (m_blt_func >> 16) & 0xff;

				if (m_stroke_logs < 2000)
				{
					m_stroke_logs++;
					char sbin[33];
					LOG("stroke: mode=0x%02x dst_off=0x%06x x=%u y=%u "
						"src_win=0x%02x src_win_off=0x%06x\n"
						"stroke:   BLT_FUNC=0x%08x rop(0..3)=0x%x ctrl(4..7)=0x%x "
						"fg(8..15)=0x%02x fg(16..23)=0x%02x\n"
						"stroke:   blt_fg(pmask)=0x%08x mem_mask=0x%08x write_mask=0x%08x\n"
						"stroke:   src_word =0x%08x  bin=%s\n"
						"stroke:   dst_word =0x%08x  result=0x%08x\n"
						"stroke:   written  =0x%08x  -> idx bytes [%02x %02x %02x %02x] "
						"(x+0 x+1 x+2 x+3)\n",
						mode, off, gx, gy, src_win_mode, src_win_off,
						m_blt_func, func, ctrl_nibble, fg_hi_8_15, fg_hi_16_23,
						m_blt_fg, mem_mask, write_mask,
						src, blt_bin32(src, sbin),
						dst, result,
						written,
						(written >> 24) & 0xff, (written >> 16) & 0xff,
						(written >> 8) & 0xff, written & 0xff);
				}

				// arm the one-shot glyphcell capture on the first stroke write
				if (!m_glyphcell_armed && !m_glyphcell_done)
				{
					m_glyphcell_armed = true;
					m_glyphcell_count = 0;
					LOG("glyphcell: ==== BEGIN one-shot glyph-cell capture ==== "
						"first stroke at dst_off=0x%06x x=%u y=%u src_win=0x%02x\n",
						off, gx, gy, src_win_mode);
				}
			}

			// record this dest write into the glyphcell capture window (even for the
			// first arming write, so the sequence shows the paired source->dest)
			if (m_glyphcell_armed)
			{
				u32 const written = (result & write_mask) | (dst & ~write_mask);
				char sbin[33];
				LOG("glyphcell: [%2u] DEST mode=0x%02x off=0x%06x x=%u y=%u "
					"src_valid=%d\n"
					"glyphcell:      src=0x%08x bin=%s\n"
					"glyphcell:      result=0x%08x written=0x%08x idx[%02x %02x %02x %02x]\n",
					m_glyphcell_count, mode, off, gx, gy, m_blt_src_valid ? 1 : 0,
					src, blt_bin32(src, sbin),
					result, written,
					(written >> 24) & 0xff, (written >> 16) & 0xff,
					(written >> 8) & 0xff, written & 0xff);
				if (++m_glyphcell_count >= 32)
				{
					m_glyphcell_armed = false;
					m_glyphcell_done = true;
					LOG("glyphcell: ==== END one-shot glyph-cell capture ====\n");
				}
			}
		}

		// before/after op-transcript: record the dest write with the VRAM word
		// BEFORE and AFTER the store. Mark the op as in-band if the write lands in
		// the leftmost menu-bar region where "Sort" is drawn (small y, small x).
		u32 const before_word = dw;
		// Every dest write stores: the lane-clip model already leaves out-of-range
		// byte lanes equal to dst inside result, so there is no suppressed/no-op case.
		u32 const after_word  = (result & write_mask) | (dst & ~write_mask);
		{
			u32 const wx = off % 0x800;
			u32 const wy = off / 0x800;
			// menu-bar "Sort" band: top strip (y<40) and leftmost labels (x<256).
			if (wy < 40 && wx < 256)
			{
				m_op_tx_in_band = true;
				// staging-source lock: the first time a sourced copy op targets the
				// menu-bar band, lock its accumulated 0x26 source range + stride as the
				// staging pixmap to dump at the settled frame. One-shot (first op wins).
				if (!m_stagesrc_captured && m_stagesrc_op_has26 &&
					m_stagesrc_op_max > m_stagesrc_op_min)
				{
					m_stagesrc_captured = true;
					m_stagesrc_base = m_stagesrc_op_min;
					m_stagesrc_max  = m_stagesrc_op_max;
					// fall back to a 0x40 (64-byte) stride if no multi-word jump was seen
					m_stagesrc_stride = m_stagesrc_op_stride ? m_stagesrc_op_stride : 0x40;
					LOG("stagesrc: LOCKED staging source base=0x%06x max=0x%06x stride=0x%x "
						"from menu-bar copy op (arm_pc=0x%08x)\n",
						m_stagesrc_base, m_stagesrc_max, m_stagesrc_stride, m_blt_arm_pc);
				}
			}
			if (m_op_tx_ops_done < OP_TX_MAX_OPS)
			{
				if (m_op_tx_n < OP_TX_MAX_EVTS)
					m_op_tx[m_op_tx_n++] =
						op_evt{ 1, mode, off, before_word, after_word, wx, wy };
				else
					m_op_tx_overflow = true;
			}
		}

		// Store the computed result with the ragged-edge (0x36 CPU-access-width)
		// write_mask. The lane-clip model already set out-of-range byte lanes to dst,
		// so this is an unconditional store (no underrun suppression any more).
		dw = (result & write_mask) | (dst & ~write_mask);

		// ---- stageprod: PRODUCER watchpoint (blitter dest write into 1bpp band) ---
		// Observe only — the store above is unchanged. Not gated by glyph_dispatch /
		// m_blt_src_seen: any blitter op class that targets the staging band is a
		// candidate producer. Dump the most-recent 0x20/0x26 source-window read from
		// m_glyph_src_ring (the font 1bpp bits / font-data pointer the user wants).
		if (off >= STAGE_LO && off < STAGE_HI && m_stageprod_logs < STAGEPROD_LOG_CAP)
		{
			++m_stageprod_logs;
			u32 const stored = dw; // == after_word, the committed word
			// most-recent source-window read (highest serial), mirroring the stroke tracer
			u8     src_win_mode = 0;
			offs_t src_win_off  = 0;
			u32    src_win_word = 0;
			u64    best_serial  = 0;
			for (unsigned n = 0; n < GLYPH_SRC_RING; n++)
			{
				glyph_src_evt const &e = m_glyph_src_ring[n];
				if (e.serial > best_serial)
				{
					best_serial  = e.serial;
					src_win_mode = e.mode;
					src_win_off  = e.off;
					src_win_word = e.word;
				}
			}
			LOG("stageprod: path=blt pc=0x%08x mode=0x%02x off=0x%06x vram=0x%08x "
				"dst=0x%08x result=0x%08x stored=0x%08x write_mask=0x%08x "
				"src_win=0x%02x src_win_off=0x%06x src_word=0x%08x\n",
				m_cpu->pcbase(), mode, off, 0x0e000000u | off,
				dst, result, stored, write_mask,
				src_win_mode, src_win_off, src_win_word);
		}

		// (No read-after-write op-boundary drain here anymore: the per-op boundary is
		// now the BLT_FUNC arm write in blt_func_w, which resets the source pipeline
		// cleanly. The old mid-fill drain re-armed descriptor words and caused the
		// stripe regression.)

		return 0;
	}

	default:
		return 0;
	}
}

u32 ncd88k_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// ---- SETTLED-FRAME DETECTION (drives ALL the one-shot diagnostics) ------
	// Frame 300 is WAY too early - it lands in the ROM boot monitor, not the X
	// server login chooser (the ROM renders perfectly; the chooser is what we need
	// to inspect). So trigger every content dump + the auto-snapshot on the SAME
	// content signal: wait until the hardware blitter has drawn a lot (only the X
	// server uses it; the ROM draws via direct CPU writes) AND then gone QUIET for
	// ~30 consecutive frames (drawing finished, chooser fully painted). This single
	// `settled` flag gates the textdump, clutdump, solidwords and snapshot so they
	// all describe the identical, fully-drawn chooser frame.
	bool settled = false;
	{
		u64 const blt = m_vramblt_count;
		if (blt == m_last_snap_blt)
			m_snap_idle_frames++;
		else
			m_snap_idle_frames = 0;
		m_last_snap_blt = blt;
		if (blt >= 200000 && m_snap_idle_frames == 30 && m_snap_shots < 3)
		{
			m_snap_shots++;
			settled = true;
			LOG("autosnap: SETTLED frame=%llu blitter_writes=%llu (shot %u) - dumping all diagnostics + snapshot now\n",
				(unsigned long long)m_screen->frame_number(), (unsigned long long)blt, m_snap_shots);
		}
	}

	// ---- GROUND-TRUTH VRAM TEXT-REGION DUMP (on a settled chooser frame) ----
	// Dump the actual 8bpp indices over known text strips. The top-left MENU BAR is
	// always at y=0..17 / x=0..479, the reliable anchor. A second lower strip is a
	// best-effort guess at the dialog title row.
	if (settled)
	{
		dump_text_region(0, 0, 480, 18, "menubar");     // 'Console Login Terminals ...'

		// ---- AUTO-LOCATE THE CHOOSER WINDOW (find 'Sort') -------------------
		// We do NOT know the VRAM y of the Login Chooser dialog (the 'Sort' word is
		// at its top-left). Instead of guessing y=300, scan the whole framebuffer
		// for horizontal bands that contain text: a row "has text" if, over the
		// left 900 px, there are a handful of pixels that differ from the row's
		// dominant (background) index but do not fill the row (glyph strokes, not a
		// filled bar). Report the first few such bands below the menu bar and dump
		// each as an art map so the real dialog text (incl. 'Sort') is readable.
		{
			LOG("findtext: scanning for text bands (y=24..1023) below the menu bar\n");
			u32 bands_found = 0;
			u32 y = 24;
			while (y < 1024 && bands_found < 8)
			{
				u32 hist[256] = { 0 };
				u32 const scan_w = 900;
				for (u32 x = 0; x < scan_w && x < 1280; x++)
				{
					offs_t const off = u32(y) * 0x800u + x;
					u8 const pix = u8(m_vram[off >> 2] >> (24 - 8 * (x & 3)));
					hist[pix]++;
				}
				u32 bg = 0, bgc = 0;
				for (u32 v = 0; v < 256; v++)
					if (hist[v] > bgc) { bgc = hist[v]; bg = v; }
				u32 const total = (scan_w < 1280) ? scan_w : 1280;
				u32 const nonbg = total - bgc;
				bool const is_text = (nonbg >= 6) && (nonbg <= total * 2 / 3);
				if (is_text)
				{
					u32 first_x = 0xffffffff, last_x = 0;
					for (u32 x = 0; x < scan_w && x < 1280; x++)
					{
						offs_t const off = u32(y) * 0x800u + x;
						u8 const pix = u8(m_vram[off >> 2] >> (24 - 8 * (x & 3)));
						if (pix != u8(bg)) { if (first_x == 0xffffffff) first_x = x; last_x = x; }
					}
					LOG("findtext: BAND y=%u bg=%u nonbg=%u first_x=%u last_x=%u\n",
						y, bg, nonbg, first_x, last_x);
					u32 const dx = (first_x > 8) ? first_x - 8 : 0;
					dump_text_region(dx, y, 320, 16, "findband");
					bands_found++;
					y += 16;
				}
				else
				{
					y++;
				}
			}
			LOG("findtext: done, %u band(s) reported\n", bands_found);
		}

		// ---- VALIDATE THE PRE-RENDERED STAGING SOURCE ('stagesrc') ----------
		// Dump the off-screen staging pixmap the menu-bar copy reads FROM, using its
		// own stride, as an art map. If it already spells "Sort", the residual
		// illegibility is in the COPY (the one-word rotation); if the staging bitmap
		// is itself garbled, the bug is UPSTREAM in how the X server pre-renders the
		// glyphs. One-shot.
		// Only dump once the staging source has actually been LOCKED by a menu-bar
		// copy op; otherwise the one-shot would fire on an early settled frame before
		// any copy happened and waste the single shot. Keep retrying on later settled
		// frames until a source is locked.
		if (!m_stagesrc_dumped && m_stagesrc_captured)
		{
			m_stagesrc_dumped = true;
			dump_staging_source();
		}

		// render the captured depth-1 Sort-class glyph pixmaps (shows S-o-r-t)
		if (!m_glyphcells_dumped && m_glyphcell_fb_n > 0)
		{
			m_glyphcells_dumped = true;
			dump_glyph_cells();
		}
	}

	// ---- RAMDAC / Bt458 CLUT CONTENTS DUMP (on a settled chooser frame, Q1) -
	// At the same late frame, dump the RGB the Bt458 CLUT currently holds for the
	// indices the menubar/dialog actually use (0,1,2,5 are the legible foreground/
	// background indices seen in textdump[menubar]) plus 0..15 and a few higher
	// probes. We read back the SAME value screen_update composes - pen_color(i),
	// i.e. the pen set by bt45x_rgb_device_base::palette_w after each B write - so
	// this reflects the COMPOSED PEN, not the raw per-component CLUT registers
	// (the Bt458 device exposes no public raw-CLUT accessor). This is a pure read
	// of the palette interface; it touches no device write-address state.
	// Interpretation: distinct, sensible colors for 0/1/5 => palette is fine and
	// the corruption is elsewhere; black/white/near-identical/all-zero for the
	// foreground indices => the palette-load path (prime suspect: the dual
	// byte-lane alias Q2) is the bug.
	if (settled)
	{
		LOG("clutdump: Bt458 CLUT composed pens at frame %llu (pen_color(i); reflects stored RGB)\n",
			(unsigned long long)m_screen->frame_number());
		static int const probes[] = {
			0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
			16, 31, 63, 85, 127, 128, 170, 200, 254, 255
		};
		for (int idx : probes)
		{
			rgb_t const c = m_ramdac->pen_color(u8(idx));
			LOG("clutdump: idx=%3d  R=0x%02x G=0x%02x B=0x%02x  (0x%06x)\n",
				idx, c.r(), c.g(), c.b(),
				(unsigned)((c.r() << 16) | (c.g() << 8) | c.b()));
		}

		// ---- SOLID-REGION VRAM RAW-WORD DUMP (one-shot, Q3) -----------------
		// A striped SOLID fill is the user's key complaint. A solid fill is a
		// source-less rop writing one repeated index byte, so it CANNOT stripe in
		// VRAM due to any source-pipeline bug. Dump the RAW 32-bit VRAM words over
		// a strip of a known solid area so uniform-vs-striped is unambiguous at the
		// byte level (dump_text_region collapses to a bg/# art map; here we print
		// the actual words). If every word is one repeated byte (e.g. 0x01010101)
		// the fill IS solid in VRAM and any on-screen stripe is a screen_update
		// lane / CLUT problem (a single index cannot stripe through one CLUT
		// entry). If the words alternate (e.g. 0x01000100) the fill is striped in
		// VRAM and the blitter write path is still wrong.
		auto dump_solid_words = [this](u32 x0, u32 y0, u32 w, u32 rows, char const *tag)
		{
			LOG("solidwords[%s]: region x=%u..%u y=%u..%u (raw VRAM u32, big-endian lanes = x+0..x+3)\n",
				tag, x0, x0 + w - 1, y0, y0 + rows - 1);
			for (u32 y = y0; y < y0 + rows && y < 1024; y++)
			{
				std::string line;
				for (u32 x = x0; x < x0 + w && x < 1280; x += 16)
				{
					offs_t const off = u32(y) * 0x800u + x;
					line += util::string_format(" %08x %08x %08x %08x",
						m_vram[(off + 0) >> 2], m_vram[(off + 4) >> 2],
						m_vram[(off + 8) >> 2], m_vram[(off + 12) >> 2]);
				}
				LOG("solidwords[%s]: y=%3u%s\n", tag, y, line.c_str());
			}
		};
		// Menubar background band (y=0..5) - a known solid region at a known place;
		// plus the best-effort dialog-background strip used by dialogguess.
		dump_solid_words(0, 0, 64, 6, "menubarbg");
		dump_solid_words(0, 300, 64, 6, "dialogbg");

	}

	// DIAGNOSTIC: on the SAME settled frame, auto-save a native screenshot the way
	// the F12 UI key does, WITHOUT a keypress (the NCD has an emulated keyboard, so
	// MAME routes F12 to the guest). Writes snap/ncd19c/<n>.png of the raw 1280x1024
	// framebuffer (-snapview native -snapsize auto): pixel-exact, no host scaling,
	// describing the identical frame as the textdump/clutdump/solidwords above.
	if (settled)
		machine().video().save_active_screen_snapshots();

	u32 const *pixel_pointer = m_vram;

	for (int y = screen.visible_area().top(); y <= screen.visible_area().bottom(); y++)
	{
		for (int x = screen.visible_area().left(); x <= screen.visible_area().right(); x += 4)
		{
			u32 const pixel_data = *pixel_pointer++;

			bitmap.pix(y, x + 0) = m_ramdac->pen_color(BIT(pixel_data, 24, 8));
			bitmap.pix(y, x + 1) = m_ramdac->pen_color(BIT(pixel_data, 16, 8));
			bitmap.pix(y, x + 2) = m_ramdac->pen_color(BIT(pixel_data, 8, 8));
			bitmap.pix(y, x + 3) = m_ramdac->pen_color(BIT(pixel_data, 0, 8));
		}

		// compensate by 2048 - 1280 pixels per line
		pixel_pointer += 0xc0;
	}

	return 0;
}

u32 ncdmcx_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	u32 const *pixel_pointer = m_vram;

	for (int y = screen.visible_area().top(); y <= screen.visible_area().bottom(); y++)
	{
		for (int x = screen.visible_area().left(); x <= screen.visible_area().right(); x += 4)
		{
			u32 const pixel_data = *pixel_pointer++;

			bitmap.pix(y, x + 0) = m_ramdac->pen_color(BIT(pixel_data, 24, 8));
			bitmap.pix(y, x + 1) = m_ramdac->pen_color(BIT(pixel_data, 16, 8));
			bitmap.pix(y, x + 2) = m_ramdac->pen_color(BIT(pixel_data, 8, 8));
			bitmap.pix(y, x + 3) = m_ramdac->pen_color(BIT(pixel_data, 0, 8));
		}
	}

	return 0;
}

void ncd88k_base::timer_update()
{
	if ((m_tmr_ctrl & 0x0100) && m_tmr_period)
	{
		// The firmware's companion interval timer derives from a 10 MHz reference
		// (Xncd19c FUN_041e0160: 10000000/(period<<1)), so drive the periodic tick
		// from the same base rather than the earlier unverified 20MHz/64 guess.
		// TODO: calibrate the exact divisor against the nono oracle by watching the
		// X-server clock globals (DAT_08094bf0 / DAT_080a2710) advance at real time.
		attotime const period = attotime::from_ticks(m_tmr_period, 10'000'000);
		LOG("timer_update: enabled ctrl=0x%04x period=0x%04x -> %s\n", m_tmr_ctrl, m_tmr_period, period.as_string());
		m_timer->adjust(period, 0, period);
	}
	else
	{
		LOG("timer_update: disabled ctrl=0x%04x period=0x%04x\n", m_tmr_ctrl, m_tmr_period);
		m_timer->reset();
	}
}

void ncd88k_base::timer_tick(s32 param)
{
	// The glue PROGRAMMABLE timer (regs 0x01dc/0x01e0) is NOT the periodic scheduler
	// clock - that is the latched ~70 Hz bit-4 vsync tick in vblank_w(). The programmable timer
	// is a general-purpose interval source: the ROM arms LANCE-related timing on bit 6
	// and the X server's one-shot interval-timer handler (FUN_041e0160) reads bit 6.
	// Keep it on bit 6 as the stock driver did.
	irq_w<6>(1);
}

void ncd88k_base::vblank_w(int state)
{
	// Vertical-retrace interrupt on glue bit 4 (0x10). Latched: SET m_int bit 0x10 on
	// the leading edge of vblank only; do NOT clear it when vblank ends. Real hardware
	// latches the vsync interrupt until the firmware acks it (ctl_w, control bit 0x04 ->
	// m_int &= ~0x10). A self-clearing level would drop ticks that begin and end while
	// the X server has bit 4 masked at raised spl, starving its scheduler.
	if (state)
		irq_w<4>(1);
}

TIMER_CALLBACK_MEMBER(ncd88k_base::eeprom_settle)
{
	// Apply the settled DUART output-port byte to the eeprom exactly once, so the
	// edge-triggered CS/DI/CLK inputs only see clean transitions (a complete
	// Microwire frame) rather than the transient between the two OPR writes.
	m_eeprom->di_write(BIT(m_eeprom_opr, 4));
	m_eeprom->clk_write(BIT(m_eeprom_opr, 6));
	m_eeprom->cs_write(BIT(m_eeprom_opr, 5));
}

void ncdmcx_state::vreg0_w(u32 data)
{
	LOG("%s: vreg0_w 0x%08x\n", machine().describe_context(), data);
}

void ncd88k_base::vreg1_w(u32 data)
{
	LOG("%s: vreg1_w 0x%08x\n", machine().describe_context(), data);

	unsigned const width = (BIT(data, 24, 8) + 1) * 8;
	unsigned const height = BIT(data, 4, 12) + 1;
	// TODO: low 4 bits: 3==640x480, 4==800x600, 5==1024x768, 7=1152x900

	if (data ^ m_vreg[1])
	{
		LOG("video mode %ux%u\n", width, height);
		// TODO: figure out video timing parameters from ICD and other registers.
		// Use ~70 Hz vertical refresh to match the firmware's 70 Hz hardclock and the
		// set_raw() 70 Hz comment (the bit-4 vsync tick in vblank_w() is this rate).
		m_screen->configure(width + 400, height + 40, rectangle(0, width - 1, 0, height - 1), attotime::from_hz(70));

		m_vreg[1] = data;
	}
}

void ncdmcx_state::vreg2_w(u32 data)
{
	/*
	 * The value read from the video connector ID0..ID3 pins depends upon the
	 * monitor itself and the upper two bits of this register. Monitor ID bits
	 * are encoded in ioport_value using 2 bits each, and when read back with
	 * different values in the upper 2 bits of this register, are decoded by
	 * the firmware as follows:
	 *
	 *  IDn  Readback    Decoding
	 *   0   constant 0  '0'
	 *   1   constant 1  '1'
	 *   2   == bit 30   'H' (hsync?)
	 *   3   == bit 31   'V' (vsync?)
	 *
	 * The decoded characters are appended into a 32 bit integer and compared
	 * against various monitor types by the firmware. Tested combinations and
	 * the corresponding display modes presented are:
	 *
	 *   ID   Default        Others
	 *  1H0H  1024x768@70Hz  640x480@60/72/75Hz, 800x600@60/72/75Hz, 1024x768@60/75NCD/75Hz, 1152x900@66/72Hz
	 *  1H00  1024x768@70Hz  1024x768@75NCD/75Hz, 1152x900@66/72Hz
	 *  110H  1024x768 70Hz  640x480@60/72/75Hz, 800x600@60/72/75Hz, 1024x768@60/75NCD/75Hz, 1152x900@66/72Hz
	 *  1H01  1024x746 75Hz  1024x768@75NCD, 1152x900@66/72Hz
	 *  1H1H  1152x900 66Hz  1152x900@66Hz Greyscale
	 *  1HH1  1152x900 76Hz  1152x900@76Hz Greyscale
	 *  1H10  1152x900 66Hz  1152x900@66Hz Greyscale
	 *  1H11  1152x900 66Hz  1152x900@66Hz Greyscale
	 */

	LOG("%s: vreg2_w 0x%08x\n", machine().describe_context(), data);

	// refresh monitor identification bits
	u32 const monitor = m_monitor->read();
	m_mid = 0;

	for (unsigned bit = 0; bit < 4; bit++)
	{
		switch (BIT(monitor, bit * 2, 2))
		{
		case 0:
			// constant 0
			break;
		case 1:
			// constant 1
			m_mid |= 1U << bit;
			break;
		case 2:
			// == bit 30 (hsync?)
			if (BIT(data, 30))
				m_mid |= 1U << bit;
			break;
		case 3:
			// == bit 31 (vsync?)
			if (BIT(data, 31))
				m_mid |= 1U << bit;
			break;
		}
	}

	m_vreg[2] = data;
}

template <unsigned N> void ncd88k_base::irq_w(int state)
{
	if (state)
		m_int |= 1U << N;
	else
		m_int &= ~(1U << N);

	m_cpu->set_input_line(INPUT_LINE_IRQ0, bool(m_int & m_msk));
}

void ncd88k_state::kbd_irq()
{
	irq_w<1>(m_kbd ? 1 : 0);
}

void ncdmcx_state::kbd_irq()
{
	// the keyboard summary is gated by bit 0 of the second interrupt mask
	irq_w<7>((m_kbd & 0xc0) && (m_msk2 & 0x01));
}

void ncdmcx_state::kbd_ctrl_w(u8 data)
{
	LOG("kbd_ctrl_w 0x%02x (%s)\n", data, machine().describe_context());

	m_kbd &= ~(data & 0xc0);

	kbd_irq();
}

ROM_START(ncd19c)
	ROM_REGION32_BE(0x40000, "prom", 0)
	// These dumps have very strange lengths. The actual ROMs should be standard EEPROM types.
	//ROM_LOAD16_BYTE("ncd19c-e.rom", 0x0000, 0xb000, CRC(01e31b42) SHA1(28da6e4465415d00a739742ded7937a144129aad) BAD_DUMP)
	//ROM_LOAD16_BYTE("ncd19c-o.rom", 0x0001, 0xb000, CRC(dfd9be7c) SHA1(2e99a325b039f8c3bb89833cd1940e6737b64d79) BAD_DUMP)

	ROM_SYSTEM_BIOS(0, "v2.7.3", "v2.7.3")
	ROMX_LOAD("ncd88k_mcx_bm__v2.7.3_b0e.u3",  0x0000, 0x20000, CRC(70305680) SHA1(b10b250fe319e823cff28ba7b449b0a40755f5a2), ROM_BIOS(0) | ROM_SKIP(1))
	ROMX_LOAD("ncd88k_mcx_bm__v2.7.3_b0o.u14", 0x0001, 0x20000, CRC(fc066464) SHA1(fa894de56b77bd4bc619040a2cf3a0d260914727), ROM_BIOS(0) | ROM_SKIP(1))

	ROM_SYSTEM_BIOS(1, "v2.6.0", "v2.6.0")
	ROMX_LOAD("ncd88k_mcx_bm__v2.6.0_b0e.u3",  0x0000, 0x20000, CRC(99644196) SHA1(d5091fd4f096000de4970ae778112ff3c01ac340), ROM_BIOS(1) | ROM_SKIP(1))
	ROMX_LOAD("ncd88k_mcx_bm__v2.6.0_b0o.u14", 0x0001, 0x20000, CRC(db2ed336) SHA1(8be4e08bf097d2b85be84da62b2a24c6e55661d9), ROM_BIOS(1) | ROM_SKIP(1))
ROM_END

ROM_START(ncdmcx)
	ROM_REGION32_BE(0x40000, "prom", 0)
	ROM_SYSTEM_BIOS(0, "v2.7.3", "v2.7.3")
	ROMX_LOAD("ncd88k_mcx_bm__v2.7.3_b0e.u3",  0x0000, 0x20000, CRC(70305680) SHA1(b10b250fe319e823cff28ba7b449b0a40755f5a2), ROM_BIOS(0) | ROM_SKIP(1))
	ROMX_LOAD("ncd88k_mcx_bm__v2.7.3_b0o.u14", 0x0001, 0x20000, CRC(fc066464) SHA1(fa894de56b77bd4bc619040a2cf3a0d260914727), ROM_BIOS(0) | ROM_SKIP(1))

	ROM_SYSTEM_BIOS(1, "v2.6.0", "v2.6.0")
	ROMX_LOAD("ncd88k_mcx_bm__v2.6.0_b0e.u3",  0x0000, 0x20000, CRC(99644196) SHA1(d5091fd4f096000de4970ae778112ff3c01ac340), ROM_BIOS(1) | ROM_SKIP(1))
	ROMX_LOAD("ncd88k_mcx_bm__v2.6.0_b0o.u14", 0x0001, 0x20000, CRC(db2ed336) SHA1(8be4e08bf097d2b85be84da62b2a24c6e55661d9), ROM_BIOS(1) | ROM_SKIP(1))
ROM_END

static INPUT_PORTS_START(ncd19c)
	// EXPERIMENT: force the Xncd19c server into pure-CPU/software rendering by
	// making the firmware board-param accel byte at 0x08000188 read 0 (see the
	// write tap in ncd88k_state::machine_start and
	// .agents/tasks/ncd19c-blitter-enable-investigation-report.md). The DEFAULT
	// is the normal hardware-accelerated behaviour, so nothing changes unless
	// the user flips this to "Force software rendering".
	PORT_START("HWACCEL")
	PORT_CONFNAME(0x01, 0x00, "2D rendering (experiment)")
	PORT_CONFSETTING(0x00, "2D acceleration (normal)")
	PORT_CONFSETTING(0x01, "Force software rendering (experiment)")

	PORT_START("J6")
	PORT_CONFNAME(0x03f0'0000, 0x0040'0000, "Code SIMM (J6)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J7")
	PORT_CONFNAME(0x03f0'0000, 0x0000'0000, "Code SIMM (J7)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J8")
	PORT_CONFNAME(0x03f0'0000, 0x0080'0000, "Data SIMM (J8)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J9")
	PORT_CONFNAME(0x03f0'0000, 0x0000'0000, "Data SIMM (J9)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J10")
	PORT_CONFNAME(0x03f0'0000, 0x0000'0000, "Data SIMM (J10)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")
INPUT_PORTS_END

static INPUT_PORTS_START(ncdmcx)
	PORT_START("J10")
	PORT_CONFNAME(0x03f0'0000, 0x0000'0000, "Code SIMM (J10)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0010'0000, "1MiB (256Kx32)")
	PORT_CONFSETTING(0x0020'0000, "2MiB (512Kx32)")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J11")
	PORT_CONFNAME(0x03c0'0000, 0x0000'0000, "Data SIMM (J11)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	PORT_START("J12")
	PORT_CONFNAME(0x03c0'0000, 0x0000'0000, "Data SIMM (J12)")
	PORT_CONFSETTING(0x0000'0000, "Empty")
	PORT_CONFSETTING(0x0040'0000, "4MiB (1Mx32)")
	PORT_CONFSETTING(0x0080'0000, "8MiB (2Mx32)")
	PORT_CONFSETTING(0x0100'0000, "16MiB (4Mx32)")
	PORT_CONFSETTING(0x0200'0000, "32MiB (8Mx32)")

	// 0 == constant 0
	// 1 == constant 1
	// H == follow bit 30
	// V == follow bit 31
	//
	// 1H0H == 1024x768 70Hz
	//
	// 1H00 == 1024x768 70Hz
	// 110H == 1024x768 70Hz
	// 1H01 == 1024x768 75Hz
	//
	// 1H1H == 1152x900 66Hz
	// 1HH1 == 1152x900 76Hz
	// 1H10 == 1152x900 66Hz
	// 1H11 == 1152x900 66Hz (same as 1H10)

	// vga
	// id2  id1  id0
	// n/c  n/c  n/c  none
	// n/c  gnd  n/c  <1024x768 mono
	// n/c  n/c  gnd  <1024x768 color
	// gnd  n/c  gnd  >=1024x768 color

	// id0->color, id2->hires

	PORT_START("MONITOR")
	PORT_CONFNAME(0xff, 0x62, "Monitor Type")
	PORT_CONFSETTING(0b0101'0101, "None (1111)")

	PORT_CONFSETTING(0b0110'0010, "1024x768 70Hz (1H0H)") // 12 modes
	PORT_CONFSETTING(0b0110'0000, "1024x768 70Hz (1H00)")
	PORT_CONFSETTING(0b0101'0010, "1024x768 70Hz (110H)") // 12 modes
	PORT_CONFSETTING(0b0110'0001, "1024x768 75Hz (1H01)")

	PORT_CONFSETTING(0b0110'0110, "1152x900 66Hz (1H1H)")
	PORT_CONFSETTING(0b0110'1001, "1152x900 76Hz (1HH1)")
	PORT_CONFSETTING(0b0110'0100, "1152x900 66Hz (1H10)")
	PORT_CONFSETTING(0b0110'0101, "1152x900 66Hz (1H11)")
INPUT_PORTS_END

} // anonymous namespace

COMP(1991, ncd19c, 0, 0, ncd19c, ncd19c, ncd88k_state, empty_init, "Network Computing Devices", "19c", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
COMP(1993, ncdmcx, 0, 0, ncdmcx, ncdmcx, ncdmcx_state, empty_init, "Network Computing Devices", "MCX", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
