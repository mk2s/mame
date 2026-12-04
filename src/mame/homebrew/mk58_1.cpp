// license:BSD-3-Clause
// copyright-holders:mk2s
/***************************************************************************

    MK58-1: LH5801 homebrew computer

    Memory map (ME0 only; ME1 is not used):

        0000-7FFF   32K paged RAM window, page selected by PAGE register
        8000-EFFF   28K fixed (common) RAM
        F000-F1FF   I/O window
        F200-FFFF   3.5K ROM (vectors at FF00-FFF7 for VEJ/VMJ, FFF8-FFFF
                    for MI, timer, NMI and reset)

    Physical RAM is 1MB, organised as 32 pages of 32K. The upper half of the
    CPU address space always sees physical page 31, so the fixed RAM is
    simply physical F8000-FEFFF. Selecting page 31 in the paged window
    therefore aliases the CPU's 8000-FFFF region (including the common RAM),
    and a kernel would normally reserve page 31 for itself and hand out
    pages 0-30 to processes.

    I/O window (F000-F1FF):

        F000-F007   UART        NS16550, 1.8432MHz clock, INT wired straight
                                to MI (no glue device yet). MI is edge
                                triggered, so INT stays high while any
                                cause is pending and a handler must service
                                every cause before returning.
        F010-F013   FDC         WD2793: status/command, track, sector, data
        F018        FDCCTL      write: floppy control latch, read: last value
                                  bit 0   select drive 0
                                  bit 1   select drive 1
                                  bit 2   side (1 = side 1)
                                  bit 3   double density (1 = MFM)
                                  bit 4   motor on (both drives)
                                  bit 5   high density (FDC clock 2MHz
                                          instead of 1MHz: 500 vs 250 kbps)
                                  bit 7   FDC master reset (1 = held in reset)
                                Cleared at reset: no drive, FM, motor off.
        F019        FDCSTAT     read: bit 0 INTRQ, bit 1 DRQ (bits 2-7 read 0)
                                INTRQ is not routed to MI yet; that waits
                                for the interrupt glue device.
        F020-F027   IDE CS0     command block registers 0-7 (data, error/
                                features, count, LBA0-2, device, status/
                                command). F020 is the low data byte.
        F02E        IDE CS1     alternate status (read) / device control
                                (write), CS1 register 6
        F02F        IDE CS1     drive address, CS1 register 7
        F030        IDEHI       high data byte latch (GIDE style)
                                read F020: the drive returns a 16-bit word,
                                  the low byte is returned and the high
                                  byte is latched here
                                write F020: the word (IDEHI << 8) | data
                                  goes to the drive, so write F030 first
                                In 8-bit mode (SET FEATURES 01h) only the
                                low byte is transferred and IDEHI is not
                                needed. INTRQ is not routed yet.
        F040        PAGE        write: page number in bits 0-4
                                read: last value written (bits 5-7 read 0)

    Floppy timing: at 1.3MHz a polled DD read has about 41 CPU cycles per
    byte. A tight loop fits (see the MK58-1 test ROMs), but HD at 500 kbps
    leaves about 21 cycles and needs DMA or a faster CPU clock.

    Planned but not yet present: interrupt/timer glue, DMA.

***************************************************************************/

#include "emu.h"

#include "bus/ata/ataintf.h"
#include "bus/rs232/rs232.h"
#include "cpu/lh5801/lh5801.h"
#include "imagedev/floppy.h"
#include "machine/ins8250.h"
#include "machine/ram.h"
#include "machine/wd_fdc.h"

#include "formats/pc_dsk.h"


namespace {

class mk58_1_state : public driver_device
{
public:
	mk58_1_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_ram(*this, "ram"),
		m_uart(*this, "uart"),
		m_fdc(*this, "fdc"),
		m_floppy(*this, "fdc:%u", 0U),
		m_ide(*this, "ide"),
		m_pagebank(*this, "page"),
		m_commonbank(*this, "common")
	{
	}

	void mk58_1(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr unsigned PAGE_SIZE  = 0x8000;
	static constexpr unsigned PAGE_COUNT = 32;
	static constexpr unsigned PAGE_MASK  = PAGE_COUNT - 1;

	static constexpr XTAL FDC_CLOCK_DD = 1_MHz_XTAL;
	static constexpr XTAL FDC_CLOCK_HD = 2_MHz_XTAL;

	uint8_t page_r();
	void page_w(uint8_t data);
	uint8_t fdcctl_r();
	void fdcctl_w(uint8_t data);
	uint8_t fdcstat_r();
	uint8_t ide_cs0_r(offs_t offset);
	void ide_cs0_w(offs_t offset, uint8_t data);
	uint8_t ide_cs1_r(offs_t offset);
	void ide_cs1_w(offs_t offset, uint8_t data);
	uint8_t idehi_r();
	void idehi_w(uint8_t data);

	static void floppy_formats(format_registration &fr);

	void mem_map(address_map &map) ATTR_COLD;

	required_device<lh5801_cpu_device> m_maincpu;
	required_device<ram_device> m_ram;
	required_device<ns16550_device> m_uart;
	required_device<wd2793_device> m_fdc;
	required_device_array<floppy_connector, 2> m_floppy;
	required_device<ata_interface_device> m_ide;
	required_memory_bank m_pagebank;
	required_memory_bank m_commonbank;

	uint8_t m_page;
	uint8_t m_fdcctl;
	bool m_fdc_intrq;
	bool m_fdc_drq;
	uint8_t m_idehi;
};


void mk58_1_state::machine_start()
{
	uint8_t *const ram = m_ram->pointer();

	m_pagebank->configure_entries(0, PAGE_COUNT, ram, PAGE_SIZE);

	// The fixed upper half is physical page 31
	m_commonbank->set_base(ram + (PAGE_COUNT - 1) * PAGE_SIZE);

	m_page = 0;
	m_fdcctl = 0;
	m_fdc_intrq = false;
	m_fdc_drq = false;
	save_item(NAME(m_page));
	save_item(NAME(m_fdcctl));
	save_item(NAME(m_fdc_intrq));
	save_item(NAME(m_fdc_drq));
	m_idehi = 0;
	save_item(NAME(m_idehi));
}

void mk58_1_state::machine_reset()
{
	page_w(0);
	fdcctl_w(0);
}

uint8_t mk58_1_state::page_r()
{
	return m_page;
}

void mk58_1_state::page_w(uint8_t data)
{
	m_page = data & PAGE_MASK;
	m_pagebank->set_entry(m_page);
}


uint8_t mk58_1_state::fdcctl_r()
{
	return m_fdcctl;
}

void mk58_1_state::fdcctl_w(uint8_t data)
{
	m_fdcctl = data;

	floppy_image_device *floppy = nullptr;
	if (BIT(data, 0))
		floppy = m_floppy[0]->get_device();
	else if (BIT(data, 1))
		floppy = m_floppy[1]->get_device();

	m_fdc->set_floppy(floppy);

	// Motor line is common to both drives
	for (auto &con : m_floppy)
	{
		floppy_image_device *f = con->get_device();
		if (f)
		{
			f->mon_w(BIT(data, 4) ? 0 : 1);
			f->ss_w(BIT(data, 2));
		}
	}

	m_fdc->dden_w(BIT(data, 3) ? 0 : 1); // DDEN is active low
	m_fdc->set_unscaled_clock(BIT(data, 5) ? FDC_CLOCK_HD : FDC_CLOCK_DD);
	m_fdc->mr_w(BIT(data, 7) ? 0 : 1);   // MR is active low
}

uint8_t mk58_1_state::fdcstat_r()
{
	return (m_fdc_intrq ? 0x01 : 0x00) | (m_fdc_drq ? 0x02 : 0x00);
}

uint8_t mk58_1_state::ide_cs0_r(offs_t offset)
{
	const uint16_t data = m_ide->cs0_r(offset);
	if (offset == 0 && !machine().side_effects_disabled())
		m_idehi = data >> 8;
	return data & 0xff;
}

void mk58_1_state::ide_cs0_w(offs_t offset, uint8_t data)
{
	if (offset == 0)
		m_ide->cs0_w(0, (uint16_t(m_idehi) << 8) | data);
	else
		m_ide->cs0_w(offset, data);
}

uint8_t mk58_1_state::ide_cs1_r(offs_t offset)
{
	return m_ide->cs1_r(offset + 6) & 0xff;
}

void mk58_1_state::ide_cs1_w(offs_t offset, uint8_t data)
{
	m_ide->cs1_w(offset + 6, data);
}

uint8_t mk58_1_state::idehi_r()
{
	return m_idehi;
}

void mk58_1_state::idehi_w(uint8_t data)
{
	m_idehi = data;
}

void mk58_1_state::floppy_formats(format_registration &fr)
{
	fr.add_mfm_containers();
	fr.add(FLOPPY_PC_FORMAT);
}

static void mk58_1_floppies(device_slot_interface &device)
{
	device.option_add("35dd", FLOPPY_35_DD);
	device.option_add("35hd", FLOPPY_35_HD);
}


void mk58_1_state::mem_map(address_map &map)
{
	map(0x0000, 0x7fff).bankrw(m_pagebank);
	map(0x8000, 0xefff).bankrw(m_commonbank);
	map(0xf000, 0xf007).rw(m_uart, FUNC(ns16550_device::ins8250_r), FUNC(ns16550_device::ins8250_w));
	map(0xf010, 0xf013).rw(m_fdc, FUNC(wd2793_device::read), FUNC(wd2793_device::write));
	map(0xf018, 0xf018).rw(FUNC(mk58_1_state::fdcctl_r), FUNC(mk58_1_state::fdcctl_w));
	map(0xf019, 0xf019).r(FUNC(mk58_1_state::fdcstat_r));
	map(0xf020, 0xf027).rw(FUNC(mk58_1_state::ide_cs0_r), FUNC(mk58_1_state::ide_cs0_w));
	map(0xf02e, 0xf02f).rw(FUNC(mk58_1_state::ide_cs1_r), FUNC(mk58_1_state::ide_cs1_w));
	map(0xf030, 0xf030).rw(FUNC(mk58_1_state::idehi_r), FUNC(mk58_1_state::idehi_w));
	map(0xf040, 0xf040).rw(FUNC(mk58_1_state::page_r), FUNC(mk58_1_state::page_w));
	map(0xf200, 0xffff).rom().region("maincpu", 0);
}


static DEVICE_INPUT_DEFAULTS_START( serial )
	DEVICE_INPUT_DEFAULTS( "RS232_RXBAUD", 0xff, RS232_BAUD_38400 )
	DEVICE_INPUT_DEFAULTS( "RS232_TXBAUD", 0xff, RS232_BAUD_38400 )
	DEVICE_INPUT_DEFAULTS( "RS232_DATABITS", 0xff, RS232_DATABITS_8 )
	DEVICE_INPUT_DEFAULTS( "RS232_PARITY", 0xff, RS232_PARITY_NONE )
	DEVICE_INPUT_DEFAULTS( "RS232_STOPBITS", 0xff, RS232_STOPBITS_1 )
DEVICE_INPUT_DEFAULTS_END

void mk58_1_state::mk58_1(machine_config &config)
{
	LH5801(config, m_maincpu, 2.6_MHz_XTAL); // 1.3 MHz internal
	m_maincpu->set_addrmap(AS_PROGRAM, &mk58_1_state::mem_map);

	RAM(config, m_ram).set_default_size("1M");

	NS16550(config, m_uart, 1.8432_MHz_XTAL);
	m_uart->out_tx_callback().set("rs232", FUNC(rs232_port_device::write_txd));
	m_uart->out_dtr_callback().set("rs232", FUNC(rs232_port_device::write_dtr));
	m_uart->out_rts_callback().set("rs232", FUNC(rs232_port_device::write_rts));
	m_uart->out_int_callback().set_inputline(m_maincpu, LH5801_LINE_MI);

	rs232_port_device &rs232(RS232_PORT(config, "rs232", default_rs232_devices, "terminal"));
	rs232.rxd_handler().set(m_uart, FUNC(ins8250_uart_device::rx_w));
	rs232.dcd_handler().set(m_uart, FUNC(ins8250_uart_device::dcd_w));
	rs232.dsr_handler().set(m_uart, FUNC(ins8250_uart_device::dsr_w));
	rs232.ri_handler().set(m_uart, FUNC(ins8250_uart_device::ri_w));
	rs232.cts_handler().set(m_uart, FUNC(ins8250_uart_device::cts_w));
	rs232.set_option_device_input_defaults("terminal", DEVICE_INPUT_DEFAULTS_NAME(serial));
	rs232.set_option_device_input_defaults("null_modem", DEVICE_INPUT_DEFAULTS_NAME(serial));

	WD2793(config, m_fdc, FDC_CLOCK_DD);
	m_fdc->intrq_wr_callback().set([this] (int state) { m_fdc_intrq = state; });
	m_fdc->drq_wr_callback().set([this] (int state) { m_fdc_drq = state; });
	FLOPPY_CONNECTOR(config, m_floppy[0], mk58_1_floppies, "35hd", mk58_1_state::floppy_formats);
	FLOPPY_CONNECTOR(config, m_floppy[1], mk58_1_floppies, "35hd", mk58_1_state::floppy_formats);

	ATA_INTERFACE(config, m_ide).options(ata_devices, "hdd", nullptr, false);
}


ROM_START(mk58_1)
	ROM_REGION(0x0e00, "maincpu", 0)
	ROM_LOAD("mk58-1.bin", 0x0000, 0x0e00, NO_DUMP)
ROM_END

} // anonymous namespace


COMP(2025, mk58_1, 0, 0, mk58_1, 0, mk58_1_state, empty_init, "mk2s", "MK58-1", MACHINE_NO_SOUND_HW | MACHINE_SUPPORTS_SAVE)
