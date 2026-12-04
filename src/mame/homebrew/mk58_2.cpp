// license:BSD-3-Clause
// copyright-holders:mk2s
/***************************************************************************

    MK58-2: LH5801 homebrew computer with a Z180 style MMU and a DMA engine

    The MK58-2 is the MK58-1 with the PAGE register replaced by the memory
    management unit of the Zilog Z180, and a memory to memory DMA engine
    that can address the whole 20 bit physical space.

    CPU view (ME0 only; ME1 is not used):

        0000-EFFF   translated by the MMU
        F000-F1FF   I/O window (NOT translated, always visible)
        F200-FFFF   translated by the MMU

    Physical (20 bit) space:

        00000-FFFFF 1MB RAM, except
        0F200-0FFFF 3.5K ROM (vectors at 0FF00-0FFF7 for VEJ/VMJ, 0FFF8-0FFFF
                    for MI, timer, NMI and reset)

    The ROM hides the RAM behind it. The CPU reset values of the MMU make
    the physical address equal to the CPU address, so the system comes up
    exactly like the MK58-1 (RAM 0000-EFFF, I/O, ROM F200-FFFF). Interrupt
    and reset vectors are fetched through the MMU like any other read. Once
    software maps the top of the CPU space onto RAM it must provide its own
    vectors there. Reset restores the MMU to its reset values.

    MMU (identical to the Z180, the registers sit at the Z180 internal
    register offsets in the I/O window):

        F038  CBR   common base register (8 bits)
        F039  BBR   bank base register (8 bits)
        F03A  CBAR  bits 7-4: CA (common area 1 base), bits 3-0: BA (bank
                    area base)

    The CPU space is 16 pages of 4K. For CPU page P (the top 4 bits of the
    CPU address):

        P >= CA            common area 1: physical = (P + CBR) * 4K
        BA <= P < CA       bank area:     physical = (P + BBR) * 4K
        P < BA             common area 0: physical = P * 4K

    The physical page number wraps at 20 bits. When CA <= BA, common area 1
    takes precedence. Reset values: CBR=00, BBR=00, CBAR=F0.

    DMA engine (physical to physical, byte transfers):

        F050  SARL  source address, bits 7-0
        F051  SARM  source address, bits 15-8
        F052  SARH  source address, bits 19-16 (bits 7-4 read 0)
        F053  DARL  destination address, bits 7-0
        F054  DARM  destination address, bits 15-8
        F055  DARH  destination address, bits 19-16 (bits 7-4 read 0)
        F056  BCL   byte count, bits 7-0
        F057  BCH   byte count, bits 15-8. A count of 0 is 65536 bytes, as on
                    the Z180
        F058  MODE  bits 1-0: source mode, bits 3-2: destination mode
                      0 = increment, 1 = decrement, 2 = fixed address
                    (3 is treated as fixed). A fixed source with an
                    incrementing destination fills memory with one byte.
        F059  CMD   write: bit 0 = 1 starts a transfer, bit 1 = 1 clears
                          DONE (a start also clears it)
                    read:  bit 0 = BUSY, bit 1 = DONE (last transfer
                          completed)

    Addresses wrap at 20 bits. Bytes are moved one at a time, in order, so
    overlapping transfers behave like a byte loop: use the decrement mode
    when the destination is above an overlapping source. Writes to the ROM
    area are ignored and reads of it return ROM. The registers hold the
    next addresses and the remaining count while a transfer runs and after
    it has completed: SAR and DAR are advanced and the count is 0.

    The transfer is a burst: when the CMD write that starts it completes the
    whole transfer has been done and DONE is set, and the CPU is charged
    DMA_CYCLES_PER_BYTE cycles for each byte moved. A software loop that
    polls BUSY will therefore see it clear at once. Writes to the DMA
    registers while the transfer is running cannot happen for the same
    reason. No interrupt is raised.

    The rest of the I/O window is as the MK58-1 (see mk58_1.cpp), except that
    the PAGE register at F040 does not exist:

        F000-F007   UART        NS16550, INT wired to MI
        F010-F013   FDC         WD2793
        F018        FDCCTL      floppy control latch
        F019        FDCSTAT     INTRQ and DRQ
        F020-F027   IDE CS0     command block registers
        F02E-F02F   IDE CS1     alternate status, drive address
        F030        IDEHI       high data byte latch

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

class mk58_2_state : public driver_device
{
public:
	mk58_2_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_ram(*this, "ram"),
		m_rom(*this, "maincpu"),
		m_uart(*this, "uart"),
		m_fdc(*this, "fdc"),
		m_floppy(*this, "fdc:%u", 0U),
		m_ide(*this, "ide")
	{
	}

	void mk58_2(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr XTAL FDC_CLOCK_DD = 1_MHz_XTAL;
	static constexpr XTAL FDC_CLOCK_HD = 2_MHz_XTAL;

	static constexpr offs_t PHYS_MASK = 0xfffff;
	static constexpr offs_t ROM_BASE = 0x0f200;  // physical address of the ROM
	static constexpr offs_t ROM_SIZE = 0x0e00;
	static constexpr int DMA_CYCLES_PER_BYTE = 4;

	// Physical bus
	uint8_t phys_r(offs_t addr);
	void phys_w(offs_t addr, uint8_t data);

	// CPU bus: translated through the MMU
	uint8_t mem_r(offs_t offset);
	void mem_w(offs_t offset, uint8_t data);

	// MMU
	void mmu_update();
	uint8_t cbr_r() { return m_cbr; }
	uint8_t bbr_r() { return m_bbr; }
	uint8_t cbar_r() { return m_cbar; }
	void cbr_w(uint8_t data) { m_cbr = data; mmu_update(); }
	void bbr_w(uint8_t data) { m_bbr = data; mmu_update(); }
	void cbar_w(uint8_t data) { m_cbar = data; mmu_update(); }

	// DMA
	uint8_t dma_r(offs_t offset);
	void dma_w(offs_t offset, uint8_t data);
	void dma_run();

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
	required_region_ptr<uint8_t> m_rom;
	required_device<ns16550_device> m_uart;
	required_device<wd2793_device> m_fdc;
	required_device_array<floppy_connector, 2> m_floppy;
	required_device<ata_interface_device> m_ide;

	// MMU
	uint8_t m_cbr;
	uint8_t m_bbr;
	uint8_t m_cbar;
	uint32_t m_xlat[16];   // physical base address of each 4K CPU page

	// DMA
	uint32_t m_dma_sar;
	uint32_t m_dma_dar;
	uint16_t m_dma_count;
	uint8_t m_dma_mode;
	bool m_dma_done;

	uint8_t m_fdcctl;
	bool m_fdc_intrq;
	bool m_fdc_drq;
	uint8_t m_idehi;
};


void mk58_2_state::machine_start()
{
	m_cbr = 0x00;
	m_bbr = 0x00;
	m_cbar = 0xf0;
	m_dma_sar = 0;
	m_dma_dar = 0;
	m_dma_count = 0;
	m_dma_mode = 0;
	m_dma_done = false;
	m_fdcctl = 0;
	m_fdc_intrq = false;
	m_fdc_drq = false;
	m_idehi = 0;
	mmu_update();

	save_item(NAME(m_cbr));
	save_item(NAME(m_bbr));
	save_item(NAME(m_cbar));
	save_item(NAME(m_xlat));
	save_item(NAME(m_dma_sar));
	save_item(NAME(m_dma_dar));
	save_item(NAME(m_dma_count));
	save_item(NAME(m_dma_mode));
	save_item(NAME(m_dma_done));
	save_item(NAME(m_fdcctl));
	save_item(NAME(m_fdc_intrq));
	save_item(NAME(m_fdc_drq));
	save_item(NAME(m_idehi));
}

void mk58_2_state::machine_reset()
{
	m_cbr = 0x00;
	m_bbr = 0x00;
	m_cbar = 0xf0;
	mmu_update();
	m_dma_done = false;
	fdcctl_w(0);
}


/***************************************************************************
    Physical bus
***************************************************************************/

uint8_t mk58_2_state::phys_r(offs_t addr)
{
	addr &= PHYS_MASK;
	if (addr >= ROM_BASE && addr < ROM_BASE + ROM_SIZE)
		return m_rom[addr - ROM_BASE + (ROM_BASE & 0xfff)];
	return m_ram->pointer()[addr];
}

void mk58_2_state::phys_w(offs_t addr, uint8_t data)
{
	addr &= PHYS_MASK;
	if (addr >= ROM_BASE && addr < ROM_BASE + ROM_SIZE)
		return;
	m_ram->pointer()[addr] = data;
}


/***************************************************************************
    MMU, same arithmetic as z180_device::z180_mmu()
***************************************************************************/

void mk58_2_state::mmu_update()
{
	const unsigned ba = m_cbar & 15;
	const unsigned ca = m_cbar >> 4;
	for (unsigned page = 0; page < 16; page++)
	{
		uint32_t base = page;
		if (page >= ba)
			base += (page >= ca) ? m_cbr : m_bbr;
		m_xlat[page] = (base << 12) & PHYS_MASK;
	}
}

uint8_t mk58_2_state::mem_r(offs_t offset)
{
	return phys_r(m_xlat[offset >> 12] | (offset & 0xfff));
}

void mk58_2_state::mem_w(offs_t offset, uint8_t data)
{
	phys_w(m_xlat[offset >> 12] | (offset & 0xfff), data);
}


/***************************************************************************
    DMA
***************************************************************************/

uint8_t mk58_2_state::dma_r(offs_t offset)
{
	switch (offset)
	{
	case 0: return m_dma_sar & 0xff;
	case 1: return (m_dma_sar >> 8) & 0xff;
	case 2: return (m_dma_sar >> 16) & 0x0f;
	case 3: return m_dma_dar & 0xff;
	case 4: return (m_dma_dar >> 8) & 0xff;
	case 5: return (m_dma_dar >> 16) & 0x0f;
	case 6: return m_dma_count & 0xff;
	case 7: return m_dma_count >> 8;
	case 8: return m_dma_mode & 0x0f;
	case 9: return m_dma_done ? 0x02 : 0x00;   // BUSY is never seen set
	}
	return 0;
}

void mk58_2_state::dma_w(offs_t offset, uint8_t data)
{
	switch (offset)
	{
	case 0: m_dma_sar = (m_dma_sar & 0xfff00) | data; break;
	case 1: m_dma_sar = (m_dma_sar & 0xf00ff) | (uint32_t(data) << 8); break;
	case 2: m_dma_sar = (m_dma_sar & 0x0ffff) | (uint32_t(data & 0x0f) << 16); break;
	case 3: m_dma_dar = (m_dma_dar & 0xfff00) | data; break;
	case 4: m_dma_dar = (m_dma_dar & 0xf00ff) | (uint32_t(data) << 8); break;
	case 5: m_dma_dar = (m_dma_dar & 0x0ffff) | (uint32_t(data & 0x0f) << 16); break;
	case 6: m_dma_count = (m_dma_count & 0xff00) | data; break;
	case 7: m_dma_count = (m_dma_count & 0x00ff) | (uint16_t(data) << 8); break;
	case 8: m_dma_mode = data & 0x0f; break;
	case 9:
		if (BIT(data, 1))
			m_dma_done = false;
		if (BIT(data, 0))
			dma_run();
		break;
	}
}

void mk58_2_state::dma_run()
{
	// Address step for a mode: +1, -1 or 0
	static const int step[4] = { 1, -1, 0, 0 };
	const int sstep = step[m_dma_mode & 3];
	const int dstep = step[(m_dma_mode >> 2) & 3];

	uint32_t count = m_dma_count ? m_dma_count : 0x10000;

	m_dma_done = false;
	for (uint32_t n = count; n != 0; n--)
	{
		phys_w(m_dma_dar, phys_r(m_dma_sar));
		m_dma_sar = (m_dma_sar + sstep) & PHYS_MASK;
		m_dma_dar = (m_dma_dar + dstep) & PHYS_MASK;
	}
	m_dma_count = 0;
	m_dma_done = true;

	m_maincpu->adjust_icount(-int(count * DMA_CYCLES_PER_BYTE));
}


/***************************************************************************
    Floppy, IDE (as the MK58-1)
***************************************************************************/

uint8_t mk58_2_state::fdcctl_r()
{
	return m_fdcctl;
}

void mk58_2_state::fdcctl_w(uint8_t data)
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

uint8_t mk58_2_state::fdcstat_r()
{
	return (m_fdc_intrq ? 0x01 : 0x00) | (m_fdc_drq ? 0x02 : 0x00);
}

uint8_t mk58_2_state::ide_cs0_r(offs_t offset)
{
	const uint16_t data = m_ide->cs0_r(offset);
	if (offset == 0 && !machine().side_effects_disabled())
		m_idehi = data >> 8;
	return data & 0xff;
}

void mk58_2_state::ide_cs0_w(offs_t offset, uint8_t data)
{
	if (offset == 0)
		m_ide->cs0_w(0, (uint16_t(m_idehi) << 8) | data);
	else
		m_ide->cs0_w(offset, data);
}

uint8_t mk58_2_state::ide_cs1_r(offs_t offset)
{
	return m_ide->cs1_r(offset + 6) & 0xff;
}

void mk58_2_state::ide_cs1_w(offs_t offset, uint8_t data)
{
	m_ide->cs1_w(offset + 6, data);
}

uint8_t mk58_2_state::idehi_r()
{
	return m_idehi;
}

void mk58_2_state::idehi_w(uint8_t data)
{
	m_idehi = data;
}

void mk58_2_state::floppy_formats(format_registration &fr)
{
	fr.add_mfm_containers();
	fr.add(FLOPPY_PC_FORMAT);
}

static void mk58_2_floppies(device_slot_interface &device)
{
	device.option_add("35dd", FLOPPY_35_DD);
	device.option_add("35hd", FLOPPY_35_HD);
}


void mk58_2_state::mem_map(address_map &map)
{
	// Everything goes through the MMU, then the I/O window is laid over it
	map(0x0000, 0xffff).rw(FUNC(mk58_2_state::mem_r), FUNC(mk58_2_state::mem_w));
	map(0xf000, 0xf1ff).unmaprw();
	map(0xf000, 0xf007).rw(m_uart, FUNC(ns16550_device::ins8250_r), FUNC(ns16550_device::ins8250_w));
	map(0xf010, 0xf013).rw(m_fdc, FUNC(wd2793_device::read), FUNC(wd2793_device::write));
	map(0xf018, 0xf018).rw(FUNC(mk58_2_state::fdcctl_r), FUNC(mk58_2_state::fdcctl_w));
	map(0xf019, 0xf019).r(FUNC(mk58_2_state::fdcstat_r));
	map(0xf020, 0xf027).rw(FUNC(mk58_2_state::ide_cs0_r), FUNC(mk58_2_state::ide_cs0_w));
	map(0xf02e, 0xf02f).rw(FUNC(mk58_2_state::ide_cs1_r), FUNC(mk58_2_state::ide_cs1_w));
	map(0xf030, 0xf030).rw(FUNC(mk58_2_state::idehi_r), FUNC(mk58_2_state::idehi_w));
	map(0xf038, 0xf038).rw(FUNC(mk58_2_state::cbr_r), FUNC(mk58_2_state::cbr_w));
	map(0xf039, 0xf039).rw(FUNC(mk58_2_state::bbr_r), FUNC(mk58_2_state::bbr_w));
	map(0xf03a, 0xf03a).rw(FUNC(mk58_2_state::cbar_r), FUNC(mk58_2_state::cbar_w));
	map(0xf050, 0xf059).rw(FUNC(mk58_2_state::dma_r), FUNC(mk58_2_state::dma_w));
}


static DEVICE_INPUT_DEFAULTS_START( serial )
	DEVICE_INPUT_DEFAULTS( "RS232_RXBAUD", 0xff, RS232_BAUD_38400 )
	DEVICE_INPUT_DEFAULTS( "RS232_TXBAUD", 0xff, RS232_BAUD_38400 )
	DEVICE_INPUT_DEFAULTS( "RS232_DATABITS", 0xff, RS232_DATABITS_8 )
	DEVICE_INPUT_DEFAULTS( "RS232_PARITY", 0xff, RS232_PARITY_NONE )
	DEVICE_INPUT_DEFAULTS( "RS232_STOPBITS", 0xff, RS232_STOPBITS_1 )
DEVICE_INPUT_DEFAULTS_END

void mk58_2_state::mk58_2(machine_config &config)
{
	LH5801(config, m_maincpu, 2.6_MHz_XTAL); // 1.3 MHz internal
	m_maincpu->set_addrmap(AS_PROGRAM, &mk58_2_state::mem_map);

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
	FLOPPY_CONNECTOR(config, m_floppy[0], mk58_2_floppies, "35hd", mk58_2_state::floppy_formats);
	FLOPPY_CONNECTOR(config, m_floppy[1], mk58_2_floppies, "35hd", mk58_2_state::floppy_formats);

	ATA_INTERFACE(config, m_ide).options(ata_devices, "hdd", nullptr, false);
}


ROM_START(mk58_2)
	// 4K region so that the ROM sits at the same offset (200) as its physical
	// address (0F200) within the 4K page
	ROM_REGION(0x1000, "maincpu", ROMREGION_ERASEFF)
	ROM_LOAD("mk58-2.bin", 0x0200, 0x0e00, NO_DUMP)
ROM_END

} // anonymous namespace


COMP(2025, mk58_2, 0, 0, mk58_2, 0, mk58_2_state, empty_init, "mk2s", "MK58-2", MACHINE_NO_SOUND_HW | MACHINE_SUPPORTS_SAVE)
