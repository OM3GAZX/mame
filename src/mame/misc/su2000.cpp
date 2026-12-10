// license:BSD-3-Clause
// copyright-holders:Philip Bennett
/***************************************************************************

    Virtuality SU2000 (Stand Up) and SD2000 (Sit Down) hardware

    preliminary driver by Phil Bennett

   Known SU2000 games:
        * Boxing
        * Dactyl Nightmare SP
        * Dactyl Nightmare 2 - Race For The Eggs!
        * PacManVR
        * Shoot For Loot
        * Sphere
        * Zone Hunter

    Known SD2000 games:
        * Buggy Ball
        * Ghost Train
        * Missile Command VR
        * X-Treme Strike

   SU2000 Hardware Info sources:
        An owner's breakdown of system: http://arianchen.de/su2000/status.html
        Technical Manual: http://arianchen.de/su2000/files/su2000tech.pdf

   SU2000 and SD2000 share the same base hardware:
        -Intel 486 DX-33 processor
        -8MB RAM
        -customised `Expality PIX 1000` card with 16MB Video RAM
         (has Dual Motorola MC88110 CPU, and each game comes with independent firmware for both CPUs)

    The Format C board also incorporates an Ensoniq Soundscape subsystem.  Its
    ODIE controller downloads the 68EC000 firmware from the host into shared
    RAM using DMA; the processor then drives an ES5506.  There is no separate
    sound firmware ROM to declare here.  The Format C IRQ wiring and sample
    memory mapping still need verification.


    TODO:
        * Get system booting
        * Add game software
        * Fix i386 core issues (e.g. protected mode)
        * Complete and validate MC88110 execution core
        * Validate IDE media/boot path with a DOS hard disk and game CD
        * Emulate ALi chipset BIOS shadow control
        * Complete PIX 1000 emulation and support additional processor cards
        * Emulate VID 1000 card
        * Emulate the Format C Soundscape interface and sound hardware
        * Complete tracker simulation and emulate tracker card
        * Complete format card simulation and emulate format card

***************************************************************************/


#include "emu.h"

#include "pcshare.h"

#include "cpu/i386/i386.h"
#include "cpu/m68000/m68000.h"
#include "cpu/m88000/m88110_device.h"
#include "machine/ds128x.h"
#include "machine/idectrl.h"
#include "machine/pckeybrd.h"
#include "machine/pit8253.h"
#include "sound/cdda.h"
#include "sound/es5506.h"
#include "speaker.h"
#include "video/pc_vga.h"

#include <algorithm>
#include <cstring>
#include <iterator>


namespace {

/*************************************
 *
 *  Defines
 *
 *************************************/

#define I486_CLOCK          33000000
#define MC68000_CLOCK       XTAL(10'000'000)
#define MC88110_CLOCK       XTAL(40'000'000)

// Enable the host PC keyboard for DOS maintenance.
static constexpr bool ENABLE_PC_KEYBOARD = true;


/*************************************
 *
 *  State
 *
 *************************************/

class su2000_state : public pcat_base_state
{
public:
	su2000_state(const machine_config &mconfig, device_type type, const char *tag)
		: pcat_base_state(mconfig, type, tag)
		, m_vga(*this, "vga")
		, m_pix_cpu_a(*this, "pix_cpu_a")
		, m_pix_cpu_b(*this, "pix_cpu_b")
		, m_sound_cpu(*this, "soundcpu")
		, m_otto(*this, "otto")
		, m_format_pit(*this, "format_pit")
		, m_bios_shadow(*this, "bios_shadow")
		, m_pix_dram(*this, "pix_dram")
		, m_pix_vram(*this, "pix_vram", PIX_VRAM_SIZE, ENDIANNESS_BIG)
		, m_sound_ram(*this, "sound_ram", SOUND_RAM_WORDS * sizeof(u16), ENDIANNESS_BIG)
		, m_sound_sample_ram(*this, "sound_sample_ram", SOUND_SAMPLE_RAM_WORDS * sizeof(u16), ENDIANNESS_BIG)
		, m_keyboard_keys(*this, "at_keyboard:pc_keyboard_%u", 0U)
		, m_game_controls(*this, "GAME_CONTROLS")
		, m_tracker_config(*this, "TRACKER")
		, m_format_config(*this, "FORMAT")
		, m_sound_config(*this, "SOUNDSCAPE")
		, m_format_buttons(*this, "FORMAT_BUTTONS")
		, m_tracker_x(*this, "TRACKER_X")
		, m_tracker_y(*this, "TRACKER_Y")
		, m_tracker_yaw(*this, "TRACKER_YAW")
		, m_tracker_pitch(*this, "TRACKER_PITCH")
	{ }

	void su2000(machine_config &config) ATTR_COLD;
	DECLARE_INPUT_CHANGED_MEMBER(keyboard_control_changed);
	int coin_input_r() { return BIT(m_game_controls->read(), 0); }
	int start_input_r() { return BIT(m_game_controls->read(), 1); }

private:
	static constexpr u32 PIX_VRAM_SIZE = 0x400000;
	static constexpr u32 SOUND_RAM_WORDS = 0x10000;
	static constexpr u32 SOUND_SAMPLE_RAM_WORDS = 0x200000;

	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void pcat_io(address_map &map) ATTR_COLD;
	void pcat_map(address_map &map) ATTR_COLD;
	void pix_cpu_map(address_map &map) ATTR_COLD;
	void sound_cpu_map(address_map &map) ATTR_COLD;
	void sound_cpu_space_map(address_map &map) ATTR_COLD;
	template <u32 Bank> void sound_sample_map(address_map &map) ATTR_COLD;

	u8 sound_host_r(offs_t offset);
	void sound_host_w(offs_t offset, u8 data);
	u16 *sound_device_word(u32 device, offs_t offset);
	u16 *sound_bus_word(offs_t offset);
	u16 sound_ram_r(offs_t offset);
	void sound_ram_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	u16 sound_bank_r(offs_t offset);
	void sound_bank_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	u16 sound_fpage_r(offs_t offset);
	void sound_fpage_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	template <u32 Bank> u16 sound_sample_r(offs_t offset);
	u16 sound_odie_r(offs_t offset, u16 mem_mask = ~0);
	void sound_odie_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	u8 sound_odie_byte_r(u32 reg);
	void sound_odie_byte_w(u32 reg, u8 data);
	u16 sound_vector_r(offs_t offset);
	u8 sound_dma_r(offs_t offset);
	void sound_dma_w(offs_t offset, u8 data);
	void sound_dma_eop_w(int state);
	void sound_otto_irq_w(int state);
	void sound_update_irqs();
	void sound_dma_start(u32 channel);
	void sound_dma_cancel(u32 channel);
	void sound_dma_finish(u32 channel);
	TIMER_CALLBACK_MEMBER(sound_timer_tick);

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	u32 pix_vram_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_vram_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_vram_sam_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_vram_sam_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_cpu_fifo_r(offs_t offset, u32 mem_mask = ~0U);
	u32 pix_cpu_regs_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_cpu_regs_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_window_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_window_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_io_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_io_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_fifo_io_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_fifo_io_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 pix_video_io_r(offs_t offset, u32 mem_mask = ~0U);
	void pix_video_io_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 tracker_io_r(offs_t offset, u32 mem_mask = ~0U);
	void tracker_io_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	void tracker_command_w(u8 data);
	void tracker_queue(const u8 *data, u32 length);
	void tracker_status();
	void tracker_pose(u32 station);
	u32 format_mem_r(offs_t offset, u32 mem_mask = ~0U);
	void format_mem_w(offs_t offset, u32 data, u32 mem_mask = ~0U);
	u32 format_io_r(offs_t offset, u32 mem_mask = ~0U);
	void format_io_w(offs_t offset, u32 data, u32 mem_mask = ~0U);

	bool pix_fifo_pop(u16 &word);
	void pix_fifo_push(u16 word);
	void pix_host_reg_w(u8 reg, u8 data);
	u8 pix_board_read_byte(u32 address) const;
	void pix_board_write_byte(u32 address, u8 data);
	bool pix_render(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	required_device<vga_device> m_vga;
	required_device<mc88110_device> m_pix_cpu_a;
	required_device<mc88110_device> m_pix_cpu_b;
	required_device<m68000_device> m_sound_cpu;
	required_device<es5506_device> m_otto;
	required_device<pit8254_device> m_format_pit;
	required_shared_ptr<u32> m_bios_shadow;
	required_shared_ptr<u32> m_pix_dram;
	memory_share_creator<u8> m_pix_vram;
	memory_share_creator<u16> m_sound_ram;
	memory_share_creator<u16> m_sound_sample_ram;
	optional_ioport_array<8> m_keyboard_keys;
	required_ioport m_game_controls;
	required_ioport m_tracker_config;
	required_ioport m_format_config;
	required_ioport m_sound_config;
	required_ioport m_format_buttons;
	required_ioport m_tracker_x;
	required_ioport m_tracker_y;
	required_ioport m_tracker_yaw;
	required_ioport m_tracker_pitch;
	emu_timer *m_sound_timer = nullptr;
	u8 m_sound_host_regs[16]{};
	u8 m_sound_odie[32]{};
	u8 m_sound_index = 0;
	u8 m_sound_pc_control[2]{};
	u8 m_sound_ob_control[2]{};
	u8 m_sound_pc_data[2]{};
	u8 m_sound_ob_data[2]{};
	bool m_sound_pc_full[2]{};
	bool m_sound_ob_full[2]{};
	bool m_sound_pc_command[2]{};
	bool m_sound_ob_command[2]{};
	u32 m_sound_dma_address[2]{};
	bool m_sound_dma_active[2]{};
	bool m_sound_dma_done[2]{};
	bool m_sound_dma_irq_ob[2]{};
	bool m_sound_dma_irq_pc[2]{};
	bool m_sound_dma_half[2]{};
	bool m_sound_dma_eop = false;
	bool m_sound_timer_pending = false;
	bool m_sound_otto_irq = false;
	u8 m_pix_sam[0x2000]{};
	u16 m_pix_fifo[4096]{};
	u32 m_pix_fifo_head = 0;
	u32 m_pix_fifo_tail = 0;
	u16 m_pix_last_fifo = 0;
	u16 m_pix_ctrl = 0;
	u16 m_pix_cpu_ctrl = 0;
	u8 m_pix_page_hi = 0;
	u8 m_pix_page_lo = 0;
	u8 m_pix_video_reg[16]{};
	u8 m_tracker_fifo[128]{};
	u32 m_tracker_fifo_head = 0;
	u32 m_tracker_fifo_tail = 0;
	char m_tracker_command[256]{};
	u16 m_tracker_command_length = 0;
	u8 m_tracker_station_mask = 3;
	bool m_tracker_command_overflow = false;
	u8 m_format_ram[0x800]{};
	u8 m_format_notice = 0;
};


/*************************************
 *
 *  Main CPU Memory Map
 *
 *************************************/

void su2000_state::pcat_map(address_map &map)
{
	map(0x00000000, 0x0009ffff).ram();
	map(0x000a0000, 0x000bffff).rw("vga", FUNC(vga_device::mem_r), FUNC(vga_device::mem_w));
	map(0x000c0000, 0x000c7fff).rom();
	map(0x000d0000, 0x000dffff).rw(FUNC(su2000_state::pix_window_r), FUNC(su2000_state::pix_window_w));
	map(0x000e0000, 0x000e07ff).rw(FUNC(su2000_state::format_mem_r), FUNC(su2000_state::format_mem_w));
	map(0x000f0000, 0x000fffff).ram().share("bios_shadow");
	map(0x00100000, 0x007fffff).ram();
	map(0xffff0000, 0xffffffff).rom().region("maincpu", 0x0f0000);
}

void su2000_state::pcat_io(address_map &map)
{
	pcat32_io_common(map);
	map(0x01f0, 0x01f7).rw("ide", FUNC(ide_controller_device::cs0_r), FUNC(ide_controller_device::cs0_w));
	map(0x0210, 0x0217).rw(FUNC(su2000_state::format_io_r), FUNC(su2000_state::format_io_w));
	map(0x0270, 0x0273).rw(FUNC(su2000_state::tracker_io_r), FUNC(su2000_state::tracker_io_w));
	map(0x0300, 0x0307).rw(FUNC(su2000_state::pix_io_r), FUNC(su2000_state::pix_io_w));
	map(0x0320, 0x0323).rw(FUNC(su2000_state::pix_fifo_io_r), FUNC(su2000_state::pix_fifo_io_w));
	map(0x0330, 0x0337).rw(FUNC(su2000_state::sound_host_r), FUNC(su2000_state::sound_host_w)).umask32(0xffffffff);
	map(0x0340, 0x034f).rw(FUNC(su2000_state::pix_video_io_r), FUNC(su2000_state::pix_video_io_w));
	map(0x03b0, 0x03df).m("vga", FUNC(vga_device::io_map));
	map(0x03f0, 0x03f7).rw("ide", FUNC(ide_controller_device::cs1_r), FUNC(ide_controller_device::cs1_w));
}

void su2000_state::pix_cpu_map(address_map &map)
{
	map(0x00000000, 0x00ffffff).mirror(0x10000000).ram().share(":pix_dram");
	map(0x20000004, 0x20000007).r(FUNC(su2000_state::pix_cpu_fifo_r));
	map(0x30000000, 0x30000007).rw(FUNC(su2000_state::pix_cpu_regs_r), FUNC(su2000_state::pix_cpu_regs_w));
	map(0x40000000, 0x403fffff).rw(FUNC(su2000_state::pix_vram_r), FUNC(su2000_state::pix_vram_w));
	map(0x48000000, 0x49ffffff).r(FUNC(su2000_state::pix_vram_sam_r));
	map(0x4f000000, 0x4fffffff).w(FUNC(su2000_state::pix_vram_sam_w));
}

void su2000_state::sound_cpu_map(address_map &map)
{
	map(0x000000, 0x3fffff).rw(FUNC(su2000_state::sound_ram_r), FUNC(su2000_state::sound_ram_w));
	map(0x400000, 0x7fffff).rw(FUNC(su2000_state::sound_bank_r), FUNC(su2000_state::sound_bank_w));
	map(0x800000, 0x80007f).mirror(0x1fff80).rw(m_otto, FUNC(es5506_device::read), FUNC(es5506_device::write)).umask16(0x00ff);
	map(0xa00000, 0xa0001f).mirror(0x1fffe0).rw(FUNC(su2000_state::sound_odie_r), FUNC(su2000_state::sound_odie_w));
	map(0xc00000, 0xffffff).rw(FUNC(su2000_state::sound_fpage_r), FUNC(su2000_state::sound_fpage_w));
}

void su2000_state::sound_cpu_space_map(address_map &map)
{
	map(0xfffff0, 0xffffff).r(FUNC(su2000_state::sound_vector_r));
}

template <u32 Bank>
void su2000_state::sound_sample_map(address_map &map)
{
	map(0x000000, 0x1fffff).r(FUNC(su2000_state::sound_sample_r<Bank>));
}

void su2000_state::machine_start()
{
	m_sound_timer = timer_alloc(FUNC(su2000_state::sound_timer_tick), this);
	save_item(NAME(m_sound_host_regs));
	save_item(NAME(m_sound_odie));
	save_item(NAME(m_sound_index));
	save_item(NAME(m_sound_pc_control));
	save_item(NAME(m_sound_ob_control));
	save_item(NAME(m_sound_pc_data));
	save_item(NAME(m_sound_ob_data));
	save_item(NAME(m_sound_pc_full));
	save_item(NAME(m_sound_ob_full));
	save_item(NAME(m_sound_pc_command));
	save_item(NAME(m_sound_ob_command));
	save_item(NAME(m_sound_dma_address));
	save_item(NAME(m_sound_dma_active));
	save_item(NAME(m_sound_dma_done));
	save_item(NAME(m_sound_dma_irq_ob));
	save_item(NAME(m_sound_dma_irq_pc));
	save_item(NAME(m_sound_dma_half));
	save_item(NAME(m_sound_dma_eop));
	save_item(NAME(m_sound_timer_pending));
	save_item(NAME(m_sound_otto_irq));
	save_item(NAME(m_pix_sam));
	save_item(NAME(m_pix_fifo));
	save_item(NAME(m_pix_fifo_head));
	save_item(NAME(m_pix_fifo_tail));
	save_item(NAME(m_pix_last_fifo));
	save_item(NAME(m_pix_ctrl));
	save_item(NAME(m_pix_cpu_ctrl));
	save_item(NAME(m_pix_page_hi));
	save_item(NAME(m_pix_page_lo));
	save_item(NAME(m_pix_video_reg));
	save_item(NAME(m_tracker_fifo));
	save_item(NAME(m_tracker_fifo_head));
	save_item(NAME(m_tracker_fifo_tail));
	save_item(NAME(m_tracker_command));
	save_item(NAME(m_tracker_command_length));
	save_item(NAME(m_tracker_station_mask));
	save_item(NAME(m_tracker_command_overflow));
	save_item(NAME(m_format_ram));
	save_item(NAME(m_format_notice));
}

void su2000_state::machine_reset()
{
	for (u32 i = 0; i != 2; ++i)
		if (m_sound_dma_active[i])
			sound_dma_cancel(i);
	std::fill(std::begin(m_sound_host_regs), std::end(m_sound_host_regs), 0);
	std::fill(std::begin(m_sound_odie), std::end(m_sound_odie), 0);
	std::fill(std::begin(m_sound_pc_control), std::end(m_sound_pc_control), 0);
	std::fill(std::begin(m_sound_ob_control), std::end(m_sound_ob_control), 0);
	std::fill(std::begin(m_sound_pc_full), std::end(m_sound_pc_full), false);
	std::fill(std::begin(m_sound_ob_full), std::end(m_sound_ob_full), false);
	std::fill(std::begin(m_sound_dma_active), std::end(m_sound_dma_active), false);
	std::fill(std::begin(m_sound_dma_done), std::end(m_sound_dma_done), false);
	std::fill(std::begin(m_sound_dma_irq_ob), std::end(m_sound_dma_irq_ob), false);
	std::fill(std::begin(m_sound_dma_irq_pc), std::end(m_sound_dma_irq_pc), false);
	std::fill(std::begin(m_sound_dma_half), std::end(m_sound_dma_half), false);
	std::fill(std::begin(m_sound_dma_address), std::end(m_sound_dma_address), 0);
	m_sound_index = 0;
	m_sound_odie[8] = m_sound_odie[14] = 1;
	m_sound_dma_eop = false;
	m_sound_timer_pending = false;
	m_sound_otto_irq = false;
	m_sound_timer->adjust(attotime::never);
	m_sound_cpu->set_input_line(INPUT_LINE_RESET, ASSERT_LINE);
	sound_update_irqs();
	m_pix_fifo_head = 0;
	m_pix_fifo_tail = 0;
	m_pix_last_fifo = 0;
	m_pix_ctrl = 0;
	m_pix_cpu_ctrl = 0;
	m_pix_page_hi = 0;
	m_pix_page_lo = 0;
	m_tracker_fifo_head = 0;
	m_tracker_fifo_tail = 0;
	m_tracker_command_length = 0;
	m_tracker_station_mask = 3;
	m_tracker_command_overflow = false;
	std::fill_n(m_tracker_command, sizeof(m_tracker_command), 0);
	std::fill_n(m_format_ram, sizeof(m_format_ram), u8(0));
	m_format_notice = 0;
#if 1
	// HLE: approximate BIOS shadow control and unverified Format C firmware values.
	std::memcpy(&m_bios_shadow[0], memregion("maincpu")->base() + 0x0f0000, 0x10000);
	m_format_ram[0] = 0x13;
	m_format_ram[6] = 0x82;
#endif
	std::fill_n(m_pix_sam, sizeof(m_pix_sam), u8(0));
	std::fill_n(m_pix_video_reg, sizeof(m_pix_video_reg), u8(0));
	m_pix_cpu_a->soft_reset();
	m_pix_cpu_b->soft_reset();
	m_pix_cpu_a->suspend(SUSPEND_REASON_DISABLE, true);
	m_pix_cpu_b->suspend(SUSPEND_REASON_DISABLE, true);
}

// The 128 KiB DRAM and 4 MiB SIMM are provisionally assigned to memory
// devices 0 and 1; the Format C wiring has not been verified.  Only IRQ 7
// and 8-bit host DMA in normal mode are connected; PCM and A/D transfers
// and other IRQs are not implemented.
u16 *su2000_state::sound_device_word(u32 device, offs_t offset)
{
	switch (device)
	{
	case 0: return &m_sound_ram[offset & 0xffff];
	case 1: return &m_sound_sample_ram[offset & 0x1fffff];
	default: return nullptr;
	}
}

u16 *su2000_state::sound_bus_word(offs_t offset)
{
	// ODIE selects devices in units of 8M to 64K words.
	const u32 shift = 23 - ((m_sound_host_regs[7] >> 4) & 7);
	return sound_device_word(offset >> shift, offset & ((1U << shift) - 1));
}

u16 su2000_state::sound_ram_r(offs_t offset)
{
	return m_sound_ram[offset & 0xffff];
}

void su2000_state::sound_ram_w(offs_t offset, u16 data, u16 mem_mask)
{
	COMBINE_DATA(&m_sound_ram[offset & 0xffff]);
}

u16 su2000_state::sound_bank_r(offs_t offset)
{
	const u16 *const word = sound_bus_word((u32(m_sound_odie[0x1b] & 3) << 21) | offset);
	return word ? *word : 0xffff;
}

void su2000_state::sound_bank_w(offs_t offset, u16 data, u16 mem_mask)
{
	u16 *const word = sound_bus_word((u32(m_sound_odie[0x1b] & 3) << 21) | offset);
	if (word)
		COMBINE_DATA(word);
}

u16 su2000_state::sound_fpage_r(offs_t offset)
{
	const u16 *const word = sound_device_word((m_sound_odie[0x1b] >> 2) & 3, offset);
	return word ? *word : 0xffff;
}

void su2000_state::sound_fpage_w(offs_t offset, u16 data, u16 mem_mask)
{
	u16 *const word = sound_device_word((m_sound_odie[0x1b] >> 2) & 3, offset);
	if (word)
		COMBINE_DATA(word);
}

template <u32 Bank>
u16 su2000_state::sound_sample_r(offs_t offset)
{
	const u16 *const word = sound_bus_word((u32(Bank) << 21) | offset);
	return word ? *word : 0xffff;
}

void su2000_state::sound_update_irqs()
{
	bool ob_irq[2]{};
	bool pc_irq[2]{};
	for (u32 i = 0; i != 2; ++i)
	{
		ob_irq[i] = (BIT(m_sound_ob_control[i], 7) && m_sound_pc_full[i])
				|| (BIT(m_sound_ob_control[i], 6) && !m_sound_ob_full[i]);
		pc_irq[i] = (BIT(m_sound_pc_control[i], 7) && m_sound_ob_full[i])
				|| (((m_sound_pc_control[i] & 0x60) == 0x20) && !m_sound_pc_full[i]);
	}
	m_sound_cpu->set_input_line(4, (ob_irq[0] || ob_irq[1]) ? ASSERT_LINE : CLEAR_LINE);
	m_sound_cpu->set_input_line(5, (m_sound_otto_irq && BIT(m_sound_odie[6], 3)) ? ASSERT_LINE : CLEAR_LINE);
	m_sound_cpu->set_input_line(3, (m_sound_timer_pending && BIT(m_sound_odie[6], 4)) ? ASSERT_LINE : CLEAR_LINE);
	m_sound_cpu->set_input_line(2, (m_sound_dma_irq_ob[0] || m_sound_dma_irq_ob[1]) ? ASSERT_LINE : CLEAR_LINE);
	const u8 irq_config = m_sound_host_regs[4];
	const bool midi_irq7 = ((irq_config & 3) == 1) && pc_irq[0];
	const bool host_irq7 = (((irq_config >> 2) & 3) == 1)
			&& (pc_irq[1] || m_sound_dma_irq_pc[0] || m_sound_dma_irq_pc[1]);
	const bool host_irq = BIT(m_sound_host_regs[1], 7) && (midi_irq7 || host_irq7);
	m_pic8259_1->ir7_w(host_irq && (m_sound_config->read() & 1));
}

u16 su2000_state::sound_vector_r(offs_t offset)
{
	switch (offset)
	{
	case 2: return 0x42;
	case 3: return 0x43;
	case 4:
		return ((BIT(m_sound_ob_control[1], 7) && m_sound_pc_full[1])
				|| (BIT(m_sound_ob_control[1], 6) && !m_sound_ob_full[1])) ? 0x45 : 0x44;
	case 5: return 0x46;
	case 6: return 0x47;
	default: return 0x40;
	}
}

TIMER_CALLBACK_MEMBER(su2000_state::sound_timer_tick)
{
	m_sound_timer_pending = true;
	sound_update_irqs();
}

void su2000_state::sound_otto_irq_w(int state)
{
	m_sound_otto_irq = bool(state);
	sound_update_irqs();
}

u8 su2000_state::sound_host_r(offs_t offset)
{
	if (!(m_sound_config->read() & 1))
		return 0xff;
	offset &= 7;
	if (offset < 4)
	{
		const u32 i = offset >> 1;
		const bool mpu = BIT(m_sound_ob_control[i], 4);
		const bool data_reg = bool(offset & 1) != mpu;
		if (!data_reg)
		{
			if (mpu)
				return 0x3f | (m_sound_pc_full[i] ? 0x40 : 0) | (m_sound_ob_full[i] ? 0 : 0x80);
			const bool irq = (BIT(m_sound_pc_control[i], 7) && m_sound_ob_full[i])
					|| (((m_sound_pc_control[i] & 0x60) == 0x20) && !m_sound_pc_full[i]);
			return (m_sound_ob_full[i] ? 1 : 0) | (m_sound_pc_full[i] ? 0 : 2)
					| (m_sound_ob_command[i] ? 4 : 0) | (irq ? 0x80 : 0);
		}
		const u8 data = m_sound_ob_data[i];
		if (!machine().side_effects_disabled())
		{
			m_sound_ob_full[i] = false;
			sound_update_irqs();
		}
		return data;
	}
	if (offset == 4)
		return m_sound_index;
	if (offset != 5)
		return 0xff;
	if (m_sound_index == 0)
	{
		u8 status = 0;
		for (u32 i = 0; i != 2; ++i)
			if ((BIT(m_sound_pc_control[i], 7) && m_sound_ob_full[i])
					|| (((m_sound_pc_control[i] & 0x60) == 0x20) && !m_sound_pc_full[i]))
				status |= 1U << i;
		for (u32 i = 0; i != 2; ++i)
			if (m_sound_dma_irq_pc[i])
				status |= 0x10U << i;
		return status | (status ? 0x80 : 0);
	}
	if (m_sound_index == 2 || m_sound_index == 3)
	{
		const u32 i = m_sound_index - 2;
		return (m_sound_host_regs[m_sound_index] & 0xf0) | (m_sound_dma_done[i] ? 1 : 0)
				| ((m_sound_host_regs[9] & 0xc0) == 0x80 ? 4 : 0) | (m_sound_dma_active[i] ? 8 : 0);
	}
	return m_sound_host_regs[m_sound_index];
}

void su2000_state::sound_host_w(offs_t offset, u8 data)
{
	if (!(m_sound_config->read() & 1))
		return;
	offset &= 7;
	if (offset < 4)
	{
		const u32 i = offset >> 1;
		const bool mpu = BIT(m_sound_ob_control[i], 4);
		const bool data_reg = bool(offset & 1) != mpu;
		if (data_reg || mpu)
		{
			if (m_sound_pc_full[i])
				logerror("Soundscape: host interface %u receive overrun\n", i);
			m_sound_pc_data[i] = data;
			m_sound_pc_full[i] = true;
			m_sound_pc_command[i] = mpu ? !data_reg : !BIT(m_sound_pc_control[i], 2);
		}
		else
		{
			m_sound_pc_control[i] = data;
			if ((data & 3) == 3)
			{
				m_sound_pc_full[i] = false;
				m_sound_ob_full[i] = false;
			}
		}
		sound_update_irqs();
		return;
	}
	if (offset == 4)
	{
		m_sound_index = data & 15;
		return;
	}
	if (offset != 5)
		return;
	const u8 previous = m_sound_host_regs[m_sound_index];
	m_sound_host_regs[m_sound_index] = data;
	if (m_sound_index == 1)
	{
		for (u32 i = 0; i != 2; ++i)
			if (!BIT(data, 4 + i))
				m_sound_dma_irq_pc[i] = false;
	}
	else if (m_sound_index == 2 || m_sound_index == 3)
	{
		if (BIT(previous, 0) && !BIT(data, 0))
			sound_dma_start(m_sound_index - 2);
	}
	else if (m_sound_index == 9)
	{
		if ((previous & 0xc0) != (data & 0xc0))
			logerror("Soundscape: master control %02x -> %02x\n", previous, data);
		switch (data & 0xc0)
		{
		case 0x00:
			m_sound_cpu->set_input_line(INPUT_LINE_RESET, ASSERT_LINE);
			m_sound_cpu->set_input_line(INPUT_LINE_HALT, CLEAR_LINE);
			for (u32 i = 0; i != 2; ++i)
				if (m_sound_dma_active[i])
					sound_dma_cancel(i);
			std::fill(std::begin(m_sound_odie), std::end(m_sound_odie), 0);
			m_sound_odie[8] = m_sound_odie[14] = 1;
			std::fill(std::begin(m_sound_dma_address), std::end(m_sound_dma_address), 0);
			std::fill(std::begin(m_sound_dma_done), std::end(m_sound_dma_done), false);
			std::fill(std::begin(m_sound_dma_irq_ob), std::end(m_sound_dma_irq_ob), false);
			std::fill(std::begin(m_sound_dma_irq_pc), std::end(m_sound_dma_irq_pc), false);
			std::fill(std::begin(m_sound_pc_full), std::end(m_sound_pc_full), false);
			std::fill(std::begin(m_sound_ob_full), std::end(m_sound_ob_full), false);
			std::fill(std::begin(m_sound_pc_control), std::end(m_sound_pc_control), 0);
			std::fill(std::begin(m_sound_ob_control), std::end(m_sound_ob_control), 0);
			m_sound_timer_pending = false;
			m_sound_timer->adjust(attotime::never);
			break;
		case 0x80:
			m_sound_cpu->set_input_line(INPUT_LINE_HALT, ASSERT_LINE);
			break;
		default:
			m_sound_cpu->set_input_line(INPUT_LINE_RESET, CLEAR_LINE);
			m_sound_cpu->set_input_line(INPUT_LINE_HALT, CLEAR_LINE);
			break;
		}
	}
	else if (m_sound_index == 4 && (((data & 3) != 1) || (((data >> 2) & 3) != 1)))
		logerror("Soundscape: only PC IRQ 7 is connected (IRQ configuration %02x)\n", data);
	sound_update_irqs();
}

u8 su2000_state::sound_odie_byte_r(u32 reg)
{
	if (reg < 4)
	{
		const u32 i = reg >> 1;
		if (reg & 1)
		{
			const u8 data = m_sound_pc_data[i];
			if (!machine().side_effects_disabled())
			{
				m_sound_pc_full[i] = false;
				sound_update_irqs();
			}
			return data;
		}
		return (m_sound_pc_full[i] ? 1 : 0) | (m_sound_ob_full[i] ? 0 : 2)
				| (m_sound_pc_command[i] ? 4 : 0) | (m_sound_ob_control[i] & 0xd8) | 0x20;
	}
	if (reg == 7)
		return (m_sound_otto_irq ? 2 : 0) | (m_sound_timer_pending ? 0x10 : 0)
				| (m_sound_dma_irq_ob[0] ? 0x20 : 0) | (m_sound_dma_irq_ob[1] ? 0x40 : 0);
	if (reg == 9 || reg == 15)
	{
		const u32 i = reg == 9 ? 0 : 1;
		return (m_sound_dma_done[i] ? 1 : 0) | (BIT(m_sound_host_regs[2 + i], 7) ? 8 : 0)
				| (m_sound_dma_active[i] ? 0x10 : 0);
	}
	if (reg == 0x1c)
		return m_sound_host_regs[7] & 0x7f;
	return m_sound_odie[reg];
}

void su2000_state::sound_odie_byte_w(u32 reg, u8 data)
{
	if (reg < 4)
	{
		const u32 i = reg >> 1;
		if (reg & 1)
		{
			if (m_sound_ob_full[i])
				logerror("Soundscape: host interface %u transmit overrun\n", i);
			m_sound_ob_data[i] = data;
			m_sound_ob_full[i] = true;
			m_sound_ob_command[i] = BIT(m_sound_ob_control[i], 3);
			if (i == 1 && data == 0xfe)
				logerror("Soundscape: processor wrote FE to the host interface\n");
		}
		else
		{
			m_sound_ob_control[i] = data & 0xd8;
			if ((data & 0x18) == 0x18)
			{
				m_sound_pc_full[i] = false;
				m_sound_ob_full[i] = false;
			}
		}
	}
	else if (reg == 6)
	{
		if (!BIT(data, 4))
			m_sound_timer_pending = false;
		if (!BIT(data, 5))
			m_sound_dma_irq_ob[0] = false;
		if (!BIT(data, 6))
			m_sound_dma_irq_ob[1] = false;
		m_sound_odie[reg] = data & 0xf8;
	}
	else if (reg == 9 || reg == 15)
		sound_dma_start(reg == 9 ? 0 : 1);
	else
	{
		m_sound_odie[reg] = data;
		if (reg == 0x1b)
		{
			const attotime period = attotime::from_msec(1 << ((data >> 4) & 3));
			if (!m_sound_timer->enabled() || m_sound_timer->period() != period)
			{
				m_sound_timer->adjust(period, 0, period);
			}
		}
	}
	sound_update_irqs();
}

u16 su2000_state::sound_odie_r(offs_t offset, u16 mem_mask)
{
	const u32 reg = offset * 2;
	if (reg == 0x0a || reg == 0x10)
		return (m_sound_dma_address[reg == 0x0a ? 0 : 1] >> 16) & 0x7f;
	if (reg == 0x0c || reg == 0x12)
		return m_sound_dma_address[reg == 0x0c ? 0 : 1] & 0xffff;
	u16 result = 0;
	if (ACCESSING_BITS_8_15)
		result |= u16(sound_odie_byte_r(reg)) << 8;
	if (ACCESSING_BITS_0_7)
		result |= sound_odie_byte_r(reg + 1);
	return result;
}

void su2000_state::sound_odie_w(offs_t offset, u16 data, u16 mem_mask)
{
	const u32 reg = offset * 2;
	if (reg == 0x0a || reg == 0x10 || reg == 0x0c || reg == 0x12)
	{
		const u32 i = reg < 0x10 ? 0 : 1;
		if (reg == 0x0a || reg == 0x10)
			m_sound_dma_address[i] = (m_sound_dma_address[i] & 0xffff) | ((u32(data) & 0x7f) << 16);
		else
			m_sound_dma_address[i] = (m_sound_dma_address[i] & 0x7f0000) | data;
		return;
	}
	if (ACCESSING_BITS_8_15)
		sound_odie_byte_w(reg, data >> 8);
	if (ACCESSING_BITS_0_7)
		sound_odie_byte_w(reg + 1, data);
}

void su2000_state::sound_dma_start(u32 channel)
{
	const u8 host = m_sound_host_regs[2 + channel];
	const u8 control = m_sound_odie[channel ? 14 : 8];
	const u32 pc_channel = (host >> 4) & 7;
	if (!(host & 0x80) || (pc_channel != 0 && pc_channel != 1 && pc_channel != 3)
			|| (control & 0x83) != 1)
	{
		logerror("Soundscape: unsupported DMA %c setup, host=%02x control=%02x\n", 'A' + channel, host, control);
		return;
	}
	if (m_sound_dma_active[1 - channel])
	{
		logerror("Soundscape: simultaneous DMA channels are not implemented\n");
		return;
	}
	m_sound_dma_active[channel] = true;
	m_sound_dma_done[channel] = false;
	m_sound_dma_half[channel] = false;
	if (!sound_bus_word(m_sound_dma_address[channel] & 0x7fffff))
		logerror("Soundscape: DMA %c starts in unpopulated sound memory at word %06x\n", 'A' + channel, m_sound_dma_address[channel]);
	switch (pc_channel)
	{
	case 0: m_dma8237_1->dreq0_w(1); break;
	case 1: m_dma8237_1->dreq1_w(1); break;
	case 3: m_dma8237_1->dreq3_w(1); break;
	}
	logerror("Soundscape: DMA %c started on PC channel %u at word %06x\n", 'A' + channel, pc_channel, m_sound_dma_address[channel]);
}

void su2000_state::sound_dma_cancel(u32 channel)
{
	const u32 pc_channel = (m_sound_host_regs[2 + channel] >> 4) & 7;
	switch (pc_channel)
	{
	case 0: m_dma8237_1->dreq0_w(0); break;
	case 1: m_dma8237_1->dreq1_w(0); break;
	case 3: m_dma8237_1->dreq3_w(0); break;
	}
	m_sound_dma_active[channel] = false;
}

void su2000_state::sound_dma_finish(u32 channel)
{
	sound_dma_cancel(channel);
	m_sound_dma_done[channel] = true;
	m_sound_dma_irq_ob[channel] = BIT(m_sound_odie[6], 5 + channel);
	m_sound_dma_irq_pc[channel] = BIT(m_sound_host_regs[1], 4 + channel);
	logerror("Soundscape: DMA %c complete at word %06x\n", 'A' + channel, m_sound_dma_address[channel]);
	sound_update_irqs();
}

void su2000_state::sound_dma_eop_w(int state)
{
	m_sound_dma_eop = bool(state);
}

void su2000_state::sound_dma_w(offs_t offset, u8 data)
{
	for (u32 i = 0; i != 2; ++i)
	{
		if (!m_sound_dma_active[i] || ((m_sound_host_regs[2 + i] >> 4) & 7) != m_dma_channel)
			continue;
		const u8 control = m_sound_odie[i ? 14 : 8];
		const u32 format = (control >> 4) & 3;
		if (BIT(control, 2) || (format != 0 && format != 2))
		{
			logerror("Soundscape: unsupported DMA input format %02x\n", control);
			sound_dma_cancel(i);
			return;
		}
		u16 unused = 0xffff;
		u16 *const target = sound_bus_word(m_sound_dma_address[i] & 0x7fffff);
		u16 &word = target ? *target : unused;
		if (format == 2)
		{
			word = u16(data ^ (BIT(control, 6) ? 0x80 : 0)) << 8;
			++m_sound_dma_address[i];
		}
		else if (!m_sound_dma_half[i])
		{
			word = (word & 0xff00) | data;
			m_sound_dma_half[i] = true;
		}
		else
		{
			word = (word & 0x00ff) | (u16(data) << 8);
			if (BIT(control, 6))
				word ^= 0x8000;
			m_sound_dma_half[i] = false;
			++m_sound_dma_address[i];
		}
		if (m_sound_dma_eop)
			sound_dma_finish(i);
		return;
	}
	if (m_sound_config->read() & 1)
		logerror("Soundscape: unexpected PC DMA write on channel %d\n", m_dma_channel);
}

u8 su2000_state::sound_dma_r(offs_t offset)
{
	for (u32 i = 0; i != 2; ++i)
	{
		if (m_sound_dma_active[i] && ((m_sound_host_regs[2 + i] >> 4) & 7) == m_dma_channel)
		{
			logerror("Soundscape: DMA output to PC is not implemented\n");
			sound_dma_cancel(i);
			return 0xff;
		}
	}
	return 0;
}


// Format-card simulation based on the guest's shared-memory and timer accesses.
// The firmware version, counter rate, timer wiring and controller mapping are approximate.
u32 su2000_state::format_mem_r(offs_t offset, u32 mem_mask)
{
	if (!(m_format_config->read() & 1))
		return ~0U;

	const u32 counter = u32(machine().time().as_ticks(1000));
	u32 result = ~0U;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (8 * lane);
		if (!(mem_mask & mask))
			continue;

		const offs_t address = offset * 4 + lane;
		u8 value = m_format_ram[address];
		if ((address >= 2) && (address <= 5))
			value = u8(counter >> (8 * (address - 2)));
		else if (address == 0x0a)
			value = u8(m_tracker_x->read() * 255 / 65535);
		else if (address == 0x0b)
			value = u8(m_tracker_y->read() * 255 / 65535);
		else if ((address == 0x0c) || (address == 0x0d))
			value = 0x7f;
		else if (address == 0x13)
			value = m_format_buttons->read() | ((m_tracker_y->read() < 0x6000) ? 0x20 : 0);

		result = (result & ~mask) | (u32(value) << (8 * lane));
	}
	return result;
}

void su2000_state::format_mem_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (!(m_format_config->read() & 1))
		return;

	bool command_written = false;
	for (u32 lane = 0; lane < 4; lane++)
	{
		if (!(mem_mask & (0xffU << (8 * lane))))
			continue;
		const offs_t address = offset * 4 + lane;
		m_format_ram[address] = u8(data >> (8 * lane));
		command_written |= (address == 0x400);
	}

	if (command_written && m_format_ram[0x400])
	{
		const u8 command = m_format_ram[0x400];
		if ((command >= 1) && (command <= 4))
		{
			const u8 notice = 1U << (command - 1);
			if (!(m_format_notice & notice))
			{
				logerror("SU2000 format: acknowledging command %02x; associated hardware effects are not emulated\n", command);
				m_format_notice |= notice;
			}
			m_format_ram[0x400] = 0;
		}
		else
		{
			logerror("SU2000 format: unsupported command %02x remains pending\n", command);
		}
	}
}

u32 su2000_state::format_io_r(offs_t offset, u32 mem_mask)
{
	if (!(m_format_config->read() & 1))
		return ~0U;

	u32 result = ~0U;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (8 * lane);
		const offs_t reg = offset * 4 + lane;
		if ((mem_mask & mask) && (reg < 4))
			result = (result & ~mask) | (u32(m_format_pit->read(reg)) << (8 * lane));
	}
	return result;
}

void su2000_state::format_io_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (!(m_format_config->read() & 1))
		return;

	for (u32 lane = 0; lane < 4; lane++)
	{
		if (!(mem_mask & (0xffU << (8 * lane))))
			continue;
		const offs_t reg = offset * 4 + lane;
		const u8 value = u8(data >> (8 * lane));
		if (reg < 4)
			m_format_pit->write(reg, value);
		else
			logerror("SU2000 format: unimplemented I/O write +%x = %02x\n", u32(reg), value);
	}
}


// InsideTrak protocol simulation; sensor alignment, offsets and filtering are not emulated.
void su2000_state::tracker_queue(const u8 *data, u32 length)
{
	if (length > std::size(m_tracker_fifo) - (m_tracker_fifo_head - m_tracker_fifo_tail))
	{
		logerror("SU2000 tracker: output FIFO overflow\n");
		return;
	}

	for (u32 i = 0; i < length; i++)
		m_tracker_fifo[m_tracker_fifo_head++ % std::size(m_tracker_fifo)] = data[i];
}

INPUT_CHANGED_MEMBER(su2000_state::keyboard_control_changed)
{
	// Drive the existing keyboard matrix so normal make, break and repeat handling applies.
	if (!m_keyboard_keys[param >> 4].found())
		fatalerror("SU2000: missing keyboard port for scancode %02x", param);
	ioport_field *const key = m_keyboard_keys[param >> 4]->field(1U << (param & 15));
	if (!key)
		fatalerror("SU2000: missing keyboard field for scancode %02x", param);
	key->set_value(newval != 0);
}

void su2000_state::tracker_status()
{
	u8 response[56];
	std::fill(std::begin(response), std::end(response), u8(' '));
	std::memcpy(&response[0], "21S7F0000", 9);
	std::memcpy(&response[15], "151.03", 6);
	std::memcpy(&response[25], "InsideTRAK CPG2047-001-01", 25);
	response[53] = '\r';
	response[54] = '\n';
	response[55] = 0;
	tracker_queue(response, std::size(response));
}

void su2000_state::tracker_pose(u32 station)
{
	if (!(m_tracker_station_mask & (1U << (station - 1))))
	{
		logerror("SU2000 tracker: request for inactive station %u\n", station);
		return;
	}
	if (m_tracker_fifo_head != m_tracker_fifo_tail)
	{
		logerror("SU2000 tracker: station %u requested with output pending\n", station);
		return;
	}

	u8 response[16]{ ' ', u8('0' + station) };
	// The guest converts the final angle to pi - angle; keep the unused roll neutral.
	response[12] = 0xff;
	response[13] = 0x7f;
	if (station == 1)
	{
		// Positions span approximately +/-200 cm; angles use 32768 units per 180 degrees.
		const bool walking_controls = bool(m_format_config->read() & 1);
		const s32 values[] = {
			walking_controls ? 0 : (s32(m_tracker_x->read()) - 0x8000) * 2184 / 32768,
			walking_controls ? 0 : (0x8000 - s32(m_tracker_y->read())) * 2184 / 32768,
			0,
			s32(m_tracker_yaw->read()) - 0xc000,
			(0x8000 - s32(m_tracker_pitch->read())) / 2,
			32767
		};
		for (u32 i = 0; i < std::size(values); i++)
		{
			const u16 value = u16(values[i]);
			response[2 + 2 * i] = u8(value);
			response[3 + 2 * i] = u8(value >> 8);
		}
	}
	else if (m_format_config->read() & 1)
	{
		// Pac-Man uses station 2 roll as a turn input.
		const u16 roll = u16(32767 + (s32(m_tracker_x->read()) - 0x8000) / 2);
		response[12] = u8(roll);
		response[13] = u8(roll >> 8);
	}
	response[14] = '\r';
	response[15] = '\n';
	tracker_queue(response, std::size(response));
}

void su2000_state::tracker_command_w(u8 data)
{
	if (!m_tracker_command_length && !m_tracker_command_overflow)
	{
		if (data == 'W')
		{
			m_tracker_fifo_head = m_tracker_fifo_tail = 0;
			m_tracker_station_mask = 3;
			return;
		}
		if (data == 'S')
		{
			tracker_status();
			return;
		}
		if (data == 'D')
		{
			logerror("SU2000 tracker: command D is not emulated; using binary records\n");
			return;
		}
	}

	if (data == '\r' || data == '\n')
	{
		if (m_tracker_command_overflow)
		{
			m_tracker_command_overflow = false;
			m_tracker_command_length = 0;
			return;
		}
		if (!m_tracker_command_length)
			return;

		m_tracker_command[m_tracker_command_length] = 0;
		if ((m_tracker_command_length == 4) && (m_tracker_command[0] == 'l')
			&& (m_tracker_command[1] >= '1') && (m_tracker_command[1] <= '2')
			&& (m_tracker_command[2] == ',') && ((m_tracker_command[3] == '0') || (m_tracker_command[3] == '1')))
		{
			const u8 bit = 1U << (m_tracker_command[1] - '1');
			if (m_tracker_command[3] == '1')
				m_tracker_station_mask |= bit;
			else
				m_tracker_station_mask &= ~bit;
		}
		else if ((m_tracker_command_length == 2) && (m_tracker_command[0] == 'l')
			&& (m_tracker_command[1] >= '1') && (m_tracker_command[1] <= '2'))
		{
			const u8 response[] = { '2', u8(m_tracker_command[1]), 'l',
				u8((m_tracker_station_mask & 1) ? '1' : '0'),
				u8((m_tracker_station_mask & 2) ? '1' : '0'), '\r', '\n', 0 };
			tracker_queue(response, std::size(response));
		}
		else
			logerror("SU2000 tracker: command '%s' is not emulated\n", m_tracker_command);
		m_tracker_command_length = 0;
	}
	else if (!m_tracker_command_overflow)
	{
		if (m_tracker_command_length < std::size(m_tracker_command) - 1)
			m_tracker_command[m_tracker_command_length++] = char(data);
		else
		{
			logerror("SU2000 tracker: command buffer overflow\n");
			m_tracker_command_overflow = true;
		}
	}
}

u32 su2000_state::tracker_io_r(offs_t, u32 mem_mask)
{
	if (!(m_tracker_config->read() & 1))
		return 0;

	u32 result = 0;
	if (mem_mask & 0x000000ffU)
	{
		u32 tail = m_tracker_fifo_tail;
		const u32 count = (mem_mask & 0x0000ff00U) ? 2 : 1;
		for (u32 i = 0; i < count; i++)
		{
			if (tail != m_tracker_fifo_head)
				result |= u32(m_tracker_fifo[tail++ % std::size(m_tracker_fifo)]) << (8 * i);
			else if (!machine().side_effects_disabled())
				logerror("SU2000 tracker: read from empty output FIFO\n");
		}
		if (!machine().side_effects_disabled())
			m_tracker_fifo_tail = tail;
	}
	else if (mem_mask & 0x0000ff00U)
		result = u32(0x02 | ((m_tracker_fifo_head != m_tracker_fifo_tail) ? 0x01 : 0)) << 8;
	return result;
}

void su2000_state::tracker_io_w(offs_t, u32 data, u32 mem_mask)
{
	if (!(m_tracker_config->read() & 1))
		return;

	for (u32 lane = 0; lane < 4; lane++)
	{
		if (!(mem_mask & (0xffU << (lane * 8))))
			continue;
		if (lane == 0)
			tracker_command_w(u8(data));
		else if (lane <= 2)
			tracker_pose(lane);
		else
			logerror("SU2000 tracker: software sync is not emulated\n");
	}
}

u32 su2000_state::pix_vram_r(offs_t offset, u32)
{
	const u32 address = offset * 4;
	return (u32(m_pix_vram[address]) << 24) | (u32(m_pix_vram[address + 1]) << 16) |
			(u32(m_pix_vram[address + 2]) << 8) | m_pix_vram[address + 3];
}

void su2000_state::pix_vram_w(offs_t offset, u32 data, u32 mem_mask)
{
	const u32 address = offset * 4;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xff000000U >> (lane * 8);
		if (mem_mask & mask)
			m_pix_vram[address + lane] = u8(data >> (24 - lane * 8));
	}
}

u32 su2000_state::pix_vram_sam_r(offs_t offset, u32)
{
	// VRAM serial access stages an entire 8 KB row through the card's SAM.
	const u32 row = (offset * 4) & 0x003fe000;
	std::copy_n(&m_pix_vram[row], sizeof(m_pix_sam), m_pix_sam);
	return 0;
}

void su2000_state::pix_vram_sam_w(offs_t offset, u32 data, u32 mem_mask)
{
	const u32 row = (offset * 4) & 0x003fe000;
	if (data == 0xffffffffU)
	{
		std::copy_n(m_pix_sam, sizeof(m_pix_sam), &m_pix_vram[row]);
		return;
	}

	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 lane_mask = 0xff000000U >> (lane * 8);
		if (!(mem_mask & lane_mask))
			continue;
		const u8 mask = u8(data >> (24 - lane * 8));
		for (u32 i = lane; i < sizeof(m_pix_sam); i += 4)
			m_pix_vram[row + i] = (m_pix_vram[row + i] & ~mask) | (m_pix_sam[i] & mask);
	}
}

bool su2000_state::pix_fifo_pop(u16 &word)
{
	if (m_pix_fifo_tail == m_pix_fifo_head)
		return false;

	word = m_pix_fifo[m_pix_fifo_tail++ & 0x0fff];
	return true;
}

void su2000_state::pix_fifo_push(u16 word)
{
	if (!(m_pix_ctrl & 0x21))
		return;

	if (m_pix_fifo_head - m_pix_fifo_tail >= 4096)
	{
		logerror("SU2000 PIX FIFO overflow\n");
		return;
	}

	m_pix_fifo[m_pix_fifo_head++ & 0x0fff] = word;
}

u32 su2000_state::pix_cpu_fifo_r(offs_t, u32 mem_mask)
{
	u16 word = m_pix_last_fifo;
	if (machine().side_effects_disabled())
	{
		if (m_pix_fifo_tail != m_pix_fifo_head)
			word = m_pix_fifo[m_pix_fifo_tail & 0x0fff];
	}
	else if (pix_fifo_pop(word))
		m_pix_last_fifo = word;

	return (mem_mask & 0xffff0000U) ? (u32(word) << 16) : word;
}

u32 su2000_state::pix_cpu_regs_r(offs_t offset, u32 mem_mask)
{
	if (offset)
		return (mem_mask & 0x0000ffffU) ? m_pix_cpu_ctrl : 0;

	u32 status = (m_pix_fifo_head != m_pix_fifo_tail) ? (1U << 29) : 0;
	status |= u32((m_pix_cpu_a->total_cycles() / 3200) % 312) << 1;
	return status;
}

void su2000_state::pix_cpu_regs_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (offset && (mem_mask & 0x0000ffffU))
		m_pix_cpu_ctrl = u16(data);
}

u8 su2000_state::pix_board_read_byte(u32 address) const
{
	const u32 top = address >> 28;
	if (top <= 1)
		return u8(m_pix_dram[(address & 0x00ffffff) >> 2] >> (24 - (address & 3) * 8));
	if ((address & 0xffc00000U) == 0x40000000U)
		return m_pix_vram[address & 0x003fffff];
	return 0xff;
}

void su2000_state::pix_board_write_byte(u32 address, u8 data)
{
	const u32 top = address >> 28;
	if (top <= 1)
	{
		const u32 shift = 24 - (address & 3) * 8;
		u32 &word = m_pix_dram[(address & 0x00ffffff) >> 2];
		word = (word & ~(0xffU << shift)) | (u32(data) << shift);
	}
	else if ((address & 0xffc00000U) == 0x40000000U)
		m_pix_vram[address & 0x003fffff] = data;
}

u32 su2000_state::pix_window_r(offs_t offset, u32 mem_mask)
{
	if (!(m_pix_ctrl & 0x10))
		return 0xffffffffU;

	const u32 page = (u32(m_pix_page_hi) << 24) | (u32(m_pix_page_lo) << 16);
	u32 result = 0xffffffffU;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (mem_mask & mask)
			result = (result & ~mask) | (u32(pix_board_read_byte(page | ((offset * 4 + lane) ^ 1))) << (lane * 8));
	}
	return result;
}

void su2000_state::pix_window_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (!(m_pix_ctrl & 0x10))
		return;

	const u32 page = (u32(m_pix_page_hi) << 24) | (u32(m_pix_page_lo) << 16);
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (mem_mask & mask)
			pix_board_write_byte(page | ((offset * 4 + lane) ^ 1), u8(data >> (lane * 8)));
	}
}

void su2000_state::pix_host_reg_w(u8 reg, u8 data)
{
	switch (reg)
	{
	case 0:
	{
		const u16 old = m_pix_ctrl;
		m_pix_ctrl = data;
		if ((data & 1) && !(old & 1))
		{
			m_pix_cpu_a->soft_reset();
			m_pix_cpu_a->resume(SUSPEND_REASON_DISABLE);
		}
		else if (!(data & 1))
			m_pix_cpu_a->suspend(SUSPEND_REASON_DISABLE, true);

		if ((data & 2) && !(old & 2))
		{
			m_pix_cpu_b->soft_reset();
			m_pix_cpu_b->resume(SUSPEND_REASON_DISABLE);
		}
		else if (!(data & 2))
			m_pix_cpu_b->suspend(SUSPEND_REASON_DISABLE, true);
		break;
	}
	case 1:
		m_pix_page_hi = data;
		break;
	case 2:
		m_pix_page_lo = data;
		break;
	case 3:
		m_pix_ctrl &= 0xfffe;
		m_pix_cpu_a->soft_reset();
		m_pix_cpu_a->suspend(SUSPEND_REASON_DISABLE, true);
		break;
	case 4:
		m_pix_ctrl &= 0xfffd;
		m_pix_cpu_b->soft_reset();
		m_pix_cpu_b->suspend(SUSPEND_REASON_DISABLE, true);
		break;
	default:
		break;
	}
}

u32 su2000_state::pix_io_r(offs_t offset, u32 mem_mask)
{
	u32 result = 0xffffffffU;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (!(mem_mask & mask))
			continue;

		const u32 reg = offset * 4 + lane;
		u8 data = 0xff;
		if (!reg)
		{
			const u32 level = m_pix_fifo_head - m_pix_fifo_tail;
			data = (m_pix_ctrl & 0x1f) | (level < 4096 ? 0x80 : 0) |
					(level < 2048 ? 0x40 : 0) | (level ? 0x20 : 0);
		}
		else if (reg == 1)
			data = m_pix_page_hi;
		else if (reg == 2)
			data = m_pix_page_lo;
		result = (result & ~mask) | (u32(data) << (lane * 8));
	}
	return result;
}

void su2000_state::pix_io_w(offs_t offset, u32 data, u32 mem_mask)
{
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (mem_mask & mask)
			pix_host_reg_w(offset * 4 + lane, u8(data >> (lane * 8)));
	}
}

u32 su2000_state::pix_fifo_io_r(offs_t, u32)
{
	return 0xffffffffU;
}

void su2000_state::pix_fifo_io_w(offs_t, u32 data, u32 mem_mask)
{
	for (u32 word = 0; word < 2; word++)
	{
		const u32 shift = word * 16;
		const u32 mask = 0xffffU << shift;
		if (mem_mask & mask)
			pix_fifo_push(u16(data >> shift));
	}
}

u32 su2000_state::pix_video_io_r(offs_t offset, u32 mem_mask)
{
	u32 result = 0xffffffffU;
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (mem_mask & mask)
			result = (result & ~mask) | (u32(m_pix_video_reg[(offset * 4 + lane) & 15]) << (lane * 8));
	}
	return result;
}

void su2000_state::pix_video_io_w(offs_t offset, u32 data, u32 mem_mask)
{
	for (u32 lane = 0; lane < 4; lane++)
	{
		const u32 mask = 0xffU << (lane * 8);
		if (mem_mask & mask)
			m_pix_video_reg[(offset * 4 + lane) & 15] = u8(data >> (lane * 8));
	}
}

bool su2000_state::pix_render(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	const auto read_dword = [this](u32 offset) { return m_pix_dram[offset >> 2]; };

	const u32 display_base = read_dword(0x200c);
	const u32 stride = read_dword(0x7040);
	const u32 rows = read_dword(0x7050);
	const bool px16 = BIT(read_dword(0x2104), 9);
	const u32 bpp = px16 ? 2 : 4;
	if ((display_base & 0xffc00000U) != 0x40000000U || !stride || stride > 8192 || !rows || rows > 512)
		return false;

	const u32 width = stride / bpp;
	const u32 height = std::min<u32>(rows * 0x2000 / stride, 1024);
	if (!width || !height)
		return false;

	bitmap.fill(rgb_t::black(), cliprect);
	for (int y = cliprect.top(); y <= cliprect.bottom() && u32(y) < height; y++)
	{
		u32 *dst = &bitmap.pix(y);
		const u32 row = (display_base + u32(y) * stride) & 0x003fffff;
		for (int x = cliprect.left(); x <= cliprect.right() && u32(x) < width; x++)
		{
			const u32 source = (row + u32(x) * bpp) & 0x003fffff;
			if (px16)
			{
				const u16 pixel = (u16(m_pix_vram[source]) << 8) | m_pix_vram[(source + 1) & 0x003fffff];
				dst[x] = (((pixel >> 8) & 15) * 17) | ((((pixel >> 4) & 15) * 17) << 8) | ((pixel & 15) * 17 << 16);
			}
			else
				dst[x] = (u32(m_pix_vram[(source + 3) & 0x003fffff]) << 16) |
						(u32(m_pix_vram[(source + 2) & 0x003fffff]) << 8) |
						m_pix_vram[(source + 1) & 0x003fffff];
		}
	}

	// The framebuffer stride and allocation only approximate the VID 1000's active area.
	if (u32(screen.width()) != width || u32(screen.height()) != height)
		screen.configure(width, height, rectangle(0, width - 1, 0, height - 1), screen.frame_period());
	return true;
}

u32 su2000_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (!pix_render(screen, bitmap, cliprect))
		bitmap.fill(rgb_t::black(), cliprect);
	return 0;
}


/*************************************
 *
 *  Inputs
 *
 *************************************/

static INPUT_PORTS_START( su2000_arcade_keyboard )
	PORT_START("pc_keyboard_2")
	PORT_BIT( 0x4000, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_DEVICE_MEMBER(DEVICE_SELF_OWNER, FUNC(su2000_state::coin_input_r))

	PORT_START("pc_keyboard_4")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_CUSTOM ) PORT_READ_LINE_DEVICE_MEMBER(DEVICE_SELF_OWNER, FUNC(su2000_state::start_input_r))
INPUT_PORTS_END

static INPUT_PORTS_START( su2000 )
	PORT_START("GAME_CONTROLS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_COIN1 )
	if (ENABLE_PC_KEYBOARD)
		PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(su2000_state::keyboard_control_changed), 0x2e)
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_START1 )
	if (ENABLE_PC_KEYBOARD)
		PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(su2000_state::keyboard_control_changed), 0x40)

	PORT_START("SOUNDSCAPE")
	PORT_CONFNAME( 0x01, 0x00, "Experimental Soundscape" )
	PORT_CONFSETTING( 0x00, DEF_STR( Off ) )
	PORT_CONFSETTING( 0x01, DEF_STR( On ) )

	PORT_START("TRACKER")
	PORT_CONFNAME( 0x01, 0x01, "InsideTrak Simulation" )
	PORT_CONFSETTING( 0x00, DEF_STR( Off ) )
	PORT_CONFSETTING( 0x01, DEF_STR( On ) )

	PORT_START("FORMAT")
	PORT_CONFNAME( 0x01, 0x00, "Format Card Simulation" )
	PORT_CONFSETTING( 0x00, DEF_STR( Off ) )
	PORT_CONFSETTING( 0x01, DEF_STR( On ) )

	PORT_START("FORMAT_BUTTONS")
	PORT_BIT( 0x20, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Wand Walk")
	PORT_BIT( 0xdf, IP_ACTIVE_HIGH, IPT_UNUSED )

	PORT_START("TRACKER_X")
	PORT_BIT( 0xffff, 0x8000, IPT_AD_STICK_X ) PORT_NAME("Head Position / Turn X") PORT_MINMAX(0x0000, 0xffff) PORT_SENSITIVITY(100) PORT_KEYDELTA(2048)

	PORT_START("TRACKER_Y")
	PORT_BIT( 0xffff, 0x8000, IPT_AD_STICK_Y ) PORT_NAME("Head Position / Walk Y") PORT_MINMAX(0x0000, 0xffff) PORT_SENSITIVITY(100) PORT_KEYDELTA(2048)

	// Keep yaw and pitch on separate axes from the primary position controls.
	PORT_START("TRACKER_YAW")
	PORT_BIT( 0xffff, 0x8000, IPT_AD_STICK_Z ) PORT_NAME("Head Yaw") PORT_MINMAX(0x0000, 0xffff) PORT_SENSITIVITY(100) PORT_KEYDELTA(2048) PORT_CODE(JOYCODE_Z)

	PORT_START("TRACKER_PITCH")
	PORT_BIT( 0xffff, 0x8000, IPT_PADDLE_V ) PORT_NAME("Head Pitch") PORT_MINMAX(0x0000, 0xffff) PORT_SENSITIVITY(100) PORT_KEYDELTA(2048) PORT_CODE(JOYCODE_W)
INPUT_PORTS_END


/*************************************
 *
 *  Machine Configuration
 *
 *************************************/

void su2000_state::su2000(machine_config &config)
{
	/* Basic machine hardware */
	I486(config, m_maincpu, I486_CLOCK);
	m_maincpu->set_addrmap(AS_PROGRAM, &su2000_state::pcat_map);
	m_maincpu->set_addrmap(AS_IO, &su2000_state::pcat_io);
	m_maincpu->set_irq_acknowledge_callback("pic8259_1", FUNC(pic8259_device::inta_cb));

	MC88110(config, m_pix_cpu_a, MC88110_CLOCK);
	m_pix_cpu_a->set_addrmap(AS_PROGRAM, &su2000_state::pix_cpu_map);
	MC88110(config, m_pix_cpu_b, MC88110_CLOCK);
	m_pix_cpu_b->set_addrmap(AS_PROGRAM, &su2000_state::pix_cpu_map);

	M68000(config, m_sound_cpu, 8_MHz_XTAL);
	m_sound_cpu->set_addrmap(AS_PROGRAM, &su2000_state::sound_cpu_map);
	m_sound_cpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &su2000_state::sound_cpu_space_map);

	SPEAKER(config, "soundscape_l").front_left();
	SPEAKER(config, "soundscape_r").front_right();
	ES5506(config, m_otto, 16_MHz_XTAL); // Format C clock is not yet verified.
	m_otto->set_channels(1);
	m_otto->set_addrmap(0, &su2000_state::sound_sample_map<0>);
	m_otto->set_addrmap(1, &su2000_state::sound_sample_map<1>);
	m_otto->set_addrmap(2, &su2000_state::sound_sample_map<2>);
	m_otto->set_addrmap(3, &su2000_state::sound_sample_map<3>);
	m_otto->irq_cb().set(FUNC(su2000_state::sound_otto_irq_w));
	m_otto->add_route(0, "soundscape_l", 1.0);
	m_otto->add_route(1, "soundscape_r", 1.0);

	PIT8254(config, m_format_pit);
	m_format_pit->set_clk<1>(1'000'000);
	m_format_pit->out_handler<1>().set(m_format_pit, FUNC(pit8253_device::write_clk2));

	/* Video hardware */
	// TODO: Hualon ISA custom
	screen_device &screen(SCREEN(config, "screen"));
	screen.set_raw(25.1748_MHz_XTAL, 900, 0, 640, 526, 0, 480);
	screen.set_screen_update("vga", FUNC(vga_device::screen_update));

	VGA(config, m_vga);
	m_vga->set_screen("screen");
	m_vga->set_vram_size(0x100000);

	screen_device &pixscreen(SCREEN(config, "pixscreen"));
	// Placeholder timing and initial geometry; replace with set_raw when VID 1000 timings are verified.
	pixscreen.set_refresh_hz(60);
	pixscreen.set_size(640, 480);
	pixscreen.set_visarea_full();
	pixscreen.set_screen_update(FUNC(su2000_state::screen_update));

	pcat_common(config);
	if (!ENABLE_PC_KEYBOARD)
		subdevice<at_keyboard_device>("at_keyboard")->set_input_ports(INPUT_PORTS_NAME(su2000_arcade_keyboard));
	m_dma8237_1->out_eop_callback().set(FUNC(su2000_state::sound_dma_eop_w));
	m_dma8237_1->in_ior_callback<0>().set(FUNC(su2000_state::sound_dma_r));
	m_dma8237_1->in_ior_callback<1>().set(FUNC(su2000_state::sound_dma_r));
	m_dma8237_1->in_ior_callback<3>().set(FUNC(su2000_state::sound_dma_r));
	m_dma8237_1->out_iow_callback<0>().set(FUNC(su2000_state::sound_dma_w));
	m_dma8237_1->out_iow_callback<1>().set(FUNC(su2000_state::sound_dma_w));
	m_dma8237_1->out_iow_callback<3>().set(FUNC(su2000_state::sound_dma_w));

	ide_controller_device &ide(IDE_CONTROLLER(config, "ide").options(ata_devices, "hdd", "cdrom", true));
	ide.irq_handler().set("pic8259_2", FUNC(pic8259_device::ir6_w));
	// Bypass the unemulated Format C mixer for the CD drive's analog output.
	ide.slot(1).set_option_machine_config("cdrom", [] (device_t *device)
	{
		cdda_device *const cdda = device->subdevice<cdda_device>("cdda");
		cdda->add_route(0, ":soundscape_l", 1.0);
		cdda->add_route(1, ":soundscape_r", 1.0);
	});

	DS12885(config.replace(), m_mc146818); // TODO: Rename m_mc146818 to m_rtc
	m_mc146818->irq().set("pic8259_2", FUNC(pic8259_device::ir0_w));
	m_mc146818->set_century_index(0x32);
}


/*************************************
 *
 *  ROM definitions
 *
 *************************************/

ROM_START( su2000 )
	ROM_REGION(0x100000, "maincpu", 0)
	ROM_LOAD("hmc86304_bios_v208.u7",       0xc0000, 0x08000, CRC(c6c32f1a) SHA1(a07ade7f0567e1978cd8cee73c6a5d7b5e5f947f) )
	ROM_LOAD("amibios_486dx_isa_bios.u32",  0xf0000, 0x10000, CRC(811d3639) SHA1(a64d6026c16ac8c79f22b2c241f149402449fafb) )


	ROM_REGION32_LE(0x1000000, "tracker", 0)
	ROM_LOAD32_WORD("ver_151_03_u16.u16",   0x00000, 0x20000, CRC(8354d059) SHA1(a88df7cc259c1c39316cc3bff9e08aa4e8d3d2c0) )
	ROM_LOAD32_WORD("ver_151_03_u17.u17",   0x00002, 0x20000, CRC(ace4081d) SHA1(f57287ded53f8d127bcdc9e34b8adb356fe55e5e) )

	ROM_REGION(0x8000, "format", 0)
	ROM_LOAD("wfc062_212.u62",              0x00000, 0x08000, CRC(9a6b553a) SHA1(7045f733446866ee3171e175e1b22d9384fda1b5) )


	ROM_REGION(0x8000, "pals", 0)
	/**********/
	/* Format */
	/**********/

	/* GAL20V8A */
	ROM_LOAD("wfc065a.u65",                 0x00000, 0x00100, NO_DUMP )

	/* PALCE20V8H */
	ROM_LOAD("wfc066a.u66",                 0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wfc067b.u67",                 0x00000, 0x00100, NO_DUMP )

	/* GAL16V8B */
	ROM_LOAD("wfc071a.u71",                 0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wfc014a.u14",                 0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wfc072a.u72",                 0x00000, 0x00100, NO_DUMP )

	/***********/
	/* PIX1000 */
	/***********/

	/* PALCE16V8H */
	ROM_LOAD("wi01p006.u6",                 0x00000, 0x00892, CRC(528142eb) SHA1(2c152c6540f3d38cb881296decba957f8b5c7c58) )
	ROM_LOAD("wi01p026.u26",                0x00000, 0x00892, CRC(528142eb) SHA1(2c152c6540f3d38cb881296decba957f8b5c7c58) )
	ROM_LOAD("wi01p044.u44",                0x00000, 0x00892, CRC(a2ad9cf8) SHA1(67d44807f7346baf87c15d35c27458b0a7d5de89) )
	ROM_LOAD("wi01p045.u45",                0x00000, 0x00892, CRC(e2a13df7) SHA1(eaa5ee3a92d11f0722934cb6d3443ead903dc78f) )
	ROM_LOAD("wi01p046.u46",                0x00000, 0x00892, CRC(4c22fba5) SHA1(6fabc7a0790f8b883b83fa6fe5f1ee1302d284e2) )
	ROM_LOAD("wi01p050.u50",                0x00000, 0x00892, CRC(7cb0931f) SHA1(394c100b33e5b8d1b2f4979399ad0791af39da28) )
	ROM_LOAD("wi01p053.u53",                0x00000, 0x00892, CRC(d2eb2493) SHA1(a66b4733da0f4f0869839630063c52a733f5ea8c) )
	ROM_LOAD("wi01p054.u54",                0x00000, 0x00892, CRC(96d3506e) SHA1(682ba8a7a17176ff41047cd9a9cfefdc2dc0fd64) )
	ROM_LOAD("wi01p056.u56",                0x00000, 0x00892, CRC(8bf57db4) SHA1(1a5315397b1903c36d7450e873603584db8a00e8) )
	ROM_LOAD("wi01p058.u58",                0x00000, 0x00892, CRC(882f6405) SHA1(e3b7c278f4ee9e0e11741d9ed7c5b32978a3d185) )
	ROM_LOAD("wi01p067.u67",                0x00000, 0x00892, CRC(a97cff8e) SHA1(78451a4bffecd4e1655e7a89971e28b47f5c8829) )
	ROM_LOAD("wi01p075.u75",                0x00000, 0x00892, CRC(3d1adb17) SHA1(b1af8c069de3df3c757e211b372f535b513c6326) )
	ROM_LOAD("wi01p079.u79",                0x00000, 0x00892, CRC(3d3ad152) SHA1(a769bc80514873c2f238e6c8842c5b23596b4a42) )
	ROM_LOAD("wi01p080.u80",                0x00000, 0x00892, CRC(657a4495) SHA1(c5bbd5e5f065a99f9f3d7ce89ca833779c338da5) )

	/* PALCE20V8H */
	ROM_LOAD("wi01p048.u48",                0x00000, 0x00a92, CRC(b9958131) SHA1(058203eefb1645a446ff3ff4a170a673ad65076c) )
	ROM_LOAD("wi01p049.u49",                0x00000, 0x00a92, CRC(820d245a) SHA1(8690e6eb46617c3dc78e1b233970a9318101101c) )
	ROM_LOAD("wi01p070.u70",                0x00000, 0x00a92, CRC(4322291e) SHA1(e8751b585a4fb3f371e67616abf48c9d23847b77) )
	ROM_LOAD("wi01p072.u72",                0x00000, 0x00a92, CRC(fe77b66b) SHA1(aa13619346a566613f0fa9e3723419f65ffd3ea8) )
	ROM_LOAD("wi01p073.u73",                0x00000, 0x00a92, CRC(e02fe7c1) SHA1(ca22b30391453daae943007a0c04b5a28a958c18) )
	ROM_LOAD("wi01p074.u74",                0x00000, 0x00a92, CRC(fca2823c) SHA1(6628f1ba3827a3d333ed88c5f20ca94a1439c75e) )
	ROM_LOAD("wi01p083.u83",                0x00000, 0x00a92, CRC(902731aa) SHA1(862c2e6fb75fbd712aeaf9eb3b8a84210332fa66) )
	ROM_LOAD("wi01p092.u92",                0x00000, 0x00a92, CRC(f996657e) SHA1(01c2c774a9d5f4bcb78742cd606864eff512bfce) )

	/* PALCE22V10 */
	ROM_LOAD("wi01p047.u47",                0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wi01p077.u77",                0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wi01p087.u87",                0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("wi01p025.u25",                0x00000, 0x00100, NO_DUMP )

	/***********/
	/* Tracker */
	/***********/

	/* TIBPAL16L8 */
	ROM_LOAD("u37 335d.u37",                0x00000, 0x00100, NO_DUMP )
	ROM_LOAD("u40 4116.u40",                0x00000, 0x00100, NO_DUMP )

	/***********/
	/* VID1000 */
	/***********/

	/* PALCE20V8H */
	ROM_LOAD("wi02p000.u23",                0x00000, 0x00a92, CRC(bab34c4b) SHA1(a3f4f17a122cc0d063cb700b3d183b894d857cb4) )
	ROM_LOAD("wi02p001.u32",                0x00000, 0x00a92, CRC(b438ce94) SHA1(f36c681b3d09835393a8be5079263915d3480b88) )
	ROM_LOAD("wi02p002.u22",                0x00000, 0x00a92, CRC(bab34c4b) SHA1(a3f4f17a122cc0d063cb700b3d183b894d857cb4) )
	ROM_LOAD("wi02p003.u31",                0x00000, 0x00a92, CRC(b438ce94) SHA1(f36c681b3d09835393a8be5079263915d3480b88) )
	ROM_LOAD("wi02p004.u6",                 0x00000, 0x00a92, CRC(bab34c4b) SHA1(a3f4f17a122cc0d063cb700b3d183b894d857cb4) )
	ROM_LOAD("wi02p005.u14",                0x00000, 0x00a92, CRC(b438ce94) SHA1(f36c681b3d09835393a8be5079263915d3480b88) )
	ROM_LOAD("wi02p006.u5",                 0x00000, 0x00a92, CRC(bab34c4b) SHA1(a3f4f17a122cc0d063cb700b3d183b894d857cb4) )
	ROM_LOAD("wi02p007.u13",                0x00000, 0x00a92, CRC(b438ce94) SHA1(f36c681b3d09835393a8be5079263915d3480b88) )

	/* PALCE16V8H */
	ROM_LOAD("wi02p008.u51",                0x00000, 0x00892, CRC(7c421890) SHA1(49d0ab674a8cb4e18ae5ba570132111ed3ccd546) )
	ROM_LOAD("wi02p009.u49",                0x00000, 0x00892, CRC(ff63d60c) SHA1(8ee8629cc24cd18b944ffab3830ed474a1189179) )
	ROM_LOAD("wi02p010.u72",                0x00000, 0x00892, CRC(68f48053) SHA1(17ae9f5caa4b2f4ff700ce44294d3d2881bd4e62) )
	ROM_LOAD("wi02p011.u88",                0x00000, 0x00892, CRC(78701d0f) SHA1(089d5df945638cb811caa963430f5d6658c68947) )
	ROM_LOAD("wi02p012.u85",                0x00000, 0x00892, CRC(1c489ff9) SHA1(a0e1c00c9a5dd870b84f869070961d25724cea92) )
	ROM_LOAD("wi02p013.u86",                0x00000, 0x00892, CRC(19de958f) SHA1(a160f6b0e2a7e42457b470dbcf9415feaad880aa) )
	ROM_LOAD("wi02p014.u82",                0x00000, 0x00892, CRC(845e4d48) SHA1(6aaeabad0e86fe480773b4b51ca4f7c1c8935993) )
	ROM_LOAD("wi02p015.u74",                0x00000, 0x00892, CRC(a10d1876) SHA1(4091fa0a3abb2baeabcc6b250342cf29829af21a) )
	ROM_LOAD("wi02p016.u52",                0x00000, 0x00892, CRC(d84b58c2) SHA1(087b5a56ddb6bef6b1bc93b9a8e0d23de27aa399) )
ROM_END

} // anonymous namespace


/*************************************
 *
 *  Game driver(s)
 *
 *************************************/

GAME( 1993, su2000, 0, su2000, su2000, su2000_state, empty_init, ROT0, "Virtuality", "SU2000", MACHINE_IS_BIOS_ROOT | MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND )
