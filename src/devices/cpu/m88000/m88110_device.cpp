// license:GPL-2.0-only
// copyright-holders:OM3GAZX
// Modified for MAME on 2026-12-07.

#include "emu.h"
#include "m88110_device.h"

#include "emuopts.h"
#include "cpu/drcumlsh.h"
#include "cpu/m88000/m88000d.h"

#include <algorithm>
#include <bit>
#include <cinttypes>

namespace {

enum class register_operation
{
	unsupported,
	and_op,
	and_complement,
	xor_op,
	xor_complement,
	or_op,
	or_complement,
	add,
	sub,
	multiply,
	divide_unsigned,
	compare,
	find_first_one,
	find_first_zero,
	lda_half,
	lda_word,
	lda_double,
	lda_extended
};

enum class memory_operation
{
	unsupported,
	load_byte,
	load_byte_unsigned,
	load_half,
	load_half_unsigned,
	load_word,
	load_double,
	load_float,
	load_float_double,
	load_extended,
	exchange_byte,
	exchange_word,
	store_byte,
	store_half,
	store_word,
	store_double,
	store_float,
	store_float_double,
	store_extended
};

enum class bitfield_operation
{
	unsupported,
	clear,
	set,
	extract,
	extract_unsigned,
	make,
	rotate
};

enum class floating_operation
{
	unsupported,
	add,
	subtract,
	multiply,
	divide,
	square_root,
	compare,
	convert,
	from_integer,
	from_integer_extended,
	to_integer,
	move
};

enum class control_operation
{
	unsupported,
	load,
	store,
	exchange,
	load_float,
	store_float,
	exchange_float
};

enum class graphics_operation
{
	unsupported,
	multiply,
	compare,
	packed_arithmetic,
	pack8,
	pack16,
	pack32,
	unpack4,
	unpack8,
	unpack16,
	rotate_immediate,
	rotate_register
};

graphics_operation decode_graphics_operation(u32 inst)
{
	switch (inst & 0xfc00ffe0U)
	{
	case 0x88000000U: return graphics_operation::multiply;
	case 0x88002020U: case 0x88002040U: case 0x88002060U:
	case 0x880020a0U: case 0x880020c0U: case 0x880020e0U:
	case 0x88002120U: case 0x88002140U: case 0x88002160U:
	case 0x880021a0U: case 0x880021c0U: case 0x880021e0U:
	case 0x88003020U: case 0x88003040U: case 0x88003060U:
	case 0x88003080U: case 0x880030c0U: case 0x880030e0U:
	case 0x88003120U: case 0x88003140U: case 0x88003160U:
	case 0x880031a0U: case 0x880031c0U: case 0x880031e0U:
		return graphics_operation::packed_arithmetic;
	case 0x88003860U: return graphics_operation::compare;
	case 0x88006160U: return graphics_operation::pack8;
	case 0x88006240U:
	case 0x88006260U: return graphics_operation::pack16;
	case 0x88006420U:
	case 0x88006440U:
	case 0x88006460U: return graphics_operation::pack32;
	case 0x88007800U: return graphics_operation::rotate_register;
	default: break;
	}
	switch (inst & 0xfc00ffffU)
	{
	case 0x88006800U: return graphics_operation::unpack4;
	case 0x88006820U: return graphics_operation::unpack8;
	case 0x88006840U: return graphics_operation::unpack16;
	default: break;
	}
	return (inst & 0xfc00f87fU) == 0x88007000U ? graphics_operation::rotate_immediate : graphics_operation::unsupported;
}

control_operation decode_control_operation(u32 inst)
{
	if ((inst & 0xfc1ff81fU) == 0x80004000U)
		return control_operation::load;
	if ((inst & 0xfc1ff81fU) == 0x80004800U)
		return control_operation::load_float;
	if ((inst & 0xffe0f800U) == 0x80008000U)
		return control_operation::store;
	if ((inst & 0xffe0f800U) == 0x80008800U)
		return control_operation::store_float;
	if ((inst & 0xfc00f800U) == 0x8000c000U)
		return control_operation::exchange;
	if ((inst & 0xfc00f800U) == 0x8000c800U)
		return control_operation::exchange_float;
	return control_operation::unsupported;
}

floating_operation decode_floating_operation(u32 inst)
{
	u32 const move_opcode = inst & 0xfc1fffe0U;
	if (move_opcode == 0x84004200U || move_opcode == 0x84004280U ||
			move_opcode == 0x8400c000U || move_opcode == 0x8400c080U || move_opcode == 0x8400c300U)
		return floating_operation::move;
	if ((inst & 0xfc1f7e00U) == 0x84002200U)
		return floating_operation::from_integer_extended;
	u32 const td = (inst >> 5) & 3;
	u32 const t2 = (inst >> 7) & 3;
	u32 const t1 = (inst >> 9) & 3;
	bool const xrf = bool(inst & 0x8000);
	if (td > 2 || t1 > 2 || t2 > 2 || (!xrf && (td == 2 || t1 == 2 || t2 == 2)))
		return floating_operation::unsupported;
	if ((inst & 0xfc1f7f80U) == 0x84002000U)
		return (td < 2 || xrf) ? floating_operation::from_integer : floating_operation::unsupported;
	if ((inst & 0xfc1f7e00U) == 0x84000800U)
		return (!t1 && td != t2) ? floating_operation::convert : floating_operation::unsupported;
	u32 const integer_conversion = inst & 0xfc1f7e60U;
	if ((integer_conversion == 0x84004800U || integer_conversion == 0x84005000U || integer_conversion == 0x84005800U) &&
			!td && !t1)
		return floating_operation::to_integer;
	switch (inst & 0xfc007800U)
	{
	case 0x84000000U:
		return ((td == 2 && !t1 && !t2) || (t1 == 1 && t2 == 2)) ? floating_operation::unsupported : floating_operation::multiply;
	case 0x84002800U: return (t1 == 1 && t2 == 2) ? floating_operation::unsupported : floating_operation::add;
	case 0x84003000U: return (t1 == 1 && t2 == 2) ? floating_operation::unsupported : floating_operation::subtract;
	case 0x84003800U: return td < 2 ? floating_operation::compare : floating_operation::unsupported;
	case 0x84007000U: return (t1 == 1 && t2 == 2) ? floating_operation::unsupported : floating_operation::divide;
	case 0x84007800U:
		return ((inst & 0x001f0000U) || t1) ? floating_operation::unsupported : floating_operation::square_root;
	default: return floating_operation::unsupported;
	}
}

bool drc_carry_operation(u32 inst)
{
	u32 const base = inst & 0xfc00f8e0U;
	u32 const mode = (inst >> 8) & 7;
	return (base == 0xf4006000U || base == 0xf4007000U) &&
			(mode == 1 || mode == 2 || mode == 3 || mode == 5 || mode == 6 || mode == 7);
}

bool drc_wide_integer_operation(u32 inst)
{
	u32 const operation = inst & 0xfc00ffe0U;
	return operation == 0xf4006900U || operation == 0xf4006d00U;
}

bool drc_signed_divide_operation(u32 inst)
{
	return (inst >> 26) == 0x1e || (inst & 0xfc00ffe0U) == 0xf4007800U;
}

bool drc_trap_operation(u32 inst)
{
	u32 const bit_trap = inst & 0xfc00f800U;
	return bit_trap == 0xf000d000U || bit_trap == 0xf000d800U || bit_trap == 0xf000e800U ||
			(inst & 0xffe0ffe0U) == 0xf400f800U || (inst & 0xffe00000U) == 0xf8000000U;
}

bitfield_operation decode_bitfield_operation(u32 inst)
{
	u32 const primary = inst >> 26;
	if (primary == 0x3c)
	{
		switch (inst & 0xfc00fc00U)
		{
		case 0xf0008000U: return bitfield_operation::clear;
		case 0xf0008800U: return bitfield_operation::set;
		case 0xf0009000U: return bitfield_operation::extract;
		case 0xf0009800U: return bitfield_operation::extract_unsigned;
		case 0xf000a000U: return bitfield_operation::make;
		case 0xf000a800U: return (inst & 0x3e0) ? bitfield_operation::unsupported : bitfield_operation::rotate;
		default: return bitfield_operation::unsupported;
		}
	}
	if (primary == 0x3d)
	{
		switch (inst & 0xfc00ffe0U)
		{
		case 0xf4008000U: return bitfield_operation::clear;
		case 0xf4008800U: return bitfield_operation::set;
		case 0xf4009000U: return bitfield_operation::extract;
		case 0xf4009800U: return bitfield_operation::extract_unsigned;
		case 0xf400a000U: return bitfield_operation::make;
		case 0xf400a800U: return bitfield_operation::rotate;
		default: return bitfield_operation::unsupported;
		}
	}
	return bitfield_operation::unsupported;
}

memory_operation decode_memory_operation(u32 inst)
{
	switch (inst >> 26)
	{
	case 0x00: return memory_operation::load_float_double;
	case 0x01: return memory_operation::load_float;
	case 0x02: return memory_operation::load_half_unsigned;
	case 0x03: return memory_operation::load_byte_unsigned;
	case 0x04: return memory_operation::load_double;
	case 0x05: return memory_operation::load_word;
	case 0x06: return memory_operation::load_half;
	case 0x07: return memory_operation::load_byte;
	case 0x08: return memory_operation::store_double;
	case 0x09: return memory_operation::store_word;
	case 0x0a: return memory_operation::store_half;
	case 0x0b: return memory_operation::store_byte;
	case 0x0c: return memory_operation::store_float_double;
	case 0x0d: return memory_operation::store_float;
	case 0x0e: return memory_operation::store_extended;
	case 0x0f: return memory_operation::load_extended;
	case 0x3c:
		if (inst & 0x60)
			return memory_operation::unsupported;
		switch (inst & 0xfc00fc00U)
		{
		case 0xf0001000U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_float_double;
		case 0xf0001400U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_float;
		case 0xf0001800U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_extended;
		case 0xf0002000U: return memory_operation::store_float_double;
		case 0xf0002400U: return memory_operation::store_float;
		case 0xf0002800U: return memory_operation::store_extended;
		default: return memory_operation::unsupported;
		}
	case 0x3d:
		if (inst & 0x60)
			return memory_operation::unsupported;
		switch (inst & 0xfc00fc00U)
		{
		case 0xf4000000U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::exchange_byte;
		case 0xf4000400U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::exchange_word;
		case 0xf4000800U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_half_unsigned;
		case 0xf4000c00U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_byte_unsigned;
		case 0xf4001000U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_double;
		case 0xf4001400U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_word;
		case 0xf4001800U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_half;
		case 0xf4001c00U: return (inst & 0x80) ? memory_operation::unsupported : memory_operation::load_byte;
		case 0xf4002000U: return memory_operation::store_double;
		case 0xf4002400U: return memory_operation::store_word;
		case 0xf4002800U: return memory_operation::store_half;
		case 0xf4002c00U: return memory_operation::store_byte;
		default: return memory_operation::unsupported;
		}
	default: return memory_operation::unsupported;
	}
}

register_operation decode_register_operation(u32 inst)
{
	switch (inst & 0xfc1fffe0U)
	{
	case 0xf400e800U: return register_operation::find_first_one;
	case 0xf400ec00U: return register_operation::find_first_zero;
	default: break;
	}
	switch (inst & 0xfc00fee0U)
	{
	case 0xf4003200U: return register_operation::lda_double;
	case 0xf4003600U: return register_operation::lda_word;
	case 0xf4003a00U: return register_operation::lda_half;
	case 0xf4003e00U: return register_operation::lda_extended;
	default: break;
	}
	switch (inst & 0xfc00ffe0U)
	{
	case 0xf4004000U: return register_operation::and_op;
	case 0xf4004400U: return register_operation::and_complement;
	case 0xf4005000U: return register_operation::xor_op;
	case 0xf4005400U: return register_operation::xor_complement;
	case 0xf4005800U: return register_operation::or_op;
	case 0xf4005c00U: return register_operation::or_complement;
	case 0xf4006000U:
	case 0xf4007000U: return register_operation::add;
	case 0xf4006400U:
	case 0xf4007400U: return register_operation::sub;
	case 0xf4006800U: return register_operation::divide_unsigned;
	case 0xf4006c00U: return register_operation::multiply;
	case 0xf4006e00U: return register_operation::multiply;
	case 0xf4007c00U: return register_operation::compare;
	default: return register_operation::unsupported;
	}
}

bool drc_branch(u32 inst)
{
	u32 const op = inst >> 26;
	return (op >= 0x30 && op <= 0x37) || op == 0x3a || op == 0x3b ||
			(inst & 0xfffff3e0U) == 0xf400c000U || inst == 0xf400fc00U;
}

bool drc_eligible(u32 inst)
{
	u32 const op = inst >> 26;
	return (op >= 0x10 && op <= 0x1f) ||
			drc_branch(inst) ||
			decode_memory_operation(inst) != memory_operation::unsupported ||
			decode_bitfield_operation(inst) != bitfield_operation::unsupported ||
			decode_floating_operation(inst) != floating_operation::unsupported ||
			decode_control_operation(inst) != control_operation::unsupported ||
			decode_graphics_operation(inst) != graphics_operation::unsupported ||
			drc_carry_operation(inst) ||
			drc_wide_integer_operation(inst) ||
			drc_signed_divide_operation(inst) ||
			drc_trap_operation(inst) ||
			(op == 0x3d && decode_register_operation(inst) != register_operation::unsupported);
}

void generate_float_load(drcuml_block &block, m88110_core &core, u32 reg, u32 size, bool xrf,
		uml::parameter const &destination, uml::parameter const &temp, uml::parameter const &wide,
		uml::parameter const &wide_operand)
{
	static constexpr double zero = 0.0;
	if (xrf)
	{
		UML_FDLOAD(block, destination, reg ? &core.x[reg] : &zero, 0);
		if (!size)
		{
			UML_FSFRFLT(block, destination, destination, SIZE_QWORD);
			UML_FDFRFLT(block, destination, destination, SIZE_DWORD);
		}
	}
	else if (!size)
	{
		if (reg)
			UML_LOAD(block, temp, &core.r[reg], 0, SIZE_DWORD, SCALE_x1);
		else
			UML_MOV(block, temp, 0);
		UML_FSCOPYI(block, destination, temp);
		UML_FDFRFLT(block, destination, destination, SIZE_DWORD);
	}
	else
	{
		if (reg)
			UML_DLOAD(block, wide, &core.r[reg], 0, SIZE_DWORD, SCALE_x1);
		else
			UML_DMOV(block, wide, 0);
		UML_DSHL(block, wide, wide, 32);
		UML_DLOAD(block, wide_operand, &core.r[(reg + 1) & 31], 0, SIZE_DWORD, SCALE_x1);
		UML_DOR(block, wide, wide, wide_operand);
		UML_FDCOPYI(block, destination, wide);
	}
}

void generate_float_store(drcuml_block &block, m88110_core &core, u32 reg, u32 size, bool xrf,
		uml::parameter const &source, uml::parameter const &temp, uml::parameter const &wide)
{
	if (xrf)
	{
		if (reg)
		{
			if (!size)
			{
				UML_FSFRFLT(block, source, source, SIZE_QWORD);
				UML_FDFRFLT(block, source, source, SIZE_DWORD);
			}
			UML_FDSTORE(block, &core.x[reg], 0, source);
		}
	}
	else if (!size)
	{
		if (reg)
		{
			UML_FSFRFLT(block, source, source, SIZE_QWORD);
			UML_ICOPYFS(block, temp, source);
			UML_STORE(block, &core.r[reg], 0, temp, SIZE_DWORD, SCALE_x1);
		}
	}
	else
	{
		UML_ICOPYFD(block, wide, source);
		if ((reg + 1) & 31)
			UML_DSTORE(block, &core.r[(reg + 1) & 31], 0, wide, SIZE_DWORD, SCALE_x1);
		if (reg)
		{
			UML_DSHR(block, wide, wide, 32);
			UML_DSTORE(block, &core.r[reg], 0, wide, SIZE_DWORD, SCALE_x1);
		}
	}
}

void generate_float_compare(drcuml_block &block, uml::parameter const &result, uml::parameter const &temp,
		uml::parameter const &predicate, u32 label)
{
	static constexpr double zero = 0.0;
	UML_FDCMP(block, uml::F0, uml::F1);
	UML_JMPc(block, COND_NU, label);
	UML_MOV(block, result, 1);
	UML_JMP(block, label + 1);
	UML_LABEL(block, label);
	UML_MOV(block, result, 0);
	auto const add_relation = [&] (uml::condition_t condition, u32 bit)
	{
		UML_FDCMP(block, uml::F0, uml::F1);
		UML_SETc(block, condition, temp);
		UML_SHL(block, temp, temp, bit);
		UML_OR(block, result, result, temp);
	};
	add_relation(uml::COND_E, 2);
	add_relation(uml::COND_NE, 3);
	add_relation(uml::COND_A, 4);
	add_relation(uml::COND_BE, 5);
	add_relation(uml::COND_B, 6);
	add_relation(uml::COND_AE, 7);
	UML_FDLOAD(block, uml::F2, &zero, 0);
	auto const add_range = [&] (uml::condition_t zero_condition, uml::condition_t value_condition, bool conjunction, u32 bit)
	{
		UML_FDCMP(block, uml::F0, uml::F2);
		UML_SETc(block, zero_condition, temp);
		UML_FDCMP(block, uml::F0, uml::F1);
		UML_SETc(block, value_condition, predicate);
		if (conjunction)
			UML_AND(block, temp, temp, predicate);
		else
			UML_OR(block, temp, temp, predicate);
		UML_SHL(block, temp, temp, bit);
		UML_OR(block, result, result, temp);
	};
	add_range(uml::COND_B, uml::COND_A, false, 8);
	add_range(uml::COND_AE, uml::COND_BE, true, 9);
	add_range(uml::COND_A, uml::COND_B, true, 10);
	add_range(uml::COND_BE, uml::COND_AE, false, 11);
	UML_LABEL(block, label + 1);
}

void generate_compare(drcuml_block &block, uml::parameter const &lhs, uml::parameter const &rhs,
		uml::parameter const &signed_less, uml::parameter const &unsigned_less)
{
	// Index bits are equal, unsigned-less, and signed-less, respectively.
	static constexpr u32 results[8] = { 0x998, 0x968, 0x698, 0x668, 0xaa4, 0xaa4, 0xaa4, 0xaa4 };

	UML_CMP(block, lhs, rhs);
	UML_SETc(block, COND_E, lhs);
	UML_SETc(block, COND_L, signed_less);
	UML_SETc(block, COND_B, unsigned_less);
	UML_SHL(block, lhs, lhs, 2);
	UML_SHL(block, unsigned_less, unsigned_less, 1);
	UML_OR(block, lhs, lhs, unsigned_less);
	UML_OR(block, lhs, lhs, signed_less);
	UML_LOAD(block, lhs, results, lhs, SIZE_DWORD, SCALE_x4);
}

} // anonymous namespace

DEFINE_DEVICE_TYPE(MC88110, mc88110_device, "mc88110", "Motorola MC88110")

mc88110_device::mc88110_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, MC88110, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 32, 32, 0)
	, m_drc_cache(16 * 1024 * 1024)
	, m_core(this)
	, m_icount(0)
{
}

void mc88110_device::soft_reset(u32 pc)
{
	m_core.reset(pc);
}

device_memory_interface::space_config_vector mc88110_device::memory_space_config() const
{
	return space_config_vector{ std::make_pair(AS_PROGRAM, &m_program_config) };
}

std::unique_ptr<util::disasm_interface> mc88110_device::create_disassembler()
{
	return std::make_unique<mc88110_disassembler>();
}

void mc88110_device::device_start()
{
	space(AS_PROGRAM).cache(m_program);
	space(AS_PROGRAM).cache(m_fetch);
	set_icountptr(m_icount);

	if (m_enable_drc && allow_drc())
	{
		drc_start();
		m_drc_collect_stats = machine().options().verbose();
	}

	state_add(STATE_GENPC, "GENPC", m_core.pc).mask(0xffff'fffc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_core.pc).mask(0xffff'fffc).noshow();
	state_add(32, "PC", m_core.pc).mask(0xffff'fffc);

	for (int i = 0; i < 32; i++)
		state_add(i, string_format("r%d", i), m_core.r[i]);

	for (int i = 0; i < 32; i++)
		state_add(100 + i, string_format("x%d", i), m_core.x[i]);

	for (int i = 0; i < 64; i++)
	{
		state_add(36 + i, string_format("cr%d", i), m_core.cr[i]);
		state_add(140 + i, string_format("fcr%d", i), m_core.fcr[i]);
	}

	save_item(NAME(m_core.r));
	save_item(NAME(m_core.x));
	save_item(NAME(m_core.cr));
	save_item(NAME(m_core.fcr));
	save_item(NAME(m_core.pc));
	save_item(NAME(m_core.halted));
	save_item(NAME(m_core.icount));
	save_item(NAME(m_core.pending_branch));
	save_item(NAME(m_core.pending_target));
	save_item(NAME(m_core.batc_addr));
	save_item(NAME(m_core.batc_entry));

	machine().save().register_postload(save_prepost_delegate(FUNC(mc88110_device::postload), this));
}

void mc88110_device::device_reset()
{
	m_core.reset(0);
}

void mc88110_device::device_stop()
{
	if (!m_drc_collect_stats)
		return;

	osd_printf_verbose("%s: MC88110 DRC stats: translated=%" PRIu64 " interpreted=%" PRIu64 " eligible_fallback=%" PRIu64 "\n",
			tag(), m_drc_stats.translated, m_drc_stats.interpreted, m_drc_stats.eligible_fallback);
	osd_printf_verbose("%s: MC88110 DRC stats: blocks=%" PRIu64 " misses_or_mismatches=%" PRIu64 " cache_flushes=%" PRIu64 "\n",
			tag(), m_drc_stats.blocks, m_drc_stats.misses, m_drc_stats.cache_flushes);
	for (u32 length = 1; length <= DRC_MAX_SEQUENCE; length++)
		if (m_drc_stats.block_lengths[length])
			osd_printf_verbose("%s: MC88110 DRC block length %u: %" PRIu64 "\n", tag(), length, m_drc_stats.block_lengths[length]);
	for (u32 op = 0; op < 64; op++)
		if (m_drc_stats.fallback_opcodes[op])
			osd_printf_verbose("%s: MC88110 DRC interpreted primary opcode %02x: %" PRIu64 "\n", tag(), op, m_drc_stats.fallback_opcodes[op]);
	for (u32 op = 0; op < 2048; op++)
		if (m_drc_stats.fallback_register_opcodes[op])
			osd_printf_verbose("%s: MC88110 DRC interpreted 3d subopcode %03x: %" PRIu64 "\n", tag(), op, m_drc_stats.fallback_register_opcodes[op]);
}

void mc88110_device::drc_start()
{
	m_drc_cache.allocate_cache(mconfig().options().drc_rwx());
	m_drc_state = m_drc_cache.alloc_near<drc_state>();
	if (!m_drc_state)
		fatalerror("%s: unable to allocate MC88110 DRC state\n", tag());

	m_drcuml = std::make_unique<drcuml_state>(*this, m_drc_cache, 0, 1, 32, 2, DRC_MAX_SEQUENCE * 4);
	m_drc_entry = m_drcuml->handle_alloc("entry");
	m_drc_missing = m_drcuml->handle_alloc("missing_code");
	drc_flush();
}

void mc88110_device::drc_flush()
{
	m_drcuml->reset();
	m_drc_blocks.clear();
	try
	{
		drcuml_block &block = m_drcuml->begin_block(5);
		UML_HANDLE(block, *m_drc_entry);
		UML_HASHJMP(block, 0, uml::mem(&m_drc_state->pc), *m_drc_missing);
		UML_HANDLE(block, *m_drc_missing);
		UML_MOV(block, uml::mem(&m_drc_state->first_fetched), 0);
		UML_EXIT(block, DRC_EXIT_MISSING_CODE);
		block.end();
	}
	catch (drcuml_block::abort_compilation &)
	{
		fatalerror("%s: unable to generate MC88110 DRC entry code\n", tag());
	}
}

void mc88110_device::drc_compile()
{
	drc_block const source = [this]
	{
		drc_block result{ this, m_core.pc, m_drc_state->count, {} };
		std::copy_n(m_drc_state->opcode, result.count, result.opcode);
		return result;
	}();
	for (bool retried = false; ; retried = true)
	{
		try
		{
			drc_block &description = m_drc_blocks.insert_or_assign(source.pc, source).first->second;
			drcuml_block &block = m_drcuml->begin_block(2048);
			UML_HASH(block, 0, source.pc);
			UML_CALLC(block, &mc88110_device::drc_validate, &description);
			UML_CMP(block, uml::mem(&m_drc_state->validation), DRC_EXIT_EXECUTED);
			UML_JMPc(block, COND_E, 0);
			UML_EXIT(block, uml::mem(&m_drc_state->validation));
			UML_LABEL(block, 0);
			for (u32 i = 0; i < source.count; i++)
			{
				u32 const inst = source.opcode[i];
				u32 const op = inst >> 26;
				u32 const rd = (inst >> 21) & 31;
				u32 const rs1 = (inst >> 16) & 31;
				u32 const rs2 = inst & 31;
				u32 const imm = inst & 0xffff;
				u32 const simm = u32(s32(s16(imm)));

				if (decode_memory_operation(inst) != memory_operation::unsupported)
				{
					UML_MOV(block, uml::mem(&m_drc_state->count), source.count);
					UML_MOV(block, uml::mem(&m_drc_state->opcode[source.count - 1]), inst);
					UML_CALLC(block, &mc88110_device::drc_memory, this);
				}
				else if (drc_trap_operation(inst))
				{
					UML_MOV(block, uml::mem(&m_drc_state->count), source.count);
					UML_MOV(block, uml::mem(&m_drc_state->opcode[source.count - 1]), inst);
					UML_CALLC(block, &mc88110_device::drc_trap, this);
				}
				else if (drc_signed_divide_operation(inst))
				{
					UML_MOV(block, uml::mem(&m_drc_state->integer_instruction), inst);
					UML_CALLC(block, &mc88110_device::drc_signed_divide, this);
				}
				else if (decode_graphics_operation(inst) != graphics_operation::unsupported)
				{
					graphics_operation const operation = decode_graphics_operation(inst);
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					uml::parameter const operand = uml::mem(&m_drc_state->operand);
					uml::parameter const predicate = uml::mem(&m_drc_state->predicate);
					uml::parameter const wide = uml::mem(&m_drc_state->wide);
					uml::parameter const wide_operand = uml::mem(&m_drc_state->wide_operand);
					uml::parameter const wide_temp = uml::mem(&m_drc_state->wide_temp);
					if (operation == graphics_operation::packed_arithmetic)
					{
						UML_MOV(block, uml::mem(&m_drc_state->integer_instruction), inst);
						UML_CALLC(block, &mc88110_device::drc_graphics_packed, this);
					}
					else if (operation == graphics_operation::compare)
					{
						if (rd)
						{
							UML_LOAD(block, temp, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
							UML_LOAD(block, operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
							generate_compare(block, temp, operand, operand, predicate);
							UML_STORE(block, &m_core.r[rd], 0, temp, SIZE_DWORD, SCALE_x1);
						}
					}
					else
					{
						bool const unpack = operation == graphics_operation::unpack4 ||
								operation == graphics_operation::unpack8 || operation == graphics_operation::unpack16;
						UML_DLOAD(block, wide, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
						if (unpack)
						{
							u32 const bits = operation == graphics_operation::unpack4 ? 4 : operation == graphics_operation::unpack8 ? 8 : 16;
							UML_DMOV(block, wide_operand, wide);
							UML_DMOV(block, wide, 0);
							for (u32 field = 0; field < 32 / bits; field++)
							{
								UML_DSHR(block, wide_temp, wide_operand, field * bits);
								UML_DAND(block, wide_temp, wide_temp, (u64(1) << bits) - 1);
								UML_DSHL(block, wide_temp, wide_temp, field * 2 * bits);
								UML_DOR(block, wide, wide, wide_temp);
							}
						}
						else
						{
							UML_DSHL(block, wide, wide, 32);
							UML_DLOAD(block, wide_operand, &m_core.r[(rs1 + 1) & 31], 0, SIZE_DWORD, SCALE_x1);
							UML_DOR(block, wide, wide, wide_operand);
							if (operation == graphics_operation::multiply)
							{
								UML_DLOAD(block, wide_operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
								UML_DMULULW(block, wide, wide, wide_operand);
							}
							else if (operation == graphics_operation::rotate_immediate)
								UML_DROL(block, wide, wide, (inst >> 5) & 63);
							else if (operation == graphics_operation::rotate_register)
							{
								UML_DLOAD(block, wide_operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
								UML_DROL(block, wide, wide, wide_operand);
							}
							else
							{
								u32 const result_bits = operation == graphics_operation::pack8 ? 8 : operation == graphics_operation::pack16 ? 16 : 32;
								u32 const type = (inst >> 5) & 3;
								u32 const field_bits = type == 1 ? 8 : type == 2 ? 16 : 32;
								u32 const fields = 64 / field_bits;
								u32 const bits_per_field = result_bits / fields;
								UML_DSHL(block, wide, wide, result_bits);
								UML_DLOAD(block, wide_operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
								UML_DSHL(block, wide_operand, wide_operand, 32);
								UML_DLOAD(block, wide_temp, &m_core.r[(rs2 + 1) & 31], 0, SIZE_DWORD, SCALE_x1);
								UML_DOR(block, wide_operand, wide_operand, wide_temp);
								for (u32 field = 0; field < fields; field++)
								{
									UML_DSHR(block, wide_temp, wide_operand, field * field_bits + field_bits - bits_per_field);
									UML_DAND(block, wide_temp, wide_temp, (u64(1) << bits_per_field) - 1);
									UML_DSHL(block, wide_temp, wide_temp, field * bits_per_field);
									UML_DOR(block, wide, wide, wide_temp);
								}
							}
						}
						if (rd)
						{
							UML_DSHR(block, wide_temp, wide, 32);
							UML_DSTORE(block, &m_core.r[rd], 0, wide_temp, SIZE_DWORD, SCALE_x1);
						}
						if ((rd + 1) & 31)
							UML_DSTORE(block, &m_core.r[(rd + 1) & 31], 0, wide, SIZE_DWORD, SCALE_x1);
					}
				}
				else if (decode_control_operation(inst) != control_operation::unsupported)
				{
					control_operation const operation = decode_control_operation(inst);
					u32 const index = (inst >> 5) & 63;
					bool const floating = operation == control_operation::load_float ||
							operation == control_operation::store_float || operation == control_operation::exchange_float;
					bool const load = operation == control_operation::load || operation == control_operation::load_float;
					bool const exchange = operation == control_operation::exchange || operation == control_operation::exchange_float;
					u32 *const control = floating ? &m_core.fcr[index] : &m_core.cr[index];
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					uml::parameter const operand = uml::mem(&m_drc_state->operand);
					if (load || exchange)
						UML_LOAD(block, temp, control, 0, SIZE_DWORD, SCALE_x1);
					if (!load)
					{
						UML_LOAD(block, operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						if (floating || index)
							UML_STORE(block, control, 0, operand, SIZE_DWORD, SCALE_x1);
						if (!floating && index == 46)
							UML_CALLC(block, &mc88110_device::drc_rebuild_batc, this);
					}
					if ((load || exchange) && rd)
						UML_STORE(block, &m_core.r[rd], 0, temp, SIZE_DWORD, SCALE_x1);
				}
				else if (decode_floating_operation(inst) != floating_operation::unsupported)
				{
					floating_operation const operation = decode_floating_operation(inst);
					if (operation == floating_operation::to_integer)
					{
						UML_MOV(block, uml::mem(&m_drc_state->float_instruction), inst);
						UML_CALLC(block, &mc88110_device::drc_float_integer, this);
					}
					else if (operation == floating_operation::move)
					{
						u32 const move_opcode = inst & 0xfc00ffe0U;
						uml::parameter const temp = uml::mem(&m_drc_state->temp);
						uml::parameter const wide = uml::mem(&m_drc_state->wide);
						uml::parameter const wide_operand = uml::mem(&m_drc_state->wide_operand);
						if (move_opcode == 0x84004200U && rd)
						{
							UML_LOAD(block, temp, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
							UML_FSCOPYI(block, uml::F0, temp);
							UML_FDFRFLT(block, uml::F0, uml::F0, SIZE_DWORD);
							UML_FDSTORE(block, &m_core.x[rd], 0, uml::F0);
						}
						else if (move_opcode == 0x84004280U && rd)
						{
							UML_DLOAD(block, wide, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
							UML_DSHL(block, wide, wide, 32);
							UML_DLOAD(block, wide_operand, &m_core.r[(rs2 + 1) & 31], 0, SIZE_DWORD, SCALE_x1);
							UML_DOR(block, wide, wide, wide_operand);
							UML_FDCOPYI(block, uml::F0, wide);
							UML_FDSTORE(block, &m_core.x[rd], 0, uml::F0);
						}
						else if (move_opcode == 0x8400c000U)
						{
							UML_FDLOAD(block, uml::F0, &m_core.x[rs2], 0);
							UML_FSFRFLT(block, uml::F0, uml::F0, SIZE_QWORD);
							UML_ICOPYFS(block, temp, uml::F0);
							if (rd)
								UML_STORE(block, &m_core.r[rd], 0, temp, SIZE_DWORD, SCALE_x1);
						}
						else if (move_opcode == 0x8400c080U)
						{
							UML_FDLOAD(block, uml::F0, &m_core.x[rs2], 0);
							UML_ICOPYFD(block, wide, uml::F0);
							if ((rd + 1) & 31)
								UML_DSTORE(block, &m_core.r[(rd + 1) & 31], 0, wide, SIZE_DWORD, SCALE_x1);
							if (rd)
							{
								UML_DSHR(block, wide, wide, 32);
								UML_DSTORE(block, &m_core.r[rd], 0, wide, SIZE_DWORD, SCALE_x1);
							}
						}
						else if (move_opcode == 0x8400c300U && rd)
						{
							UML_FDLOAD(block, uml::F0, &m_core.x[rs2], 0);
							UML_FDSTORE(block, &m_core.x[rd], 0, uml::F0);
						}
					}
					else
					{
						uml::parameter const temp = uml::mem(&m_drc_state->temp);
						uml::parameter const operand = uml::mem(&m_drc_state->operand);
						uml::parameter const predicate = uml::mem(&m_drc_state->predicate);
						uml::parameter const wide = uml::mem(&m_drc_state->wide);
						uml::parameter const wide_operand = uml::mem(&m_drc_state->wide_operand);
						bool const xrf = bool(inst & 0x8000);
						if (operation == floating_operation::from_integer || operation == floating_operation::from_integer_extended)
						{
							UML_LOAD(block, temp, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
							UML_FDFRINT(block, uml::F0, temp, SIZE_DWORD);
						}
						else
						{
							if (operation != floating_operation::convert && operation != floating_operation::square_root)
								generate_float_load(block, m_core, rs1, (inst >> 9) & 3, xrf, uml::F0, temp, wide, wide_operand);
							generate_float_load(block, m_core, rs2, (inst >> 7) & 3, xrf, uml::F1, temp, wide, wide_operand);
						}
						switch (operation)
						{
						case floating_operation::add: UML_FDADD(block, uml::F0, uml::F0, uml::F1); break;
						case floating_operation::subtract: UML_FDSUB(block, uml::F0, uml::F0, uml::F1); break;
						case floating_operation::multiply: UML_FDMUL(block, uml::F0, uml::F0, uml::F1); break;
						case floating_operation::divide: UML_FDDIV(block, uml::F0, uml::F0, uml::F1); break;
						case floating_operation::square_root: UML_FDSQRT(block, uml::F0, uml::F1); break;
						case floating_operation::convert: UML_FDMOV(block, uml::F0, uml::F1); break;
						case floating_operation::from_integer:
						case floating_operation::from_integer_extended: break;
						case floating_operation::compare:
							generate_float_compare(block, temp, operand, predicate, 6 * DRC_MAX_SEQUENCE + 1 + 2 * i);
							if (rd)
								UML_STORE(block, &m_core.r[rd], 0, temp, SIZE_DWORD, SCALE_x1);
							break;
						default: fatalerror("%s: unsupported MC88110 DRC floating opcode %08x\n", tag(), inst);
						}
						if (operation == floating_operation::from_integer_extended)
						{
							if (rd)
								UML_FDSTORE(block, &m_core.x[rd], 0, uml::F0);
						}
						else if (operation != floating_operation::compare)
						{
							bool const destination_xrf = operation == floating_operation::from_integer ? ((inst >> 5) & 3) == 2 : xrf;
							generate_float_store(block, m_core, rd, (inst >> 5) & 3, destination_xrf, uml::F0, temp, wide);
						}
					}
				}
				else if (drc_carry_operation(inst))
				{
					u32 const mode = (inst >> 8) & 7;
					bool const subtract = mode >= 5;
					bool const carry_in = mode == 2 || mode == 3 || mode == 6 || mode == 7;
					bool const carry_out = mode == 1 || mode == 3 || mode == 5 || mode == 7;
					uml::parameter const operand = uml::mem(&m_drc_state->operand);
					uml::parameter const predicate = uml::mem(&m_drc_state->predicate);
					uml::parameter const wide = uml::mem(&m_drc_state->wide);
					uml::parameter const wide_operand = uml::mem(&m_drc_state->wide_operand);
					UML_DLOAD(block, wide, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
					UML_LOAD(block, operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
					if (subtract)
						UML_XOR(block, operand, operand, 0xffffffffU);
					UML_DLOAD(block, wide_operand, &m_drc_state->operand, 0, SIZE_DWORD, SCALE_x1);
					UML_DADD(block, wide, wide, wide_operand);
					if (carry_in)
					{
						UML_LOAD(block, predicate, &m_core.cr[1], 0, SIZE_DWORD, SCALE_x1);
						UML_SHR(block, predicate, predicate, 28);
						UML_AND(block, predicate, predicate, 1);
						UML_DLOAD(block, wide_operand, &m_drc_state->predicate, 0, SIZE_DWORD, SCALE_x1);
						UML_DADD(block, wide, wide, wide_operand);
					}
					else if (subtract)
						UML_DADD(block, wide, wide, 1);
					if (rd)
						UML_DSTORE(block, &m_core.r[rd], 0, wide, SIZE_DWORD, SCALE_x1);
					if (carry_out)
					{
						UML_DSHR(block, wide, wide, 32);
						UML_DSTORE(block, &m_drc_state->predicate, 0, wide, SIZE_DWORD, SCALE_x1);
						UML_SHL(block, predicate, predicate, 28);
						UML_LOAD(block, operand, &m_core.cr[1], 0, SIZE_DWORD, SCALE_x1);
						UML_AND(block, operand, operand, 0xefffffffU);
						UML_OR(block, operand, operand, predicate);
						UML_STORE(block, &m_core.cr[1], 0, operand, SIZE_DWORD, SCALE_x1);
					}
				}
				else if (drc_wide_integer_operation(inst))
				{
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					uml::parameter const operand = uml::mem(&m_drc_state->operand);
					uml::parameter const predicate = uml::mem(&m_drc_state->predicate);
					uml::parameter const wide = uml::mem(&m_drc_state->wide);
					uml::parameter const wide_operand = uml::mem(&m_drc_state->wide_operand);
					if ((inst & 0xfc00ffe0U) == 0xf4006d00U)
					{
						UML_LOAD(block, temp, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
						UML_LOAD(block, operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						UML_MULU(block, temp, predicate, temp, operand);
						if (rd)
							UML_STORE(block, &m_core.r[rd], 0, predicate, SIZE_DWORD, SCALE_x1);
						if ((rd + 1) & 31)
							UML_STORE(block, &m_core.r[(rd + 1) & 31], 0, temp, SIZE_DWORD, SCALE_x1);
					}
					else
					{
						UML_DLOAD(block, wide, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
						UML_DSHL(block, wide, wide, 32);
						UML_DLOAD(block, wide_operand, &m_core.r[(rs1 + 1) & 31], 0, SIZE_DWORD, SCALE_x1);
						UML_DOR(block, wide, wide, wide_operand);
						UML_DLOAD(block, wide_operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						UML_DCMP(block, wide_operand, 0);
						UML_JMPc(block, COND_NE, 4 * DRC_MAX_SEQUENCE + 1 + 2 * i);
						UML_DMOV(block, wide, 0);
						UML_JMP(block, 4 * DRC_MAX_SEQUENCE + 2 + 2 * i);
						UML_LABEL(block, 4 * DRC_MAX_SEQUENCE + 1 + 2 * i);
						UML_DDIVU(block, wide, wide, wide, wide_operand);
						UML_LABEL(block, 4 * DRC_MAX_SEQUENCE + 2 + 2 * i);
						if ((rd + 1) & 31)
							UML_DSTORE(block, &m_core.r[(rd + 1) & 31], 0, wide, SIZE_DWORD, SCALE_x1);
						if (rd)
						{
							UML_DSHR(block, wide, wide, 32);
							UML_DSTORE(block, &m_core.r[rd], 0, wide, SIZE_DWORD, SCALE_x1);
						}
					}
				}
				else if (op >= 0x34 && op <= 0x37)
				{
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					UML_LOAD(block, temp, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
					UML_TEST(block, temp, u32(1) << rd);
					if (op & 2)
						UML_SETc(block, COND_NZ, uml::mem(&m_drc_state->branch_taken));
					else
						UML_SETc(block, COND_Z, uml::mem(&m_drc_state->branch_taken));
				}
				else if (op == 0x3a || op == 0x3b)
				{
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					uml::parameter const operand = uml::mem(&m_drc_state->operand);
					uml::parameter const predicate = uml::mem(&m_drc_state->predicate);
					uml::parameter const taken = uml::mem(&m_drc_state->branch_taken);
					UML_LOAD(block, temp, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
					UML_MOV(block, taken, 0);
					if (rd & 1)
					{
						UML_CMP(block, temp, 0);
						UML_SETc(block, COND_G, operand);
						UML_OR(block, taken, taken, operand);
					}
					if (rd & 2)
					{
						UML_CMP(block, temp, 0);
						UML_SETc(block, COND_E, operand);
						UML_OR(block, taken, taken, operand);
					}
					if (rd & 4)
					{
						UML_CMP(block, temp, 0);
						UML_SETc(block, COND_L, operand);
						UML_CMP(block, temp, 0x80000000U);
						UML_SETc(block, COND_NE, predicate);
						UML_AND(block, operand, operand, predicate);
						UML_OR(block, taken, taken, operand);
					}
					if (rd & 8)
					{
						UML_CMP(block, temp, 0x80000000U);
						UML_SETc(block, COND_E, operand);
						UML_OR(block, taken, taken, operand);
					}
				}
				else if (drc_branch(inst))
				{
					UML_MOV(block, uml::mem(&m_drc_state->branch_taken), 1);
					if (inst == 0xf400fc00U)
					{
						UML_LOAD(block, uml::mem(&m_drc_state->temp), &m_core.cr[2], 0, SIZE_DWORD, SCALE_x1);
						UML_STORE(block, &m_core.cr[1], 0, uml::mem(&m_drc_state->temp), SIZE_DWORD, SCALE_x1);
						UML_LOAD(block, uml::mem(&m_drc_state->branch_target), &m_core.cr[4], 0, SIZE_DWORD, SCALE_x1);
						UML_AND(block, uml::mem(&m_drc_state->branch_target), uml::mem(&m_drc_state->branch_target), 0xfffffffcU);
					}
					else if (op == 0x3d)
					{
						UML_LOAD(block, uml::mem(&m_drc_state->branch_target), &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						UML_AND(block, uml::mem(&m_drc_state->branch_target), uml::mem(&m_drc_state->branch_target), 0xfffffffcU);
					}
				}
				else if (rd)
				{
					// Avoid register-output expansion in the portable DRC backend.
					uml::parameter const temp = uml::mem(&m_drc_state->temp);
					UML_LOAD(block, temp, &m_core.r[rs1], 0, SIZE_DWORD, SCALE_x1);
					bitfield_operation const bitfield = decode_bitfield_operation(inst);
					if (bitfield != bitfield_operation::unsupported)
					{
						uml::parameter const mask = uml::mem(&m_drc_state->operand);
						uml::parameter const width = uml::mem(&m_drc_state->predicate);
						uml::parameter const offset = uml::mem(&m_drc_state->branch_target);
						if (op == 0x3d)
							UML_LOAD(block, mask, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						else
							UML_MOV(block, mask, inst & 0x3ff);
						UML_AND(block, offset, mask, 31);
						UML_SHR(block, width, mask, 5);
						UML_AND(block, width, width, 31);
						UML_SHL(block, mask, 1, width);
						UML_SUB(block, mask, mask, 1);
						UML_CMP(block, width, 0);
						UML_JMPc(block, COND_NE, DRC_MAX_SEQUENCE + 1 + i);
						UML_MOV(block, mask, 0xffffffffU);
						UML_LABEL(block, DRC_MAX_SEQUENCE + 1 + i);
						switch (bitfield)
						{
						case bitfield_operation::clear:
							UML_SHL(block, mask, mask, offset);
							UML_XOR(block, mask, mask, 0xffffffffU);
							UML_AND(block, temp, temp, mask);
							break;
						case bitfield_operation::set:
							UML_SHL(block, mask, mask, offset);
							UML_OR(block, temp, temp, mask);
							break;
						case bitfield_operation::extract:
							UML_SAR(block, temp, temp, offset);
							UML_SUB(block, width, 32, width);
							UML_SHL(block, temp, temp, width);
							UML_SAR(block, temp, temp, width);
							break;
						case bitfield_operation::extract_unsigned:
							UML_SHR(block, temp, temp, offset);
							UML_AND(block, temp, temp, mask);
							break;
						case bitfield_operation::make:
							UML_AND(block, temp, temp, mask);
							UML_SHL(block, temp, temp, offset);
							break;
						case bitfield_operation::rotate:
							UML_ROR(block, temp, temp, offset);
							break;
						default: fatalerror("%s: unsupported MC88110 DRC bitfield opcode %08x\n", tag(), inst);
						}
					}
					else if (op == 0x3d)
					{
						uml::parameter const operand = uml::mem(&m_drc_state->operand);
						UML_LOAD(block, operand, &m_core.r[rs2], 0, SIZE_DWORD, SCALE_x1);
						switch (decode_register_operation(inst))
						{
						case register_operation::and_op: UML_AND(block, temp, temp, operand); break;
						case register_operation::and_complement:
							UML_XOR(block, operand, operand, 0xffffffffU);
							UML_AND(block, temp, temp, operand);
							break;
						case register_operation::xor_op: UML_XOR(block, temp, temp, operand); break;
						case register_operation::xor_complement:
							UML_XOR(block, operand, operand, 0xffffffffU);
							UML_XOR(block, temp, temp, operand);
							break;
						case register_operation::or_op: UML_OR(block, temp, temp, operand); break;
						case register_operation::or_complement:
							UML_XOR(block, operand, operand, 0xffffffffU);
							UML_OR(block, temp, temp, operand);
							break;
						case register_operation::add: UML_ADD(block, temp, temp, operand); break;
						case register_operation::sub: UML_SUB(block, temp, temp, operand); break;
						case register_operation::multiply: UML_MULULW(block, temp, temp, operand); break;
						case register_operation::divide_unsigned:
							UML_CMP(block, operand, 0);
							UML_JMPc(block, COND_NE, 2 * DRC_MAX_SEQUENCE + 1 + 2 * i);
							UML_MOV(block, temp, 0);
							UML_JMP(block, 2 * DRC_MAX_SEQUENCE + 2 + 2 * i);
							UML_LABEL(block, 2 * DRC_MAX_SEQUENCE + 1 + 2 * i);
							UML_DIVU(block, temp, temp, temp, operand);
							UML_LABEL(block, 2 * DRC_MAX_SEQUENCE + 2 + 2 * i);
							break;
						case register_operation::find_first_one:
						case register_operation::find_first_zero:
							if (decode_register_operation(inst) == register_operation::find_first_zero)
								UML_XOR(block, operand, operand, 0xffffffffU);
							UML_LZCNT(block, temp, operand);
							UML_CMP(block, temp, 32);
							UML_JMPc(block, COND_E, 2 * DRC_MAX_SEQUENCE + 1 + 2 * i);
							UML_SUB(block, temp, 31, temp);
							UML_LABEL(block, 2 * DRC_MAX_SEQUENCE + 1 + 2 * i);
							break;
						case register_operation::lda_half:
							UML_SHL(block, operand, operand, 1);
							UML_ADD(block, temp, temp, operand);
							break;
						case register_operation::lda_word:
							UML_SHL(block, operand, operand, 2);
							UML_ADD(block, temp, temp, operand);
							break;
						case register_operation::lda_double:
							UML_SHL(block, operand, operand, 3);
							UML_ADD(block, temp, temp, operand);
							break;
						case register_operation::lda_extended:
							UML_SHL(block, operand, operand, 4);
							UML_ADD(block, temp, temp, operand);
							break;
						case register_operation::compare:
							generate_compare(block, temp, operand, operand, uml::mem(&m_drc_state->predicate));
							break;
						default: fatalerror("%s: unsupported MC88110 DRC opcode %08x\n", tag(), inst);
						}
					}
					else
					{
						switch (op)
						{
						case 0x10: UML_AND(block, temp, temp, 0xffff0000U | imm); break;
						case 0x11: UML_AND(block, temp, temp, (imm << 16) | 0xffffU); break;
						case 0x12: UML_AND(block, temp, temp, imm); break;
						case 0x13: UML_AND(block, temp, temp, imm << 16); break;
						case 0x14: UML_XOR(block, temp, temp, imm); break;
						case 0x15: UML_XOR(block, temp, temp, imm << 16); break;
						case 0x16: UML_OR(block, temp, temp, imm); break;
						case 0x17: UML_OR(block, temp, temp, imm << 16); break;
						case 0x18: UML_ADD(block, temp, temp, imm); break;
						case 0x19: UML_SUB(block, temp, temp, imm); break;
						case 0x1a:
							if (imm)
								UML_DIVU(block, temp, temp, temp, imm);
							else
								UML_MOV(block, temp, 0);
							break;
						case 0x1b: UML_MULULW(block, temp, temp, imm); break;
						case 0x1c: UML_ADD(block, temp, temp, simm); break;
						case 0x1d: UML_SUB(block, temp, temp, simm); break;
						case 0x1f:
							generate_compare(block, temp, simm, uml::mem(&m_drc_state->operand), uml::mem(&m_drc_state->predicate));
							break;
						default: fatalerror("%s: unsupported MC88110 DRC opcode %08x\n", tag(), inst);
						}
					}
					UML_STORE(block, &m_core.r[rd], 0, temp, SIZE_DWORD, SCALE_x1);
				}
				if (!i && source.count > 1)
					UML_STORE(block, &m_core.r[0], 0, 0, SIZE_DWORD, SCALE_x1);
			}
			u32 const last_inst = source.opcode[source.count - 1];
			if (decode_memory_operation(last_inst) == memory_operation::unsupported && !drc_trap_operation(last_inst))
			{
				u32 const next_pc = source.pc + source.count * 4;
				UML_MOV(block, uml::mem(&m_drc_state->pc), next_pc);
				UML_STORE(block, &m_core.r[0], 0, 0, SIZE_DWORD, SCALE_x1);
				if (drc_branch(last_inst))
				{
					u32 const op = last_inst >> 26;
					u32 const branch_pc = source.pc + (source.count - 1) * 4;
					bool const is_jump = op == 0x3d;
					bool const is_rte = last_inst == 0xf400fc00U;
					bool const delayed = !is_rte && (is_jump ? bool(last_inst & 0x400) : bool(op & 1));
					bool const link = !is_rte && (is_jump ? bool(last_inst & 0x800) : (op == 0x32 || op == 0x33));
					u32 const target = op <= 0x33 ? branch_pc + u32(s32(last_inst << 6) >> 4) :
							branch_pc + u32(s32(s16(last_inst)) * 4);
					uml::code_label const not_taken = 8 * DRC_MAX_SEQUENCE + 1;
					UML_CMP(block, uml::mem(&m_drc_state->branch_taken), 0);
					UML_JMPc(block, COND_E, not_taken);
					if (link)
						UML_STORE(block, &m_core.r[1], 0, branch_pc + (delayed ? 8 : 4), SIZE_DWORD, SCALE_x1);
					if (delayed)
					{
						UML_STORE(block, &m_core.pending_branch, 0, 1, SIZE_BYTE, SCALE_x1);
						if (is_jump)
							UML_STORE(block, &m_core.pending_target, 0, uml::mem(&m_drc_state->branch_target), SIZE_DWORD, SCALE_x1);
						else
							UML_STORE(block, &m_core.pending_target, 0, target, SIZE_DWORD, SCALE_x1);
					}
					else
					{
						if (is_jump)
							UML_MOV(block, uml::mem(&m_drc_state->pc), uml::mem(&m_drc_state->branch_target));
						else
							UML_MOV(block, uml::mem(&m_drc_state->pc), target);
					}
					UML_LABEL(block, not_taken);
				}
				UML_STORE(block, &m_core.pc, 0, uml::mem(&m_drc_state->pc), SIZE_DWORD, SCALE_x1);
				UML_DLOAD(block, uml::mem(&m_drc_state->wide), &m_core.icount, 0, SIZE_QWORD, SCALE_x1);
				UML_DADD(block, uml::mem(&m_drc_state->wide), uml::mem(&m_drc_state->wide), source.count);
				UML_DSTORE(block, &m_core.icount, 0, uml::mem(&m_drc_state->wide), SIZE_QWORD, SCALE_x1);
				UML_LOAD(block, uml::mem(&m_drc_state->temp), &m_icount, 0, SIZE_DWORD, SCALE_x1);
				UML_SUB(block, uml::mem(&m_drc_state->temp), uml::mem(&m_drc_state->temp), source.count);
				UML_STORE(block, &m_icount, 0, uml::mem(&m_drc_state->temp), SIZE_DWORD, SCALE_x1);
			}
			else
				UML_LOAD(block, uml::mem(&m_drc_state->pc), &m_core.pc, 0, SIZE_DWORD, SCALE_x1);
			if (m_drc_collect_stats)
			{
				auto const increment = [&] (u64 &value, u32 amount)
				{
					UML_DLOAD(block, uml::mem(&m_drc_state->wide), &value, 0, SIZE_QWORD, SCALE_x1);
					UML_DADD(block, uml::mem(&m_drc_state->wide), uml::mem(&m_drc_state->wide), amount);
					UML_DSTORE(block, &value, 0, uml::mem(&m_drc_state->wide), SIZE_QWORD, SCALE_x1);
				};
				increment(m_drc_stats.translated, source.count);
				increment(m_drc_stats.blocks, 1);
				increment(m_drc_stats.block_lengths[source.count], 1);
			}
			uml::code_label const cycles_remain = 8 * DRC_MAX_SEQUENCE + 2;
			uml::code_label const no_delay = 8 * DRC_MAX_SEQUENCE + 3;
			uml::code_label const not_halted = 8 * DRC_MAX_SEQUENCE + 4;
			UML_LOAD(block, uml::mem(&m_drc_state->temp), &m_icount, 0, SIZE_DWORD, SCALE_x1);
			UML_CMP(block, uml::mem(&m_drc_state->temp), 0);
			UML_JMPc(block, COND_G, cycles_remain);
			UML_EXIT(block, DRC_EXIT_EXECUTED);
			UML_LABEL(block, cycles_remain);
			UML_LOAD(block, uml::mem(&m_drc_state->temp), &m_core.pending_branch, 0, SIZE_BYTE, SCALE_x1);
			UML_CMP(block, uml::mem(&m_drc_state->temp), 0);
			UML_JMPc(block, COND_E, no_delay);
			UML_EXIT(block, DRC_EXIT_FALLBACK);
			UML_LABEL(block, no_delay);
			UML_LOAD(block, uml::mem(&m_drc_state->temp), &m_core.halted, 0, SIZE_BYTE, SCALE_x1);
			UML_CMP(block, uml::mem(&m_drc_state->temp), 0);
			UML_JMPc(block, COND_E, not_halted);
			UML_EXIT(block, DRC_EXIT_EXECUTED);
			UML_LABEL(block, not_halted);
			UML_HASHJMP(block, 0, uml::mem(&m_drc_state->pc), *m_drc_missing);
			block.end();
			return;
		}
		catch (drcuml_block::abort_compilation &)
		{
			if (retried)
				fatalerror("%s: unable to compile MC88110 instruction sequence\n", tag());
			if (m_drc_collect_stats)
				m_drc_stats.cache_flushes++;
			drc_flush();
		}
	}
}

void mc88110_device::drc_validate(void *param)
{
	auto const &description = *static_cast<drc_block const *>(param);
	mc88110_device &cpu = *description.cpu;
	drc_state &state = *cpu.m_drc_state;
	if (cpu.m_core.pc != description.pc || cpu.m_icount < s32(description.count) || cpu.m_core.halted || cpu.m_core.pending_branch ||
			cpu.m_core.trace || cpu.m_core.keep_hist || cpu.m_core.guard_hi)
	{
		state.validation = DRC_EXIT_FALLBACK;
		return;
	}

	if (!state.first_fetched || state.first_pc != description.pc)
		state.first_instruction = cpu.m_core.fetch_instruction(description.pc);
	state.first_pc = description.pc;
	state.first_fetched = 1;
	state.validation = DRC_EXIT_MISSING_CODE;
	for (u32 i = 0; i < description.count; i++)
	{
		u32 const address = description.pc + i * 4;
		if (cpu.fast[address >> 22])
			return;
		u32 const *const ptr = static_cast<u32 const *>(cpu.space(AS_PROGRAM).get_read_ptr(address));
		if (!ptr || *ptr != description.opcode[i] || (!i && *ptr != state.first_instruction))
			return;
	}
	state.validation = DRC_EXIT_EXECUTED;
	state.first_fetched = 0;
}

void mc88110_device::drc_float_integer(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	u32 const inst = cpu.m_drc_state->float_instruction;
	u32 const rd = (inst >> 21) & 31;
	u32 const rs2 = inst & 31;
	cpu.m_core.r[rd] = cpu.m_core.float_to_integer(rs2, (inst >> 7) & 3, bool(inst & 0x8000), (inst & 0x7800) == 0x5800);
	cpu.m_core.r[0] = 0;
}

void mc88110_device::drc_rebuild_batc(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	u32 const index = cpu.m_core.cr[45] & 7;
	cpu.m_core.batc_entry[index] = cpu.m_core.cr[46];
	cpu.m_core.rebuild_batc();
}

void mc88110_device::drc_signed_divide(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	u32 const inst = cpu.m_drc_state->integer_instruction;
	u32 const rd = (inst >> 21) & 31;
	u32 const rs1 = (inst >> 16) & 31;
	u32 const rhs = (inst >> 26) == 0x1e ? u32(s32(s16(inst))) : cpu.m_core.r[inst & 31];
	cpu.m_core.r[rd] = m88110_core::signed_divide(cpu.m_core.r[rs1], rhs);
	cpu.m_core.r[0] = 0;
}

void mc88110_device::drc_graphics_packed(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	cpu.m_core.packed_add_sub(cpu.m_drc_state->integer_instruction);
	cpu.m_core.r[0] = 0;
}

void mc88110_device::drc_trap(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	m88110_core &core = cpu.m_core;
	u32 const count = cpu.m_drc_state->count;
	u32 const inst = cpu.m_drc_state->opcode[count - 1];
	u32 const rd = (inst >> 21) & 31;
	u32 const source = core.r[(inst >> 16) & 31];
	u32 const bit_trap = inst & 0xfc00f800U;
	core.pc += count * 4;
	core.icount += count - 1;
	cpu.m_icount -= s32(count - 1);
	bool take;
	u32 vector;
	if (bit_trap == 0xf000d000U || bit_trap == 0xf000d800U)
	{
		bool const set = BIT(source, rd);
		take = bit_trap == 0xf000d800U ? set : !set;
		vector = inst & 0x1ff;
	}
	else if (bit_trap == 0xf000e800U)
	{
		s32 const value = s32(source);
		u32 const condition = value > 0 ? 1 : value == 0 ? 2 : source == 0x80000000U ? 8 : 4;
		take = bool(rd & condition);
		vector = inst & 0x1ff;
	}
	else
	{
		u32 const rhs = (inst >> 26) == 0x3e ? inst & 0xffff : core.r[inst & 31];
		take = source > rhs;
		vector = 5;
	}
	if (take)
		core.trap(vector);
	core.r[0] = 0;
	core.icount++;
	cpu.m_icount--;
}

void mc88110_device::drc_memory(void *param)
{
	auto &cpu = *static_cast<mc88110_device *>(param);
	m88110_core &core = cpu.m_core;
	u32 const count = cpu.m_drc_state->count;
	u32 const inst = cpu.m_drc_state->opcode[count - 1];
	memory_operation const operation = decode_memory_operation(inst);
	u32 const rd = (inst >> 21) & 31;
	u32 const rs1 = (inst >> 16) & 31;
	u32 const base = core.r[rs1];
	u32 const ipc = core.pc + (count - 1) * 4;

	// Account for earlier instructions before a device callback observes the CPU.
	core.pc = ipc + 4;
	core.icount += count - 1;
	cpu.m_icount -= s32(count - 1);

	u32 size;
	switch (operation)
	{
	case memory_operation::load_byte:
	case memory_operation::load_byte_unsigned:
	case memory_operation::exchange_byte:
	case memory_operation::store_byte: size = 1; break;
	case memory_operation::load_half:
	case memory_operation::load_half_unsigned:
	case memory_operation::store_half: size = 2; break;
	case memory_operation::load_word:
	case memory_operation::exchange_word:
	case memory_operation::store_word:
	case memory_operation::load_float:
	case memory_operation::store_float: size = 4; break;
	case memory_operation::load_double:
	case memory_operation::store_double:
	case memory_operation::load_float_double:
	case memory_operation::store_float_double: size = 8; break;
	case memory_operation::load_extended:
	case memory_operation::store_extended: size = 16; break;
	default: fatalerror("%s: unsupported MC88110 DRC memory opcode %08x\n", cpu.tag(), inst);
	}
	bool const register_address = (inst >> 26) == 0x3c || (inst >> 26) == 0x3d;
	u32 const offset = register_address
			? core.r[inst & 31] * ((inst & 0x200) ? size : 1)
			: u32(s32(s16(inst)));
	u32 const address = core.xlate(base + offset) & ~(size - 1U);
	auto const read_word = [&cpu] (u32 a)
	{
		u8 const *const p = cpu.fast[a >> 22];
		u32 const offset = a & 0x3fffffU;
		return p ? (u32(p[offset]) << 24) | (u32(p[offset + 1]) << 16) | (u32(p[offset + 2]) << 8) | p[offset + 3] : cpu.rd32(a);
	};
	auto const write_word = [&cpu] (u32 a, u32 v)
	{
		u8 *const p = cpu.fast[a >> 22];
		u32 const offset = a & 0x3fffffU;
		if (p)
		{
			p[offset] = u8(v >> 24);
			p[offset + 1] = u8(v >> 16);
			p[offset + 2] = u8(v >> 8);
			p[offset + 3] = u8(v);
		}
		else
			cpu.wr32(a, v);
	};
	if (operation == memory_operation::exchange_byte || operation == memory_operation::exchange_word)
	{
		u32 value;
		if (operation == memory_operation::exchange_byte)
		{
			u8 const *const read_fast = cpu.fast[address >> 22];
			u32 const index = address & 0x3fffffU;
			value = read_fast ? read_fast[index] : cpu.rd8(address);
			u8 *const write_fast = cpu.fast[address >> 22];
			if (write_fast)
				write_fast[index] = u8(core.r[rd]);
			else
				cpu.wr8(address, u8(core.r[rd]));
		}
		else
		{
			value = read_word(address);
			write_word(address, core.r[rd]);
		}
		core.r[rd] = value;
		core.r[0] = 0;
		core.icount++;
		cpu.m_icount--;
		return;
	}
	if (size >= 8)
	{
		bool const is_load = operation == memory_operation::load_double ||
				operation == memory_operation::load_float_double || operation == memory_operation::load_extended;
		if (is_load)
		{
			if (operation != memory_operation::load_extended || rd)
			{
				u32 const hi = read_word(address);
				u32 const lo = read_word(address + 4);
				if (operation != memory_operation::load_extended)
				{
					if (core.mem_hook)
						core.mem_hook(core.mem_user, ipc, address, hi, 4, false);
					if (core.mem_hook)
						core.mem_hook(core.mem_user, ipc, address + 4, lo, 4, false);
				}
				if (operation == memory_operation::load_double)
				{
					core.r[rd] = hi;
					core.r[(rd + 1) & 31] = lo;
				}
				else if (rd)
					core.x[rd] = std::bit_cast<double>((u64(hi) << 32) | lo);
			}
		}
		else
		{
			if (operation == memory_operation::store_double)
			{
				write_word(address, core.r[rd]);
				write_word(address + 4, core.r[(rd + 1) & 31]);
			}
			else
			{
				u64 const value = std::bit_cast<u64>(rd ? core.x[rd] : 0.0);
				write_word(address, u32(value >> 32));
				write_word(address + 4, u32(value));
				if (operation == memory_operation::store_extended)
				{
					write_word(address + 8, 0);
					write_word(address + 12, 0);
				}
			}
			if (operation != memory_operation::store_extended)
			{
				if (core.mem_hook)
					core.mem_hook(core.mem_user, ipc, address, read_word(address), 4, true);
				if (core.mem_hook)
					core.mem_hook(core.mem_user, ipc, address + 4, read_word(address + 4), 4, true);
			}
		}
		core.r[0] = 0;
		core.icount++;
		cpu.m_icount--;
		return;
	}
	if (operation == memory_operation::load_float)
	{
		u32 const value = read_word(address);
		if (core.mem_hook)
			core.mem_hook(core.mem_user, ipc, address, value, 4, false);
		if (rd)
			core.x[rd] = double(std::bit_cast<float>(value));
		core.r[0] = 0;
		core.icount++;
		cpu.m_icount--;
		return;
	}
	if (operation == memory_operation::store_float)
	{
		write_word(address, std::bit_cast<u32>(float(rd ? core.x[rd] : 0.0)));
		if (core.mem_hook)
			core.mem_hook(core.mem_user, ipc, address, std::bit_cast<u32>(float(rd ? core.x[rd] : 0.0)), 4, true);
		core.r[0] = 0;
		core.icount++;
		cpu.m_icount--;
		return;
	}
	u8 *const fast = cpu.fast[address >> 22];
	u32 const fast_offset = address & 0x3fffffU;
	u32 value;
	bool const write = operation == memory_operation::store_byte ||
			operation == memory_operation::store_half || operation == memory_operation::store_word;
	if (write)
	{
		value = core.r[rd];
		if (size == 1)
		{
			if (fast)
				fast[fast_offset] = u8(value);
			else
				cpu.wr8(address, u8(value));
		}
		else if (size == 2)
		{
			if (fast)
			{
				fast[fast_offset] = u8(value >> 8);
				fast[fast_offset + 1] = u8(value);
			}
			else
				cpu.wr16(address, u16(value));
		}
		else
		{
			if (fast)
			{
				fast[fast_offset] = u8(value >> 24);
				fast[fast_offset + 1] = u8(value >> 16);
				fast[fast_offset + 2] = u8(value >> 8);
				fast[fast_offset + 3] = u8(value);
			}
			else
				cpu.wr32(address, value);
		}
	}
	else
	{
		if (size == 1)
			value = fast ? fast[fast_offset] : cpu.rd8(address);
		else if (size == 2)
			value = fast ? (u32(fast[fast_offset]) << 8) | fast[fast_offset + 1] : cpu.rd16(address);
		else
			value = fast ? (u32(fast[fast_offset]) << 24) | (u32(fast[fast_offset + 1]) << 16) | (u32(fast[fast_offset + 2]) << 8) | fast[fast_offset + 3] : cpu.rd32(address);
		if (operation == memory_operation::load_byte)
			value = u32(s32(s8(value)));
		else if (operation == memory_operation::load_half)
			value = u32(s32(s16(value)));
		if (operation == memory_operation::load_word && core.mem_hook)
			core.mem_hook(core.mem_user, ipc, address, value, size, false);
		core.r[rd] = value;
	}
	if (core.mem_hook && operation != memory_operation::load_word)
	{
		u32 hook_address = address;
		if (write)
		{
			value = core.r[rd];
			if (size != 4)
			{
				u32 const hook_offset = register_address
						? core.r[inst & 31] * ((inst & 0x200) ? size : 1)
						: u32(s32(s16(inst)));
				hook_address = core.xlate(base + hook_offset) & ~(size - 1U);
				value &= size == 1 ? 0xff : 0xffff;
			}
		}
		core.mem_hook(core.mem_user, ipc, hook_address, value, size, write);
	}
	core.r[0] = 0;
	core.icount++;
	cpu.m_icount--;
}

template <bool CollectStats>
void mc88110_device::execute_run_drc()
{
	while (m_icount > 0 && !m_core.halted)
	{
		u32 first_inst = 0;
		bool fetched = false;
		if (!m_core.trace && !m_core.keep_hist && !m_core.guard_hi &&
				!m_core.pending_branch && !(m_core.pc & 3))
		{
			m_drc_state->pc = m_core.pc;
			int const result = m_drcuml->execute(*m_drc_entry);
			if (result == DRC_EXIT_EXECUTED)
				continue;
			if (result == DRC_EXIT_MISSING_CODE)
			{
				if constexpr (CollectStats)
					m_drc_stats.misses++;
				u32 const pc = m_core.pc;
				if (m_drc_state->first_fetched && m_drc_state->first_pc == pc)
					first_inst = m_drc_state->first_instruction;
				else
					first_inst = m_core.fetch_instruction(pc);
				m_drc_state->first_instruction = first_inst;
				m_drc_state->first_pc = pc;
				m_drc_state->first_fetched = 1;
				fetched = true;
				u32 count = 0;
				if (drc_eligible(first_inst))
				{
					while (count < DRC_MAX_SEQUENCE)
					{
						u32 const address = pc + count * 4;
						if (fast[address >> 22])
							break;
						u32 const *const ptr = static_cast<u32 const *>(space(AS_PROGRAM).get_read_ptr(address));
						if (!ptr)
							break;
						u32 const inst = *ptr;
						if ((!count && inst != first_inst) || (count && !drc_eligible(inst)))
							break;
						m_drc_state->opcode[count++] = inst;
						if (drc_branch(inst) || drc_trap_operation(inst) || decode_memory_operation(inst) != memory_operation::unsupported)
							break;
					}
				}
				if (count)
				{
					m_drc_state->count = count;
					drc_compile();
					continue;
				}
			}
			else if (result != DRC_EXIT_FALLBACK)
				fatalerror("%s: unexpected MC88110 DRC exit code %d\n", tag(), result);
		}
		u32 const pc = m_core.pc;
		if (!fetched)
		{
			if (m_drc_state->first_fetched && m_drc_state->first_pc == pc)
				first_inst = m_drc_state->first_instruction;
			else
				first_inst = m_core.fetch_instruction(pc);
		}
		m_drc_state->first_fetched = 0;
		if (!m_core.run_one_fetched(pc, first_inst))
			break;
		m_icount--;
		if constexpr (CollectStats)
		{
			u32 const first_op = first_inst >> 26;
			m_drc_stats.interpreted++;
			m_drc_stats.eligible_fallback += drc_eligible(first_inst);
			m_drc_stats.fallback_opcodes[first_op]++;
			if (first_op == 0x3d)
				m_drc_stats.fallback_register_opcodes[(first_inst >> 5) & 0x7ff]++;
		}
	}
}

void mc88110_device::execute_run()
{
	if (!debugger_enabled())
	{
		if (m_drcuml)
		{
			if (m_drc_collect_stats)
				execute_run_drc<true>();
			else
				execute_run_drc<false>();
		}
		else
			m_core.run_slice(m_icount);
	}
	else
	{
		while (m_icount > 0 && !m_core.halted)
		{
			debugger_instruction_hook(m_core.pc);
			if (!m_core.run(1))
				break;
			m_icount--;
		}
	}

	if (m_core.halted)
		m_icount = 0;
}

void mc88110_device::execute_set_input(int inputnum, int state)
{
	(void)inputnum;
	(void)state;
}

uint8_t mc88110_device::rd8(uint32_t pa)
{
	return m_program.read_byte(pa);
}

uint16_t mc88110_device::rd16(uint32_t pa)
{
	return m_program.read_word(pa);
}

uint32_t mc88110_device::rd32(uint32_t pa)
{
	return m_program.read_dword(pa);
}

uint32_t mc88110_device::fetch(uint32_t pa)
{
	return m_fetch.read_dword(pa);
}

void mc88110_device::trace_instruction(uint32_t pc, uint32_t inst, const char *name)
{
	logerror("%08x: %08x %s\n", pc, inst, name);
}

void mc88110_device::wr8(uint32_t pa, uint8_t v)
{
	m_program.write_byte(pa, v);
}

void mc88110_device::wr16(uint32_t pa, uint16_t v)
{
	m_program.write_word(pa, v);
}

void mc88110_device::wr32(uint32_t pa, uint32_t v)
{
	m_program.write_dword(pa, v);
}

void mc88110_device::postload()
{
	m_core.rebuild_batc();
}
