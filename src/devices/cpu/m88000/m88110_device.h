// license:GPL-2.0-only
// copyright-holders:OM3GAZX
/*
 *  Motorola MC88110 CPU device
 *
 *  The instruction interpreter is based on MallVR's SU2000 MC88110 interpreter.
 *  This MAME adapter schedules execution and exposes the core to MAME memory,
 *  debugger and save-state systems.
 */

#ifndef MAME_CPU_M88000_M88110_DEVICE_H
#define MAME_CPU_M88000_M88110_DEVICE_H

#pragma once

#include "cpu/drcuml.h"
#include "cpu/m88000/m88110_core.h"

#include <unordered_map>

class mc88110_device : public cpu_device, private m88110_bus
{
public:
	mc88110_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// Experimental DRC; the global DRC option must also be enabled.
	void set_drc_enabled(bool enabled) { assert(!configured()); m_enable_drc = enabled; }
	void soft_reset(u32 pc = 0);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;

	virtual void execute_run() override;
	virtual void execute_set_input(int inputnum, int state) override;

	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	virtual space_config_vector memory_space_config() const override ATTR_COLD;

private:
	static constexpr int DRC_EXIT_MISSING_CODE = 0;
	static constexpr int DRC_EXIT_EXECUTED = 1;
	static constexpr int DRC_EXIT_FALLBACK = 2;
	static constexpr u32 DRC_MAX_SEQUENCE = 16;

	struct drc_block
	{
		mc88110_device *cpu;
		u32 pc;
		u32 count;
		u32 opcode[DRC_MAX_SEQUENCE];
	};

	struct drc_state
	{
		u32 opcode[DRC_MAX_SEQUENCE]{};
		u32 count = 0;
		u32 pc = 0;
		u32 validation = 0;
		u32 first_instruction = 0;
		u32 first_pc = 0;
		u32 first_fetched = 0;
		u32 temp = 0;
		u32 operand = 0;
		u32 predicate = 0;
		u32 branch_taken = 0;
		u32 branch_target = 0;
		u32 float_instruction = 0;
		u32 integer_instruction = 0;
		u64 wide = 0;
		u64 wide_operand = 0;
		u64 wide_temp = 0;
	};

	struct drc_stats
	{
		u64 translated = 0;
		u64 interpreted = 0;
		u64 eligible_fallback = 0;
		u64 blocks = 0;
		u64 misses = 0;
		u64 cache_flushes = 0;
		u64 block_lengths[DRC_MAX_SEQUENCE + 1]{};
		u64 fallback_opcodes[64]{};
		u64 fallback_register_opcodes[2048]{};
	};

	virtual uint8_t rd8(uint32_t pa) override;
	virtual uint16_t rd16(uint32_t pa) override;
	virtual uint32_t rd32(uint32_t pa) override;
	virtual uint32_t fetch(uint32_t pa) override;
	virtual void trace_instruction(uint32_t pc, uint32_t inst, const char *name) override;
	virtual void wr8(uint32_t pa, uint8_t v) override;
	virtual void wr16(uint32_t pa, uint16_t v) override;
	virtual void wr32(uint32_t pa, uint32_t v) override;

	void drc_start();
	void drc_flush();
	void drc_compile();
	static void drc_validate(void *param);
	static void drc_memory(void *param);
	static void drc_float_integer(void *param);
	static void drc_signed_divide(void *param);
	static void drc_graphics_packed(void *param);
	static void drc_trap(void *param);
	static void drc_rebuild_batc(void *param);
	template <bool CollectStats>
	void execute_run_drc();
	void postload();

	address_space_config m_program_config;
	memory_access<32, 2, 0, ENDIANNESS_BIG>::cache m_program;
	memory_access<32, 2, 0, ENDIANNESS_BIG>::cache m_fetch;
	drc_cache m_drc_cache;
	std::unique_ptr<drcuml_state> m_drcuml;
	uml::code_handle *m_drc_entry = nullptr;
	uml::code_handle *m_drc_missing = nullptr;
	drc_state *m_drc_state = nullptr;
	std::unordered_map<u32, drc_block> m_drc_blocks;
	drc_stats m_drc_stats;
	bool m_enable_drc = false;
	bool m_drc_collect_stats = false;
	m88110_core m_core;
	s32 m_icount;
};

DECLARE_DEVICE_TYPE(MC88110, mc88110_device)

#endif // MAME_CPU_M88000_M88110_DEVICE_H
