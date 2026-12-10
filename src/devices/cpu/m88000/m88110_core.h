// license:GPL-2.0-only
// copyright-holders:LeonG-ZA, Gainesphere Studios
// Based on MallVR's SU2000 MC88110 interpreter (original author credited as LeonG-ZA).
// Modified for MAME on 2026-12-07.
/*
 *  Motorola MC88110 interpreter (subset needed by SU-2000 PIX 1000 firmware).
 *
 *  Kept independent of DOSBox-X so it can be connected to MAME memory spaces. Instruction
 *  decoding uses the MAME mc88110 opcode table
 *  (m88110_ops.inc, BSD-3-Clause). Semantics follow the MC88100/MC88110 user's manuals as far as
 *  they are known; some graphics-unit instruction behavior is inferred from PIX firmware use.
 */
#ifndef MAME_CPU_M88000_M88110_CORE_H
#define MAME_CPU_M88000_M88110_CORE_H

#include <array>
#include <stdint.h>
#include <vector>

class m88110_bus {
public:
	virtual ~m88110_bus() {}
	/* Physical, big-endian accesses. Addresses are naturally aligned by the core. */
	virtual uint8_t  rd8(uint32_t pa) = 0;
	virtual uint16_t rd16(uint32_t pa) = 0;
	virtual uint32_t rd32(uint32_t pa) = 0;
	virtual void     wr8(uint32_t pa, uint8_t v) = 0;
	virtual void     wr16(uint32_t pa, uint16_t v) = 0;
	virtual void     wr32(uint32_t pa, uint32_t v) = 0;
	/* Instruction fetch; may be served from a fast pointer. */
	virtual uint32_t fetch(uint32_t pa) { return rd32(pa); }
	virtual void trace_instruction(uint32_t pc, uint32_t inst, const char *name) = 0;
	/* Optional direct mapping of plain memory, per 4 MB physical region (index pa >> 22).
	 * NULL entries go through the virtual accessors. */
	uint8_t *fast[1024] = {};
};

class m88110_core {
public:
	explicit m88110_core(m88110_bus *bus);

	void reset(uint32_t pc);
	/* Run up to n instructions; returns the number executed. Stops early when halted. */
	uint64_t run(uint64_t n);
	void run_slice(int32_t &cycles);
	uint32_t fetch_instruction(uint32_t address) const;
	bool run_one_fetched(uint32_t address, uint32_t inst);
	uint32_t float_to_integer(uint32_t reg, uint32_t size, bool xrf, bool truncate) const;
	static uint32_t signed_divide(uint32_t lhs, uint32_t rhs);
	void packed_add_sub(uint32_t inst);
	void trap(uint32_t vec);

	/* State */
	uint32_t r[32];
	double   x[32];             /* extended register file, kept as double */
	uint32_t cr[64];            /* general control registers (pid, psr, vbr, ...) */
	uint32_t fcr[64];
	uint32_t pc;
	bool     halted;
	uint64_t icount;
	bool     pending_branch;
	uint32_t pending_target;
	uint32_t batc_addr[8], batc_entry[8];   /* data BATC (written via dir/dbp) */

	/* Diagnostics */
	uint32_t unknown_count;
	uint32_t last_unknown_inst, last_unknown_pc;
	void (*trap_hook)(m88110_core *cpu, uint32_t vec, void *user);  /* tb0/tb1/tcnd/tbnd traps */
	void *trap_user;
	bool trace;
	/* optional history of the last executed instructions (debugging) */
	bool keep_hist = false;
	uint32_t hist_pc[64], hist_inst[64];
	uint32_t hist_i = 0;
	/* run() stops when pc leaves [guard_lo, guard_hi) (debugging; guard_hi = 0 disables) */
	uint32_t guard_lo = 0, guard_hi = 0;
	bool guard_hit = false;
	/* MallVR (card draw order): optional data-access watch, called for every load / store (NULL = off) */
	void (*mem_hook)(void *user, uint32_t pc, uint32_t pa, uint32_t v, uint32_t size, bool wr) = NULL;
	void *mem_user = NULL;
	uint32_t bp[4];             /* run() stops before executing an instruction at one of these (0 = unused) */

	/* Memory helpers using the data BATC translation */
	uint32_t xlate(uint32_t va) const { return va ^ batc_tab[va >> 19]; }
	void     rebuild_batc();
	uint32_t batc_tab[8192];    /* per 512 KB logical block: logical base XOR physical base */
	uint32_t rd32v(uint32_t va) { return bus->rd32(xlate(va)); }

private:
	m88110_bus *bus;
	struct decoded_instruction {
		uint16_t op;
		uint8_t mode : 4, fk : 4;
		uint8_t td : 2, t1 : 2, t2 : 2;
	};
	struct decode_cache_entry { uint32_t tag; decoded_instruction decoded; };
	std::array<decode_cache_entry, 2048> pc_dcache;
	std::vector<decode_cache_entry> dcache;
	decoded_instruction decode(uint32_t inst);
	decoded_instruction decode_fetched(uint32_t address, uint32_t inst);
	decoded_instruction decode_uncached(uint32_t inst, uint32_t hash);
	uint32_t read_word(uint32_t address, uint32_t ipc);
	bool step();
	bool step_fetched(uint32_t address, uint32_t inst);

	void execute(uint32_t inst, decoded_instruction d);
	void branch_to(uint32_t target, bool delayed);
	uint32_t cmp_bits(uint32_t a, uint32_t b) const;
	uint32_t fcmp_bits(double a, double b) const;

	/* FP operand access by size code: 0 single, 1 double, 2 extended */
	double   fget(uint32_t reg, uint32_t size, bool xrf) const;
	void     fset(uint32_t reg, uint32_t size, bool xrf, double v);
	enum class float_binary_operation { ADD, SUB, MUL };
	void     float_binary(uint32_t inst, uint32_t td, uint32_t t1, uint32_t t2, float_binary_operation op);
};

#endif // MAME_CPU_M88000_M88110_CORE_H
