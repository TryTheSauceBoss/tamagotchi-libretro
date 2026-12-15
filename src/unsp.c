/* SunPlus / GeneralPlus u'nSP (ISA 2.0) interpreter.
 *
 * Converted to C for tamagotchi-libretro from MAME's u'nSP core
 * (src/devices/cpu/unsp, license GPL-2.0-or-later.  Copyright 2008-2017
 * Segher Boessenkool; MAME port by Ryan Holtz and David Haywood).
 * Used here under the GPL, version 3.  Generated mechanically from the
 * MAME sources, then fixed up by hand. */
#include "unsp.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

#define REG_SP 0
#define REG_R1 1
#define REG_R2 2
#define REG_R3 3
#define REG_R4 4
#define REG_BP 5
#define REG_SR 6
#define REG_PC 7
#define REG_SR1 0
#define REG_SR2 1
#define REG_SR3 2
#define REG_SR4 3
#define UNSP_N 0x0200
#define UNSP_Z 0x0100
#define UNSP_S 0x0080
#define UNSP_C 0x0040
#define UNSP_N_SHIFT 9
#define UNSP_Z_SHIFT 8
#define UNSP_S_SHIFT 7
#define UNSP_C_SHIFT 6
#define UNSP_LPC (((U->m_r[REG_SR] & 0x3f) << 16) | U->m_r[REG_PC])
#define UNSP_LREG_I(reg) (((U->m_r[REG_SR] << 6) & 0x3f0000) | U->m_r[reg])
#define BIT(x, n) (((x) >> (n)) & 1)
#define SWAP32(a, b) do { uint32_t t_ = (a); (a) = (b); (b) = t_; } while (0)
#define UNSP_FATAL(...) do { U->bad_op++; } while (0)
#ifdef UNSP_DEBUG
#define unimplemented_opcode(U, op, ...) do { (U)->bad_op++; if ((U)->bad_op < 50) fprintf(stderr, "UNIMPL %04X at %06X\n", (unsigned)(op), (unsigned)UNSP_LPC); } while (0)
#else
#define unimplemented_opcode(U, ...) do { (U)->bad_op++; } while (0)
#endif

static int countl_one16(uint16_t v) { int n = 0; while (n < 16 && (v & (0x8000 >> n))) n++; return n; }
static int countl_zero16(uint16_t v) { int n = 0; while (n < 16 && !(v & (0x8000 >> n))) n++; return n; }

static uint16_t read16(unsp_t *U, uint32_t a) { return U->rd(U->user, a & 0x3fffff); }
static void write16(unsp_t *U, uint32_t a, uint16_t v) { U->wr(U->user, a & 0x3fffff, v); }
static void add_lpc(unsp_t *U, int32_t offset)
{
  const uint32_t new_lpc = UNSP_LPC + offset;
  U->m_r[REG_PC] = (uint16_t)new_lpc;
  U->m_r[REG_SR] &= 0xffc0;
  U->m_r[REG_SR] |= (new_lpc >> 16) & 0x3f;
}
static void update_nzsc(unsp_t *U, uint32_t value, uint16_t r0, uint16_t r1);
static void update_nz(unsp_t *U, uint32_t value);
static void push(unsp_t *U, uint32_t value, uint32_t *reg);
static uint16_t pop(unsp_t *U, uint32_t *reg);
static inline void trigger_fiq(unsp_t *U);
static inline void trigger_irq(unsp_t *U, int line);
static void check_irqs(unsp_t *U);
static void execute_muls(unsp_t *U, const uint16_t rd, const uint16_t rs, const uint16_t size, int rd_signed);
static inline void execute_one(unsp_t *U, const uint16_t op);
static uint16_t get_ds(unsp_t *U);
static void set_ds(unsp_t *U, uint16_t ds);
static void set_fr(unsp_t *U, uint16_t fr);
static uint16_t get_fr(unsp_t *U);
static void execute_remaining(unsp_t *U, const uint16_t op);
static int do_basic_alu_ops(unsp_t *U, uint16_t op0, uint32_t *lres, uint16_t *r0, uint16_t *r1, uint32_t *r2, int update_flags);
static void execute_jumps(unsp_t *U, const uint16_t op);
static void execute_exxx_group_base(unsp_t *U, uint16_t op);
static void execute_exxx_group(unsp_t *U, uint16_t op);
static inline void execute_fxxx_000_group(unsp_t *U, uint16_t op);
static inline void execute_fxxx_001_group(unsp_t *U, uint16_t op);
static inline void execute_fxxx_010_group(unsp_t *U, uint16_t op);
static inline void execute_fxxx_011_group(unsp_t *U, uint16_t op);
static inline void execute_fxxx_100_group(unsp_t *U, uint16_t op);
static void execute_divq(unsp_t *U, uint16_t op);
static int op_is_divq(unsp_t *U, const uint16_t op);
static void execute_fxxx_101_group(unsp_t *U, uint16_t op);
static void execute_fxxx_101_group_base(unsp_t *U, uint16_t op);
static inline void execute_fxxx_110_group(unsp_t *U, uint16_t op);
static void execute_muls_ss(unsp_t *U, const uint16_t rd, const uint16_t rs, const uint16_t size);
static inline void execute_fxxx_111_group(unsp_t *U, uint16_t op);
static void execute_fxxx_group(unsp_t *U, uint16_t op);
static void execute_extended_group_base(unsp_t *U, uint16_t op);
static void execute_extended_group(unsp_t *U, uint16_t op);

static void update_nzsc(unsp_t *U, uint32_t value, uint16_t r0, uint16_t r1)
{
	U->m_r[REG_SR] &= ~(UNSP_N | UNSP_Z | UNSP_S | UNSP_C);
	if (BIT(value, 16) != BIT((r0 ^ r1), 15))
		U->m_r[REG_SR] |= UNSP_S;
	if (BIT(value, 15))
		U->m_r[REG_SR] |= UNSP_N;
	if((uint16_t)value == 0)
		U->m_r[REG_SR] |= UNSP_Z;
	if (BIT(value, 16))
		U->m_r[REG_SR] |= UNSP_C;
}

static void update_nz(unsp_t *U, uint32_t value)
{
	U->m_r[REG_SR] &= ~(UNSP_N | UNSP_Z);
	if(value & 0x8000)
		U->m_r[REG_SR] |= UNSP_N;
	if((uint16_t)value == 0)
		U->m_r[REG_SR] |= UNSP_Z;
}

static void push(unsp_t *U, uint32_t value, uint32_t *reg)
{
	write16(U, *reg, (uint16_t)value);
	*reg = (uint16_t)(*reg - 1);
}

static uint16_t pop(unsp_t *U, uint32_t *reg)
{
	*reg = (uint16_t)(*reg + 1);
	return (uint16_t)read16(U, *reg);
}

static inline void trigger_fiq(unsp_t *U)
{
	if (!U->m_enable_fiq || U->m_fiq)
		return;

	
	U->m_fiq = 1;

	push(U, U->m_r[REG_PC], &U->m_r[REG_SP]);
	push(U, U->m_r[REG_SR], &U->m_r[REG_SP]);
	if (U->m_ine) /* RETI pops FR in nested mode, for the FIQ too */
		push(U, get_fr(U), &U->m_r[REG_SP]);
	U->m_r[REG_PC] = U->vec ? U->vec(U->user, 0x06) : read16(U, U->vectorbase + 0x06);
	U->m_r[REG_SR] = 0;
}

static inline void trigger_irq(unsp_t *U, int line)
{
	/* nothing interrupts the FIQ handler: an IRQ taken there would also make
	   its own RETI end the FIQ (RETI ends the FIQ first) */
	if (U->m_fiq || (U->m_ine == 0 && U->m_irq == 1) || U->m_pri <= line || !U->m_enable_irq)
		return;

	
	U->m_irq = 1;

	push(U, U->m_r[REG_PC], &U->m_r[REG_SP]);
	push(U, U->m_r[REG_SR], &U->m_r[REG_SP]);
	if (U->m_ine)
	{
		push(U, get_fr(U), &U->m_r[REG_SP]);
	}

	if (U->m_ine)
		U->m_pri = line;

	U->m_r[REG_PC] = U->vec ? U->vec(U->user, 0x08 + line) : read16(U, U->vectorbase + 0x08 + line);
	U->m_r[REG_SR] = 0;
}

static void check_irqs(unsp_t *U)
{
	if (!U->m_sirq)
		return;

	int highest_irq = -1;
	for (int i = 0; i <= 8; i++)
	{
		if (BIT(U->m_sirq, i))
		{
			highest_irq = i;
			break;
		}
	}

	if (highest_irq == UNSP_FIQ_LINE)
	{
		if (U->m_enable_fiq && !U->m_fiq)
		{
			trigger_fiq(U);
			return;
		}
		/* a masked FIQ must not hold off the IRQs */
		highest_irq = -1;
		for (int i = 1; i <= 8; i++)
			if (BIT(U->m_sirq, i)) { highest_irq = i; break; }
		if (highest_irq < 0)
			return;
	}
	trigger_irq(U, highest_irq - 1);
}

static inline void execute_one(unsp_t *U, const uint16_t op)
{
	const uint16_t op0 = (op >> 12) & 15;
	const uint16_t opa = (op >> 9) & 7;
	const uint16_t op1 = (op >> 6) & 7;

	if (op0 == 0xf)
		return execute_fxxx_group(U, op);

	if(op0 < 0xf && opa == 0x7 && op1 < 2)
		return execute_jumps(U, op);

	if (op0 == 0xe)
		return execute_exxx_group(U, op);

	execute_remaining(U, op);
}

static uint16_t get_ds(unsp_t *U)
{
	return (U->m_r[REG_SR] >> 10) & 0x3f;
}

static void set_ds(unsp_t *U, uint16_t ds)
{
	U->m_r[REG_SR] &= 0x03ff;
	U->m_r[REG_SR] |= (ds & 0x3f) << 10;
}

static void set_fr(unsp_t *U, uint16_t fr)
{
	U->m_aq = BIT(fr, 14);
	const uint32_t old_bank = U->m_bnk;
	U->m_bnk = BIT(fr, 13);
	if (U->m_bnk != old_bank)
	{
		SWAP32(U->m_r[REG_R1], U->m_secbank[REG_SR1]);
		SWAP32(U->m_r[REG_R2], U->m_secbank[REG_SR2]);
		SWAP32(U->m_r[REG_R3], U->m_secbank[REG_SR3]);
		SWAP32(U->m_r[REG_R4], U->m_secbank[REG_SR4]);
	}
	U->m_fra = BIT(fr, 12);
	U->m_fir_move = BIT(fr, 11);
	U->m_sb = (fr >> 7) & 0xf;
	U->m_enable_fiq = BIT(fr, 6);
	U->m_enable_irq = BIT(fr, 5);
	U->m_ine = BIT(fr, 4);
	U->m_pri = fr & 0xf;
}

static uint16_t get_fr(unsp_t *U)
{
	uint16_t fr = U->m_aq << 14;
	fr |= U->m_bnk << 13;
	fr |= U->m_fra << 12;
	fr |= U->m_fir_move << 11;
	fr |= U->m_sb << 7;
	fr |= U->m_enable_fiq << 6;
	fr |= U->m_enable_irq << 5;
	fr |= U->m_ine << 4;
	fr |= U->m_pri;
	return fr;
}

static void execute_remaining(unsp_t *U, const uint16_t op)
{
	uint32_t lres = 0;
	uint16_t r0 = 0;
	uint16_t r1 = 0;
	uint32_t r2 = 0;

	const uint16_t op0 = (op >> 12) & 15;
	const uint16_t opa = (op >> 9) & 7;
	const uint16_t op1 = (op >> 6) & 7;
	const uint16_t opn = (op >> 3) & 7;
	const uint16_t opb = op & 7;

	const uint8_t lower_op = (op1 << 4) | op0;

	if (lower_op == 0x2d) // Push
	{
		r0 = opn;
		r1 = opa;
		U->m_icount -= 4 + 2 * r0;

		while (r0--)
		{
			push(U, U->m_r[r1--], &U->m_r[opb]);
		}
		return;
	}
	else if (lower_op == 0x29)
	{
		if (op == 0x9a98) // reti
		{
			U->m_icount -= 8;
			if (U->m_ine)
			{
				set_fr(U, pop(U, &U->m_r[REG_SP]));
			}

			U->m_r[REG_SR] = pop(U, &U->m_r[REG_SP]);
			U->m_r[REG_PC] = pop(U, &U->m_r[REG_SP]);

			if (U->m_fiq)
			{
				U->m_fiq = 0;
			}
			else if (U->m_irq)
			{
				U->m_irq = 0;
			}
			return;
		}
		else // pop
		{
			r0 = opn;
			r1 = opa;
			U->m_icount -= 4 + 2 * r0;

			while (r0--)
			{
				U->m_r[++r1] = pop(U, &U->m_r[opb]);
			}
			return;
		}
	}

	// At this point, we should be dealing solely with ALU ops.

	r0 = U->m_r[opa];

	switch (op1)
	{
	case 0x00: // r, [bp+imm6]
		U->m_icount -= 6;

		r2 = (uint16_t)(U->m_r[REG_BP] + (op & 0x3f));
		if (op0 != 0x0d)
			r1 = read16(U, r2);
		break;

	case 0x01: // r, imm6
		U->m_icount -= 2;

		r1 = op & 0x3f;
		break;

	case 0x03: // Indirect
	{
		U->m_icount -= (opa == 7 ? 7 : 6);

		const uint8_t lsbits = opn & 3;
		if (opn & 4)
		{
			switch (lsbits)
			{
			case 0: // r, [<ds:>r]
				r2 = UNSP_LREG_I(opb);
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				break;

			case 1: // r, [<ds:>r--]
				r2 = UNSP_LREG_I(opb);
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				U->m_r[opb] = (uint16_t)(U->m_r[opb] - 1);
				if (U->m_r[opb] == 0xffff)
					U->m_r[REG_SR] -= 0x0400;
				break;
			case 2: // r, [<ds:>r++]
				r2 = UNSP_LREG_I(opb);
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				U->m_r[opb] = (uint16_t)(U->m_r[opb] + 1);
				if (U->m_r[opb] == 0x0000)
					U->m_r[REG_SR] += 0x0400;
				break;
			case 3: // r, [<ds:>++r]
				U->m_r[opb] = (uint16_t)(U->m_r[opb] + 1);
				if (U->m_r[opb] == 0x0000)
					U->m_r[REG_SR] += 0x0400;
				r2 = UNSP_LREG_I(opb);
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				break;
			default:
				break;
			}
		}
		else
		{
			switch (lsbits)
			{
			case 0: // r, [r]
				r2 = U->m_r[opb];
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				break;
			case 1: // r, [r--]
				r2 = U->m_r[opb];
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				U->m_r[opb] = (uint16_t)(U->m_r[opb] - 1);
				break;
			case 2: // r, [r++]
				r2 = U->m_r[opb];
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				U->m_r[opb] = (uint16_t)(U->m_r[opb] + 1);
				break;
			case 3: // r, [++r]
				U->m_r[opb] = (uint16_t)(U->m_r[opb] + 1);
				r2 = U->m_r[opb];
				if (op0 != 0x0d)
					r1 = read16(U, r2);
				break;
			default:
				break;
			}
		}
		break;
	}

	case 0x04: // 16-bit ops
		switch (opn)
		{
		case 0x00: // r
			U->m_icount -= (opa == 7 ? 5 : 3);
			r1 = U->m_r[opb];
			break;

		case 0x01: // imm16
			U->m_icount -= (opa == 7 ? 5 : 4);
			r0 = U->m_r[opb];
			r1 = read16(U, UNSP_LPC);
			add_lpc(U, 1);
			break;

		case 0x02: // [imm16]
			U->m_icount -= (opa == 7 ? 8 : 7);
			r0 = U->m_r[opb];
			r2 = read16(U, UNSP_LPC);
			add_lpc(U, 1);

			if (op0 != 0x0d)
			{
				r1 = read16(U, r2);
			}
			break;

		case 0x03: // store [imm16], r
			U->m_icount -= (opa == 7 ? 8 : 7);
			r1 = r0;
			r0 = U->m_r[opb];
			r2 = read16(U, UNSP_LPC);
			add_lpc(U, 1);
			// additional special case 'if (op1 == 0x04 && opn == 0x03)' write logic below
			break;

		default: // Shifted ops
		{
			U->m_icount -= (opa == 7 ? 5 : 3);
			uint32_t shift = (U->m_r[opb] << 4) | U->m_sb;
			if (shift & 0x80000)
				shift |= 0xf00000;
			shift >>= (opn - 3);
			U->m_sb = shift & 0x0f;
			r1 = (uint16_t)(shift >> 4);
			break;
		}
		}
		break;

	case 0x05: // More shifted ops
		U->m_icount -= (opa == 7 ? 5 : 3);

		if (opn & 4) // Shift right
		{
			const uint32_t shift = ((U->m_r[opb] << 4) | U->m_sb) >> (opn - 3);
			U->m_sb = shift & 0x0f;
			r1 = (uint16_t)(shift >> 4);
		}
		else // Shift left
		{
			const uint32_t shift = ((U->m_sb << 16) | U->m_r[opb]) << (opn + 1);
			U->m_sb = (shift >> 16) & 0x0f;
			r1 = (uint16_t)shift;
		}
		break;

	case 0x06: // Rotated ops
	{
		U->m_icount -= (opa == 7 ? 5 : 3);

		uint32_t shift = (((U->m_sb << 16) | U->m_r[opb]) << 4) | U->m_sb;
		if (opn & 4) // Rotate right
		{
			shift >>= (opn - 3);
			U->m_sb = shift & 0x0f;
		}
		else
		{
			shift <<= (opn + 1);
			U->m_sb = (shift >> 20) & 0x0f;
		}
		r1 = (uint16_t)(shift >> 4);
		break;
	}

	case 0x07: // Direct 6
		U->m_icount -= (opa == 7 ? 6 : 5);
		r2 = op & 0x3f;
		r1 = read16(U, r2);
		break;

	default:
		break;
	}

	int write = do_basic_alu_ops(U, op0, &lres, &r0, &r1, &r2, (opa != 7) ? 1 : 0);

	if (write)
	{
		if (op1 == 0x04 && opn == 0x03) // store [imm16], r
			write16(U, r2, lres);
		else
			U->m_r[opa] = (uint16_t)lres;
	}
}

static int do_basic_alu_ops(unsp_t *U, uint16_t op0, uint32_t *lres, uint16_t *r0, uint16_t *r1, uint32_t *r2, int update_flags)
{
	switch (op0)
	{
	case 0x00: // Add
	{
		(*lres) = (*r0) + (*r1);
		if (update_flags)
			update_nzsc(U, (*lres), (*r0), (*r1));
		break;
	}
	case 0x01: // Add w/ carry
	{
		uint32_t c = (U->m_r[REG_SR] & UNSP_C) ? 1 : 0;
		(*lres) = (*r0) + (*r1) + c;
		if (update_flags)
			update_nzsc(U, (*lres), (*r0), (*r1));
		break;
	}
	case 0x02: // Subtract
		(*lres) = (*r0) + (uint16_t)(~(*r1)) + ((uint32_t)(1));
		if (update_flags)
			update_nzsc(U, (*lres), (*r0), ~(*r1));
		break;
	case 0x03: // Subtract w/ carry
	{
		uint32_t c = (U->m_r[REG_SR] & UNSP_C) ? 1 : 0;
		(*lres) = (*r0) + (uint16_t)(~(*r1)) + c;
		if (update_flags)
			update_nzsc(U, (*lres), (*r0), ~(*r1));
		break;
	}
	case 0x04: // Compare
		(*lres) = (*r0) + (uint16_t)(~(*r1)) + ((uint32_t)(1));
		if (update_flags)
			update_nzsc(U, (*lres), (*r0), ~(*r1));
		return 0;
	case 0x06: // Negate
		(*lres) = -(*r1);
		if (update_flags)
			update_nz(U, (*lres));
		break;
	case 0x08: // XOR
		(*lres) = (*r0) ^ (*r1);
		if (update_flags)
			update_nz(U, (*lres));
		break;
	case 0x09: // Load
		(*lres) = (*r1);
		if (update_flags)
			update_nz(U, (*lres));
		break;
	case 0x0a: // OR
		(*lres) = (*r0) | (*r1);
		if (update_flags)
			update_nz(U, (*lres));
		break;
	case 0x0b: // AND
		(*lres) = (*r0) & (*r1);
		if (update_flags)
			update_nz(U, (*lres));
		break;
	case 0x0c: // Test
		(*lres) = (*r0) & (*r1);
		if (update_flags)
			update_nz(U, (*lres));
		return 0;
	case 0x0d: // Store
		write16(U, (*r2), (*r0));
		return 0;

	default:
		// pcp87xx 'Elevator Action' explicitly jumps into the middle of an earlier opcode (off-by-one error in the code)
		// It looks like the illegal op should have no meaningful effect so just log rather than fatalerroring

		return 0;
	}

	return 1;
}

static void execute_jumps(unsp_t *U, const uint16_t op)
{
	const uint16_t op0 = (op >> 12) & 15;
	const uint16_t op1 = (op >> 6) & 7;
	const uint32_t opimm = op & 0x3f;

	switch (op0)
	{
	case 0: // JB
		if (!(U->m_r[REG_SR] & UNSP_C))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 1: // JAE
		if (U->m_r[REG_SR] & UNSP_C)
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 2: // JGE
		if (!(U->m_r[REG_SR] & UNSP_S))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 3: // JL
		if (U->m_r[REG_SR] & UNSP_S)
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 4: // JNE
		if (!(U->m_r[REG_SR] & UNSP_Z))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 5: // JE
		if (U->m_r[REG_SR] & UNSP_Z)
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 6: // JPL
		if (!(U->m_r[REG_SR] & UNSP_N))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 7: // JMI
		if (U->m_r[REG_SR] & UNSP_N)
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 8: // JBE
		if ((U->m_r[REG_SR] & (UNSP_Z | UNSP_C)) != UNSP_C) // branch if (!UNSP_Z && !UNSP_C) || UNSP_Z
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 9: // JA
		if ((U->m_r[REG_SR] & (UNSP_Z | UNSP_C)) == UNSP_C) // branch if !UNSP_Z && UNSP_C
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 10: // JLE
		if (U->m_r[REG_SR] & (UNSP_Z | UNSP_S))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 11: // JG
		if (!(U->m_r[REG_SR] & (UNSP_Z | UNSP_S)))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 12: // JVC (overflow clear, N == S)
		if (((U->m_r[REG_SR] & UNSP_N) >> UNSP_N_SHIFT) == ((U->m_r[REG_SR] & UNSP_S) >> UNSP_S_SHIFT))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 13: // JVS (overflow set, N != S) (Wrlshunt uses this)
		if (((U->m_r[REG_SR] & UNSP_N) >> UNSP_N_SHIFT) != ((U->m_r[REG_SR] & UNSP_S) >> UNSP_S_SHIFT))
		{
			U->m_icount -= 4;
			add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		}
		else
		{
			U->m_icount -= 2;
		}
		return;
	case 14: // JMP
		add_lpc(U, (op1 == 0) ? opimm : (0 - opimm));
		U->m_icount -= 4;
		return;
	default:
		unimplemented_opcode(U, op);
		return;
	}
}

static void execute_exxx_group_base(unsp_t *U, uint16_t op)
{
	// several exxx opcodes have already been decoded as jumps by the time we get here
	//logerror("<DUNNO>\n");
	unimplemented_opcode(U, op);
	return;
}

static void execute_exxx_group(unsp_t *U, uint16_t op)
{
	// several exxx opcodes have already been decoded as jumps by the time we get here

	//   Register BITOP  BITOP Rd,Rs             1 1 1 0   r r r 0   0 0 b b   0 r r r
	//   Register BITOP  BITOP Rd,offset         1 1 1 0   r r r 0   0 1 b b   o o o o
	//   Memory BITOP    BITOP [Rd], offset      1 1 1 0   r r r 1   1 0 b b   o o o o
	//   Memory BITOP    BITOP ds:[Rd], offset   1 1 1 0   r r r 1   1 1 b b   o o o o
	//   Memory BITOP    BITOP [Rd], Rs          1 1 1 0   r r r 1   0 0 b b   0 r r r
	//   Memory BITOP    BITOP ds:[Rd], Rs       1 1 1 0   r r r 1   0 1 b b   0 r r r

	if (((op & 0xf1c8) == 0xe000))
	{
		// Register BITOP  BITOP Rd,Rs
		uint8_t bitop = (op & 0x0030) >> 4;
		uint8_t rd =    (op & 0x0e00) >> 9;
		uint8_t rs =    (op & 0x0007) >> 0;

		const uint8_t offset = (U->m_r[rs] & 0xf);

		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(U->m_r[rd], offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			U->m_r[rd] |= (1 << offset);
			return;

		case 0x02: // clrb
			U->m_r[rd] &= ~(1 << offset);
			return;

		case 0x03:
			U->m_r[rd] ^= (1 << offset);
			return;
		}
		return;
	}
	else if (((op & 0xf1c0) == 0xe040))
	{
		// Register BITOP  BITOP Rd,offset
		const uint8_t bitop =  (op & 0x0030) >> 4;
		const uint8_t rd =     (op & 0x0e00) >> 9;
		const uint8_t offset = (op & 0x000f) >> 0;
		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(U->m_r[rd], offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			U->m_r[rd] |= (1 << offset);
			return;

		case 0x02: // clrb
			U->m_r[rd] &= ~(1 << offset);
			return;

		case 0x03:
			U->m_r[rd] ^= (1 << offset);
			return;
		}
		return;
	}
	else if (((op & 0xf1c0) == 0xe180))
	{
		// Memory BITOP    BITOP [Rd], offset
		const uint8_t bitop =  (op & 0x0030) >> 4;
		const uint8_t rd =     (op & 0x0e00) >> 9;
		const uint8_t offset = (op & 0x000f) >> 0;
		const uint16_t addr =  U->m_r[rd];
		const uint16_t orig =  read16(U, addr);
		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			write16(U, addr, orig | (1 << offset));
			return;

		case 0x02: // clrb
			write16(U, addr, orig & ~(1 << offset));
			return;

		case 0x03:
			write16(U, addr, orig ^ (1 << offset));
			return;
		}
		return;
	}
	else if (((op & 0xf1c0) == 0xe1c0))
	{
		// Memory BITOP    BITOP ds:[Rd], offset
		const uint8_t bitop =  (op & 0x0030) >> 4;
		const uint8_t rd =     (op & 0x0e00) >> 9;
		const uint8_t offset = (op & 0x000f) >> 0;
		const uint32_t addr =  U->m_r[rd] | (get_ds(U) << 16);
		const uint16_t orig =  read16(U, addr);
		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			write16(U, addr, orig | (1 << offset));
			return;

		case 0x02: // clrb
			write16(U, addr, orig & ~(1 << offset));
			return;

		case 0x03:
			write16(U, addr, orig ^ (1 << offset));
			return;
		}
		return;
	}
	else if (((op & 0xf1c8) == 0xe100))
	{
		// Memory BITOP    BITOP [Rd], Rs
		const uint8_t bitop =  (op & 0x0030) >> 4;
		const uint8_t rd =     (op & 0x0e00) >> 9;
		const uint8_t rs =     (op & 0x0007) >> 0;
		const uint8_t offset = (U->m_r[rs] & 0xf);
		const uint16_t addr =  U->m_r[rd];
		const uint16_t orig =  read16(U, addr);
		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			write16(U, addr, orig | (1 << offset));
			return;

		case 0x02: // clrb
			write16(U, addr, orig & ~(1 << offset));
			return;

		case 0x03:
			write16(U, addr, orig ^ (1 << offset));
			return;
		}
		return;
	}
	else if (((op & 0xf1c8) == 0xe140))
	{
		// Memory BITOP    BITOP ds:[Rd], Rs
		const uint8_t bitop =  (op & 0x0030) >> 4;
		const uint8_t rd =     (op & 0x0e00) >> 9;
		const uint8_t rs =     (op & 0x0007) >> 0;
		const uint8_t offset = (U->m_r[rs] & 0xf);
		const uint32_t addr =  U->m_r[rd] | (get_ds(U) << 16);
		const uint16_t orig =  read16(U, addr);
		U->m_r[REG_SR] &= ~UNSP_Z;
		U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

		switch (bitop)
		{
		case 0x00: // tstb
			return;

		case 0x01: // setb
			write16(U, addr, orig | (1 << offset));
			return;

		case 0x02: // clrb
			write16(U, addr, orig & ~(1 << offset));
			return;

		case 0x03:
			write16(U, addr, orig ^ (1 << offset));
			return;
		}
		return;
	}
	else if (((op & 0xf1f8) == 0xe008))
	{
		// MUL operations
		// MUL      1 1 1 0*  r r r S*  0 0 0 0   1 r r r     (* = sign bit, fixed here)
		/*
		print_mul(stream, op); // MUL uu
		*/
		// only valid if S is 1, otherwise falls through to shifter

		// MUL uu (unsigned * unsigned)
		uint32_t lres = 0;
		const uint16_t opa = (op >> 9) & 7;
		const uint16_t opb = op & 7;

		U->m_icount -= 12; // unknown

		lres = U->m_r[opa] * U->m_r[opb];
		U->m_r[REG_R4] = lres >> 16;
		U->m_r[REG_R3] = (uint16_t)lres;

		return;
	}
	else if (((op & 0xf180) == 0xe080))
	{
		// MULS     1 1 1 0*  r r r S*  1 s s s   s r r r    (* = sign bit, fixed here)
		/*
		// MULS uu
		// only valid if S is 1? otherwise falls through to shifter

		print_muls(stream, op);
		*/

		unimplemented_opcode(U, op);
		return;
	}
	else if (((op & 0xf188) == 0xe108))
	{
		// 16 bit Shift    1 1 1 0   r r r 1   0 l l l   1 r r r
		uint8_t rd =    (op & 0x0e00) >> 9;
		uint8_t shift = (op & 0x0070) >> 4;
		uint8_t rs =    (op & 0x0007) >> 0;

		switch (shift)
		{
		case 0x00: // jak_smwm train movement
		{

			int16_t rdval = (int16_t)((uint16_t)U->m_r[rd]);
			int shift = (U->m_r[rs] & 0x1f);
			uint32_t res;
			res = rdval >> shift;

			U->m_r[rd] = res;
			return;
		}

		case 0x01: // jak_car2 on starting a game, myac220 'piggy golf' ball movement
		{

			const int32_t rdval = (int32_t)(U->m_r[rd] << 16);
			const int shift = (U->m_r[rs] & 0x1f);
			const uint32_t res = rdval >> shift;
			U->m_r[REG_R3] |= (uint16_t)res;
			U->m_r[REG_R4] = (uint16_t)(res >> 16);

			return;
		}

		case 0x02:
		{

			const uint32_t rdval = (uint16_t)(U->m_r[rd]);
			const int shift = (U->m_r[rs] & 0x1f);
			const uint32_t res = (uint16_t)(rdval << shift);

			U->m_r[rd] = res;
			return;
		}

		case 0x03:
		{
			// wrlshunt uses this

			const uint32_t rdval = (uint16_t)U->m_r[rd];
			const int shift = (U->m_r[rs] & 0x1f);
			const uint32_t res = rdval << shift;
			U->m_r[REG_R3] = (uint16_t)res;
			U->m_r[REG_R4] |= (uint16_t)(res >> 16);

			return;
		}

		case 0x04:
		{
			// smartfp loops increasing shift by 4 up to values of 28

			const uint32_t rdval = (uint16_t)(U->m_r[rd]);
			const int shift = (U->m_r[rs] & 0x1f);
			const uint32_t res = (uint16_t)(rdval >> shift);

			U->m_r[rd] = res;
			return;
		}

		case 0x05:
		{

			const uint32_t rdval = U->m_r[rd] << 16;
			const int shift = (U->m_r[rs] & 0x1f);
			const uint32_t res = rdval >> shift;
			U->m_r[REG_R3] |= (uint16_t)res;
			U->m_r[REG_R4] = (uint16_t)(res >> 16);

			return;
		}

		case 0x06:

			unimplemented_opcode(U, op);
			return;

		case 0x07:

			unimplemented_opcode(U, op);
			return;
		}
	}

	unimplemented_opcode(U, op);
	return;
}

static inline void execute_fxxx_000_group(unsp_t *U, uint16_t op)
{
	//                          |   | |
	// DS16     1 1 1 1   1 1 1 0   0 0 i i   i i i i
	// DS Reg   1 1 1 1   - - - 0   0 0 1 0   w r r r
	// FR Reg   1 1 1 1   - - - 0   0 0 1 1   w r r r

	// FR = 'inner flag register' on ISA1.2+
	// does this mean 1.2+ do not store the registers in the upper bits of SR, or is this something else?
	// smartfp IRQ4 reads this and puts in on the stack

	if (((op & 0xffc0) == 0xfe00) && U->iso >= 12)
	{
		// ds = imm6
		set_ds(U, op & 0x003f);
		return;
	}
	else if (((op & 0xf1f8) == 0xf020) && U->iso >= 12)
	{
		// rx = ds
		U->m_r[op & 0x7] = get_ds(U);
		return;
	}
	else if (((op & 0xf1f8) == 0xf028) && U->iso >= 12)
	{
		// ds = rx
		set_ds(U, U->m_r[op & 0x7]);
		return;
	}
	else if (((op & 0xf1f8) == 0xf030) && U->iso >= 12)
	{
		U->m_r[op & 0x7] = get_fr(U);
		return;
	}
	else if (((op & 0xf1f8) == 0xf038) && U->iso >= 12)
	{
		set_fr(U, U->m_r[op & 0x7]);
		return;
	}

	// everything else falls through to the multiply

	// MUL us ( signed * unsigned )
	// MUL      1 1 1 1*  r r r 0*  0 0 0 0   1 r r r     (** = sign bits, fixed here)

	const uint16_t opa = (op >> 9) & 7;
	const uint16_t opb = op & 7;
	U->m_icount -= 12;

	uint32_t lres = U->m_r[opa] * U->m_r[opb];
	if (U->m_r[opb] & 0x8000)
	{
		lres -= U->m_r[opa] << 16;
	}
	U->m_r[REG_R4] = lres >> 16;
	U->m_r[REG_R3] = (uint16_t)lres;

	return;
}

static inline void execute_fxxx_001_group(unsp_t *U, uint16_t op)
{
	//                             |   | |
	// CALL16      1 1 1 1   - - 0 0   0 1 a a   a a a a   (+imm16)

	if ((op & 0xf3c0) == 0xf040)
	{
		U->m_icount -= 9;
		uint16_t r1 = read16(U, UNSP_LPC);
		add_lpc(U, 1);
		push(U, U->m_r[REG_PC], &U->m_r[REG_SP]);
		push(U, U->m_r[REG_SR], &U->m_r[REG_SP]);
		U->m_r[REG_PC] = r1;
		U->m_r[REG_SR] &= 0xffc0;
		U->m_r[REG_SR] |= op & 0x3f;
		return;
	}
	// MEM bitop   1 1 1 1   - D 1 0   0 1 b b   o o o o   (+imm16)   ( BITOP {ds:}[A16],offset )
	else if (((op & 0xf3c0) == 0xf240) && U->iso >= 20)
	{
		uint8_t bitop =  (op & 0x0030) >> 4;
		uint8_t offset = (op & 0x000f) >> 0;
		uint8_t d =      (op & 0x0400) >> 10;
		uint16_t imm16 = read16(U, UNSP_LPC);
		add_lpc(U, 1);

		if (d)
		{
			const uint32_t addr = imm16 | (get_ds(U) << 16);
			const uint16_t orig = read16(U, addr);

			// manual seems to indicate that the zero flag always gets changed based on original value
			// even for opcodes other than tstb
			U->m_r[REG_SR] &= ~UNSP_Z;
			U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

			switch (bitop)
			{
			case 0x0: // tstb
			{
				// handled above
				break;
			}
			case 0x1: // setb    (bkrankp uses this)
			{
				write16(U, addr, orig | (1 << offset));
				break;
			}
			case 0x2: // clrb
			{
				write16(U, addr, orig & ~(1 << offset));
				break;
			}

			case 0x3: // invb
			{
				write16(U, addr, orig ^ (1 << offset));
				break;
			}
			}
		}
		else
		{
			const uint16_t orig =  read16(U, imm16);

			// manual seems to indicate that the zero flag always gets changed based on original value
			// even for opcodes other than tstb
			U->m_r[REG_SR] &= ~UNSP_Z;
			U->m_r[REG_SR] |= BIT(orig, offset) ? 0 : UNSP_Z;

			switch (bitop)
			{
			case 0x0: // tstb
			{
				// handled above
				break;
			}
			case 0x1: // setb    (bkrankp uses this)
			{
				write16(U, imm16, orig | (1 << offset));
				break;
			}
			case 0x2: // clrb
			{
				write16(U, imm16, orig & ~(1 << offset));
				break;
			}

			case 0x3: // invb
			{
				write16(U, imm16, orig ^ (1 << offset));
				break;
			}
			}
		}

		return;
	}

	unimplemented_opcode(U, op);
	return;
}

static inline void execute_fxxx_010_group(unsp_t *U, uint16_t op)
{
	//                         |   | |
	// JMPF    1 1 1 1   1 1 1 0   1 0 a a   a a a a    (+imm16)

	if ((op & 0xffc0) == 0xfe80) // apparently 1.2 and above, but jak_capb needs it and otherwise seems 1.0 / 1.1?
	{
		U->m_icount -= 5;
		U->m_r[REG_PC] = read16(U, UNSP_LPC);
		U->m_r[REG_SR] &= 0xffc0;
		U->m_r[REG_SR] |= op & 0x3f;
		return;
	}

	// signed * unsigned  (size 16,1,2,3,4,5,6,7)
	// MULS    1 1 1 1*  r r r 0*  1 0*s s   s r r r    (1* = sign bit, 0* = sign bit 0* = upper size bit)

	// MULS us with upper size bit not set
	{
		const uint16_t size = ((op >> 3) & 7) ? ((op >> 3) & 7) : 16;
		execute_muls(U, (op >> 9) & 7, op & 7, size, 0);
	}
	return;
}

static inline void execute_fxxx_011_group(unsp_t *U, uint16_t op)
{
	//                         |   | |
	// JMPR    1 1 1 1   1 1 1 0   1 1 - -   - - - -
	if (((op & 0xffc0) == 0xfec0) && U->iso >= 12)
	{
		U->m_icount -= 5;
		U->m_r[REG_PC] = U->m_r[REG_R3];
		U->m_r[REG_SR] &= 0xffc0;
		U->m_r[REG_SR] |= U->m_r[REG_R4] & 0x3f;
		return;
	}

	// signed * unsigned  (size 8,9,10,11,12,13,14,15)
	// MULS    1 1 1 1*  r r r 0*  1 1*s s   s r r r    (1* = sign bit, 0* = sign bit 1* = upper size bit)

	// MULS us with upper size bit set
	execute_muls(U, (op >> 9) & 7, op & 7, ((op >> 3) & 7) + 8, 0);
	return;
}

static inline void execute_fxxx_100_group(unsp_t *U, uint16_t op)
{
	//                          |   | |
	// signed * signed
	// MUL      1 1 1 1*  r r r 1*  0 0 0 0   1 r r r     (** = sign bits, fixed here)

	if ((op & 0xf1f8) == 0xf108)
	{
		const uint16_t opa = (op >> 9) & 7;
		const uint16_t opb = op & 7;

		U->m_icount -= 12;
		uint32_t lres = U->m_r[opa] * U->m_r[opb];
		if (U->m_r[opb] & 0x8000)
		{
			lres -= U->m_r[opa] << 16;
		}
		if (U->m_r[opa] & 0x8000)
		{
			lres -= U->m_r[opb] << 16;
		}
		U->m_r[REG_R4] = lres >> 16;
		U->m_r[REG_R3] = (uint16_t)lres;

		return;
	}

	unimplemented_opcode(U, op);
	return;
}

/* one non-restoring division step of MR (R4:R3) by R2: the partial
   remainder lives in R4 with AQ as its sign, quotient bits shift into R3.
   (MAME's version kept its own state across calls and never wrote R4.) */
static void execute_divq(unsp_t *U, uint16_t op)
{
	int32_t p = U->m_aq ? (int32_t)(U->m_r[REG_R4] & 0xffff) - 0x10000 : (int32_t)(U->m_r[REG_R4] & 0xffff);
	uint32_t q = U->m_r[REG_R3] & 0xffff, d = U->m_r[REG_R2] & 0xffff;
	(void)op;
	p = p * 2 + (int32_t)(q >> 15);
	q = (q << 1) & 0xffff;
	p = U->m_aq ? p + (int32_t)d : p - (int32_t)d;
	U->m_aq = p < 0;
	if (!U->m_aq) q |= 1;
	U->m_r[REG_R4] = (uint32_t)p & 0xffff;
	U->m_r[REG_R3] = q;
}

static int op_is_divq(unsp_t *U, const uint16_t op)
{
	return (op & 0xf163) == 0xf163;
}

static void execute_fxxx_101_group(unsp_t *U, uint16_t op)
{
	// FIR_MOV   1 1 1 1   - - - 1   0 1 0 0   0 1 0 f
	// Fraction  1 1 1 1   - - - 1   0 1 0 0   0 1 1 f
	// SECBANK   1 1 1 1   - - - 1   0 1 0 0   1 0 1 S
	// NESTMODE  1 1 1 1   - - - 1   0 1 0 0   1 1 N 1
	// CALLR     1 1 1 1   - - - 1   0 1 1 -   - 0 0 1
	// DIVS      1 1 1 1   - - - 1   0 1 1 -   - 0 1 0
	// DIVQ      1 1 1 1   - - - 1   0 1 1 -   - 0 1 1
	// EXP       1 1 1 1   - - - 1   0 1 1 -   - 1 0 0

	U->m_icount -= 1; // Unknown count

	switch (op)
	{
	case 0xf146: case 0xf346: case 0xf546: case 0xf746: case 0xf946: case 0xfb46: case 0xfd46: case 0xff46:
		U->m_fra = 0;
		return;

	case 0xf147: case 0xf347: case 0xf547: case 0xf747: case 0xf947: case 0xfb47: case 0xfd47: case 0xff47:
		U->m_fra = 1;
		return;

	case 0xf14a: case 0xf34a: case 0xf54a: case 0xf74a: case 0xf94a: case 0xfb4a: case 0xfd4a: case 0xff4a:
		if (U->m_bnk)
		{
			SWAP32(U->m_r[REG_R1], U->m_secbank[REG_SR1]);
			SWAP32(U->m_r[REG_R2], U->m_secbank[REG_SR2]);
			SWAP32(U->m_r[REG_R3], U->m_secbank[REG_SR3]);
			SWAP32(U->m_r[REG_R4], U->m_secbank[REG_SR4]);
		}
		U->m_bnk = 0;
		return;

	case 0xf14b: case 0xf34b: case 0xf54b: case 0xf74b: case 0xf94b: case 0xfb4b: case 0xfd4b: case 0xff4b:
		if (U->m_bnk == 0)
		{
			SWAP32(U->m_r[REG_R1], U->m_secbank[REG_SR1]);
			SWAP32(U->m_r[REG_R2], U->m_secbank[REG_SR2]);
			SWAP32(U->m_r[REG_R3], U->m_secbank[REG_SR3]);
			SWAP32(U->m_r[REG_R4], U->m_secbank[REG_SR4]);
		}
		U->m_bnk = 1;
		return;

	case 0xf14d: case 0xf34d: case 0xf54d: case 0xf74d: case 0xf94d: case 0xfb4d: case 0xfd4d: case 0xff4d:
		U->m_ine = 0;
		return;

	case 0xf14f: case 0xf34f: case 0xf54f: case 0xf74f: case 0xf94f: case 0xfb4f: case 0xfd4f: case 0xff4f:
		U->m_ine = 1;
		return;

	case 0xf144: case 0xf344: case 0xf544: case 0xf744: case 0xf944: case 0xfb44: case 0xfd44: case 0xff44:
		U->m_fir_move = 1;
		return;

	case 0xf145: case 0xf345: case 0xf545: case 0xf745: case 0xf945: case 0xfb45: case 0xfd45: case 0xff45:
		U->m_fir_move = 0;
		return;

	case 0xf161: case 0xf361: case 0xf561: case 0xf761: case 0xf961: case 0xfb61: case 0xfd61: case 0xff61:
	case 0xf169: case 0xf369: case 0xf569: case 0xf769: case 0xf969: case 0xfb69: case 0xfd69: case 0xff69:
	case 0xf171: case 0xf371: case 0xf571: case 0xf771: case 0xf971: case 0xfb71: case 0xfd71: case 0xff71:
	case 0xf179: case 0xf379: case 0xf579: case 0xf779: case 0xf979: case 0xfb79: case 0xfd79: case 0xff79:
	{
		uint32_t addr = U->m_r[REG_R3] | ((U->m_r[REG_R4] & 0x3f) << 16);
		push(U, U->m_r[REG_PC], &U->m_r[REG_SP]);
		push(U, U->m_r[REG_SR], &U->m_r[REG_SP]);
		U->m_r[REG_PC] = addr & 0x0000ffff;
		U->m_r[REG_SR] &= 0xffc0;
		U->m_r[REG_SR] |= ((addr & 0x003f0000) >> 16);
		return;
	}

	case 0xf162: case 0xf362: case 0xf562: case 0xf762: case 0xf962: case 0xfb62: case 0xfd62: case 0xff62:
	case 0xf16a: case 0xf36a: case 0xf56a: case 0xf76a: case 0xf96a: case 0xfb6a: case 0xfd6a: case 0xff6a:
	case 0xf172: case 0xf372: case 0xf572: case 0xf772: case 0xf972: case 0xfb72: case 0xfd72: case 0xff72:
	case 0xf17a: case 0xf37a: case 0xf57a: case 0xf77a: case 0xf97a: case 0xfb7a: case 0xfd7a: case 0xff7a:

		unimplemented_opcode(U, op);
		return;

	case 0xf163: case 0xf363: case 0xf563: case 0xf763: case 0xf963: case 0xfb63: case 0xfd63: case 0xff63:
	case 0xf16b: case 0xf36b: case 0xf56b: case 0xf76b: case 0xf96b: case 0xfb6b: case 0xfd6b: case 0xff6b:
	case 0xf173: case 0xf373: case 0xf573: case 0xf773: case 0xf973: case 0xfb73: case 0xfd73: case 0xff73:
	case 0xf17b: case 0xf37b: case 0xf57b: case 0xf77b: case 0xf97b: case 0xfb7b: case 0xfd7b: case 0xff7b:
		execute_divq(U, op);
		return;

	case 0xf164: case 0xf364: case 0xf564: case 0xf764: case 0xf964: case 0xfb64: case 0xfd64: case 0xff64:
	case 0xf16c: case 0xf36c: case 0xf56c: case 0xf76c: case 0xf96c: case 0xfb6c: case 0xfd6c: case 0xff6c:
	case 0xf174: case 0xf374: case 0xf574: case 0xf774: case 0xf974: case 0xfb74: case 0xfd74: case 0xff74:
	case 0xf17c: case 0xf37c: case 0xf57c: case 0xf77c: case 0xf97c: case 0xfb7c: case 0xfd7c: case 0xff7c:
	{
		uint16_t r4 = U->m_r[REG_R4];

		if (r4 & 0x8000)
		{
			U->m_r[REG_R2] = countl_one16(r4) - 1;
		}
		else
		{
			U->m_r[REG_R2] = countl_zero16(r4) - 1;
		}

		return;
	}

	default:
		return execute_fxxx_101_group_base(U, op);
	}
}

static void execute_fxxx_101_group_base(unsp_t *U, uint16_t op)
{
	//                           |   | |
	// INT SET   1 1 1 1   - - - 1   0 1 0 0   0 0 F I
	// BREAK     1 1 1 1   - - - 1   0 1 1 -   - 0 0 0
	// NOP       1 1 1 1   - - - 1   0 1 1 -   - 1 0 1

	// IRQ       1 1 1 1   - - - 1   0 1 0 0   1 0 0 I
	// FIRQ      1 1 1 1   - - - 1   0 1 0 0   1 1 F 0

	U->m_icount -= 2;

	switch (op)
	{
	case 0xf140: case 0xf340: case 0xf540: case 0xf740: case 0xf940: case 0xfb40: case 0xfd40: case 0xff40:
		U->m_enable_irq = 0;
		U->m_enable_fiq = 0;
		return;

	case 0xf141: case 0xf341: case 0xf541: case 0xf741: case 0xf941: case 0xfb41: case 0xfd41: case 0xff41:
		U->m_enable_irq = 1;
		U->m_enable_fiq = 0;
		return;

	case 0xf142: case 0xf342: case 0xf542: case 0xf742: case 0xf942: case 0xfb42: case 0xfd42: case 0xff42:
		U->m_enable_irq = 0;
		U->m_enable_fiq = 1;
		return;

	case 0xf143: case 0xf343: case 0xf543: case 0xf743: case 0xf943: case 0xfb43: case 0xfd43: case 0xff43:
		U->m_enable_irq = 1;
		U->m_enable_fiq = 1;
		return;

	case 0xf144: case 0xf344: case 0xf544: case 0xf744: case 0xf944: case 0xfb44: case 0xfd44: case 0xff44:
		U->m_fir_move = 1;
		return;

	case 0xf145: case 0xf345: case 0xf545: case 0xf745: case 0xf945: case 0xfb45: case 0xfd45: case 0xff45:
		U->m_fir_move = 0;
		return;

	case 0xf160: case 0xf360: case 0xf560: case 0xf760: case 0xf960: case 0xfb60: case 0xfd60: case 0xff60:
	case 0xf168: case 0xf368: case 0xf568: case 0xf768: case 0xf968: case 0xfb68: case 0xfd68: case 0xff68:
	case 0xf170: case 0xf370: case 0xf570: case 0xf770: case 0xf970: case 0xfb70: case 0xfd70: case 0xff70:
	case 0xf178: case 0xf378: case 0xf578: case 0xf778: case 0xf978: case 0xfb78: case 0xfd78: case 0xff78:
		// break (call vector fff5?)
		unimplemented_opcode(U, op);
		return;

	case 0xf165: case 0xf365: case 0xf565: case 0xf765: case 0xf965: case 0xfb65: case 0xfd65: case 0xff65:
	case 0xf16d: case 0xf36d: case 0xf56d: case 0xf76d: case 0xf96d: case 0xfb6d: case 0xfd6d: case 0xff6d:
	case 0xf175: case 0xf375: case 0xf575: case 0xf775: case 0xf975: case 0xfb75: case 0xfd75: case 0xff75:
	case 0xf17d: case 0xf37d: case 0xf57d: case 0xf77d: case 0xf97d: case 0xfb7d: case 0xfd7d: case 0xff7d:
		// nothing
		return;

	// these are in code that otherwise seems like ISA1.0 / 1.1 (jak_disf for example) but spec says it's only in ISA 1.2?
	case 0xf148: case 0xf348: case 0xf548: case 0xf748: case 0xf948: case 0xfb48: case 0xfd48: case 0xff48:
		U->m_enable_irq = 0;
		return;

	case 0xf149: case 0xf349: case 0xf549: case 0xf749: case 0xf949: case 0xfb49: case 0xfd49: case 0xff49:
		U->m_enable_irq = 1;
		return;

	case 0xf14c: case 0xf34c: case 0xf54c: case 0xf74c: case 0xf94c: case 0xfb4c: case 0xfd4c: case 0xff4c:
		U->m_enable_fiq = 0;
		return;

	case 0xf14e: case 0xf34e: case 0xf54e: case 0xf74e: case 0xf94e: case 0xfb4e: case 0xfd4e: case 0xff4e:
		U->m_enable_fiq = 1;
		return;

	default:
		unimplemented_opcode(U, op);
		return;
	}

	return;
}

static inline void execute_fxxx_110_group(unsp_t *U, uint16_t op)
{
	//uint32_t len = 1;

	// some sources say this is FFc0, but smartfp clearly uses ff80
	// EXTOP   1 1 1 1   1 1 1 1   1 0 0 0   0 0 0 0    (+16 bit imm)
	if ((op == 0xff80) && U->iso >= 20)
	{
		return execute_extended_group(U, op);
	}

	//                         |   | |
	// signed * signed  (size 16,1,2,3,4,5,6,7)
	// MULS    1 1 1 1*  r r r 1*  1 0*s s   s r r r    (1* = sign bit, 1* = sign bit 0* = upper size bit)

	// MULS ss with upper size bit not set
	const uint16_t size = ((op >> 3) & 7) ? ((op >> 3) & 7) : 16;
	const uint16_t rd = (op >> 9) & 7;
	const uint16_t rs = op & 7;
	execute_muls_ss(U, rd, rs, size);
}

static void execute_muls_ss(unsp_t *U, const uint16_t rd, const uint16_t rs, const uint16_t size)
{
	execute_muls(U, rd, rs, size, 1);
}

/* MULS: sum of size products of [Rd++] and [Rs++] into R4:R3.  [Rs] is
   signed; [Rd] is signed for MULS ss and unsigned for MULS us. */
static void execute_muls(unsp_t *U, const uint16_t rd, const uint16_t rs, const uint16_t size, int rd_signed)
{
	const uint32_t rdv = U->m_r[rd];
	const uint32_t rsv = U->m_r[rs];
	int64_t lres = 0;
	uint16_t values[16];
	for (uint16_t i = 0; i < size; i++)
	{
		values[i] = read16(U, rdv + i);
		const uint16_t rhs = read16(U, rsv + i);
		const int64_t a = rd_signed ? (int64_t)(int16_t)values[i] : (int64_t)values[i];
		lres += a * (int16_t)rhs;
	}
	U->m_sb = 0;
	if (U->m_fir_move)
	{
		for (uint16_t i = size - 1; i > 0; i--)
		{
			write16(U, rdv + i, values[i - 1]);
		}
	}
	U->m_r[rd] += size;
	U->m_r[rs] += size;
	U->m_r[REG_R4] = (uint16_t)(lres >> 16);
	U->m_r[REG_R3] = (uint16_t)lres;
}

static inline void execute_fxxx_111_group(unsp_t *U, uint16_t op)
{
	//uint32_t len = 1;
	//                         |   | |


	// signed * signed  (size 8,9,10,11,12,13,14,15)
	// MULS    1 1 1 1*  r r r 1*  1 1*s s   s r r r    (1* = sign bit, 1* = sign bit 1* = upper size bit)

	// MULS ss with upper size bit set.
	const uint16_t rd = (op >> 9) & 7;
	const uint16_t rs = op & 7;
	execute_muls_ss(U, rd, rs, ((op >> 3) & 7) + 8);
}

static void execute_fxxx_group(unsp_t *U, uint16_t op)
{
	switch ((op & 0x01c0) >> 6)
	{
	case 0x0:
		return execute_fxxx_000_group(U, op);

	case 0x1:
		return execute_fxxx_001_group(U, op);

	case 0x2:
		return execute_fxxx_010_group(U, op);

	case 0x3:
		return execute_fxxx_011_group(U, op);

	case 0x4:
		return execute_fxxx_100_group(U, op);

	case 0x5:
		return execute_fxxx_101_group(U, op);

	case 0x6:
		return execute_fxxx_110_group(U, op);

	case 0x7:
		return execute_fxxx_111_group(U, op);

	}

	return;
}

static void execute_extended_group_base(unsp_t *U, uint16_t op)
{
	// shouldn't get here anyway

	unimplemented_opcode(U, op);
	return;
}

static void execute_extended_group(unsp_t *U, uint16_t op)
{
	uint16_t ximm = read16(U, UNSP_LPC);
	add_lpc(U, 1);

	switch ((ximm & 0x01f0) >> 4)
	{
	case 0x00: case 0x10:
	{
		// Ext Register
		// Ra = Ra op Rb
		// A  = B  op C
		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rb = (ximm & 0x000f) >> 0;
		uint8_t ra = (ximm & 0x0e00) >> 9;
		ra |= (ximm & 0x0100) >> 5;

		uint16_t b = U->m_r[ra];
		uint16_t c = U->m_r[rb];
		uint32_t lres;
		uint32_t storeaddr = b; // dest address for STORE

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &storeaddr, (ra != 7));

		if (write)
		{
			// a = Ra
			U->m_r[ra] = (uint16_t)lres;
		}

		return;
	}
	case 0x02:
	{
		// Ext Push/Pop
		if (ximm & 0x8000)
		{
			uint8_t rb = (ximm & 0x000f) >> 0;
			uint8_t size = (ximm & 0x7000) >> 12;
			uint8_t rx = (ximm & 0x0e00) >> 9;

			if (size == 0) size = 8;

			while (size--)
			{
				push(U, U->m_r[((rx--)&7) + 8], &U->m_r[rb]);
			}
			return;
		}
		else
		{
			uint8_t rb = (ximm & 0x000f) >> 0;
			uint8_t size = (ximm & 0x7000) >> 12;
			uint8_t rx = (ximm & 0x0e00) >> 9;

			if (size == 0) size = 8;

			while (size--)
			{
				U->m_r[((++rx)&7) + 8] = pop(U, &U->m_r[rb]);
			}
			return;
		}
		return;
	}
	case 0x04:  case 0x14:
	{
		uint16_t imm16_2 = read16(U, UNSP_LPC);
		add_lpc(U, 1);

		// Ra = Rb op IMM16
		// A  = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rb = (ximm & 0x000f) >> 0;
		uint8_t ra = (ximm & 0x0e00) >> 9;
		ra |= (ximm & 0x0100) >> 5;


		uint16_t b = U->m_r[rb];
		uint32_t lres;
		uint32_t storeaddr = 0;// U->m_r[ra]; // dest address for STORE (invalid anyway?)

		if (aluop == 0xd)
		{
			// store is invalid?
			unimplemented_opcode(U, op, ximm, imm16_2);
		}

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &imm16_2, &storeaddr, (ra != 7));

		if (write)
		{
			// a = Ra
			U->m_r[ra] = (uint16_t)lres;
		}

		return;
	}

	case 0x06:
	case 0x16:
	{
		uint16_t imm16_2 = read16(U, UNSP_LPC);
		add_lpc(U, 1);

		// Ra = Rb op [A16]
		// A  = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rb = (ximm & 0x000f) >> 0;
		uint8_t ra = (ximm & 0x0e00) >> 9;
		ra |= (ximm & 0x0100) >> 5;

		uint16_t b = U->m_r[rb];
		uint16_t c = read16(U, imm16_2);
		uint32_t storeaddr = imm16_2; // dest address for STORE
		uint32_t lres;

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &storeaddr, (ra != 7));

		if (write)
		{
			// a = Ra
			U->m_r[ra] = (uint16_t)lres;
		}

		return;
	}

	case 0x07:
	case 0x17:
	{
		uint16_t imm16_2 = read16(U, UNSP_LPC);
		add_lpc(U, 1);

		//[A16] = Ra op Rb
		// A    = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rb = (ximm & 0x000f) >> 0;
		uint8_t ra = (ximm & 0x0e00) >> 9;
		ra |= (ximm & 0x0100) >> 5;

		uint16_t a = imm16_2;
		uint16_t b = U->m_r[ra];
		uint16_t c = U->m_r[rb];
		uint32_t lres;
		uint32_t r2 = a;

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &r2, 1);

		if (write)
		{
			write16(U, imm16_2, lres);
		}

		return;
	}

	case 0x08: case 0x09: // Ext Indirect, Rx = Rx op [Ry@]
	case 0x0a: case 0x0b: // Ext Indirect, Rx = Rx op ds:[Ry@]
	{
		uint16_t r0 = 0;
		uint16_t r1 = 0;
		uint32_t r2 = 0;
		uint32_t lres = 0;

		uint16_t aluop = (ximm & 0xf000) >> 12;
		uint8_t ry = (ximm & 0x0007) + 8;
		uint8_t rx = ((ximm & 0x0e00) >> 9) + 8;
		uint8_t use_ds = BIT(ximm, 5);
		uint8_t form = (ximm & 0x0018) >> 3;

		r0 = U->m_r[rx];

		switch (form)
		{
			case 0x0: // Rx, [<ds:>Ry]
				r2 = use_ds ? UNSP_LREG_I(ry) : U->m_r[ry];
				if (aluop != 0x0d)
					r1 = read16(U, r2);
				break;
			case 0x1: // Rx, [<ds:>Ry--]
				r2 = use_ds ? UNSP_LREG_I(ry) : U->m_r[ry];
				if (aluop != 0x0d)
					r1 = read16(U, r2);
				U->m_r[ry] = (uint16_t)(U->m_r[ry] - 1);
				if (U->m_r[ry] == 0xffff && use_ds)
					U->m_r[REG_SR] -= 0x0400;
				break;
			case 0x2: // Rx, [<ds:>Ry++]
				r2 = use_ds ? UNSP_LREG_I(ry) : U->m_r[ry];
				if (aluop != 0x0d)
					r1 = read16(U, r2);
				U->m_r[ry] = (uint16_t)(U->m_r[ry] + 1);
				if (U->m_r[ry] == 0x0000 && use_ds)
					U->m_r[REG_SR] += 0x0400;
				break;
			case 0x3: // Rx, [<ds:>++Ry]
				U->m_r[ry] = (uint16_t)(U->m_r[ry] + 1);
				if (U->m_r[ry] == 0x0000 && use_ds)
					U->m_r[REG_SR] += 0x0400;
				r2 = use_ds ? UNSP_LREG_I(ry) : U->m_r[ry];
				if (aluop != 0x0d)
					r1 = read16(U, r2);
				break;
		}

		if (do_basic_alu_ops(U, aluop, &lres, &r0, &r1, &r2, (aluop != 7) ? 1 : 0))
		{
			U->m_r[rx] = (uint16_t)lres;
		}

		return;
	}
	case 0x18: case 0x19: case 0x1a: case 0x1b:
	{
		// Ext IM6
		// Rx = Rx op IM6
		// A  = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rx = (ximm & 0x0e00) >> 9;
		uint8_t imm6 = (ximm & 0x003f) >> 0;

		uint16_t b = U->m_r[rx + 8];
		uint16_t c = imm6;

		uint32_t storeaddr = 0; // dest address for STORE
		uint32_t lres;

		if (aluop == 0xd)
		{
			// store is invalid?
			unimplemented_opcode(U, op, ximm);
		}

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &storeaddr, 1);

		if (write)
		{
			// A = Rx
			U->m_r[rx + 8] = (uint16_t)lres;
		}

		return;
	}

	case 0x0c: case 0x0d: case 0x0e: case 0x0f:
	{
		// Ext Base+Disp6
		// Rx = Rx op [BP+IM6]
		// A  = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rx = (ximm & 0x0e00) >> 9;
		uint8_t imm6 = (ximm & 0x003f) >> 0;

		uint32_t addr = (uint16_t)(U->m_r[REG_BP] + (imm6 & 0x3f));

		uint16_t b = U->m_r[rx + 8];
		uint16_t c = read16(U, addr);

		uint32_t storeaddr = addr; // dest address for STORE
		uint32_t lres;

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &storeaddr, 1);

		if (write)
		{
			// A = Rx
			U->m_r[rx + 8] = (uint16_t)lres;
		}

		return;
	}

	case 0x1c: case 0x1d: case 0x1e: case 0x1f:
	{
		// Ext A6
		// Rx = Rx op [A6]
		// A  = B  op C

		uint8_t aluop = (ximm & 0xf000) >> 12;
		uint8_t rx = (ximm & 0x0e00) >> 9;
		uint8_t a6 = (ximm & 0x003f) >> 0;

		uint16_t b = U->m_r[rx + 8];
		uint16_t c = read16(U, a6);

		uint32_t storeaddr = a6; // dest address for STORE
		uint32_t lres;

		int write = do_basic_alu_ops(U, aluop, &lres, &b, &c, &storeaddr, 1);

		if (write)
		{
			// A = Rx
			U->m_r[rx + 8] = (uint16_t)lres;
		}

		return;
	}
	}

	// illegal?
	unimplemented_opcode(U, op, ximm);
	return;
}

void unsp_reset(unsp_t *U)
{
  int i;
  for (i = 0; i < 16; i++) U->m_r[i] = i < U->numregs ? 0 : 0xdeadbeef;
  U->m_r[REG_PC] = U->vec ? U->vec(U->user, 0x07) : read16(U, 0xfff0 + 0x7);
  U->m_enable_irq = U->m_enable_fiq = 0;
  U->m_fir_move = 1;
  U->m_sb = U->m_aq = U->m_fra = U->m_bnk = U->m_ine = 0;
  U->m_pri = 8;
  U->m_fiq = U->m_irq = U->m_sirq = 0;
  U->m_divq_bit = UINT_MAX;
}

void unsp_set_irq(unsp_t *U, int line, int state)
{
  U->m_sirq &= ~(1u << line);
  if (state) U->m_sirq |= 1u << line;
}

uint32_t unsp_pc(const unsp_t *U) { return UNSP_LPC; }

static int unsp_speed = 100;
void unsp_set_speed(int percent) { unsp_speed = percent > 0 ? percent : 100; }

int unsp_run(unsp_t *U, int cycles)
{
  /* cycles stays current after every instruction, so I/O reads see the time */
  const uint64_t base = U->cycles;
  const int sp = unsp_speed, budget = cycles * sp / 100;
  U->m_icount = budget;
  while (U->m_icount >= 0) {
    const uint32_t op = read16(U, UNSP_LPC);
    if (U->trace) U->trace(U->user, UNSP_LPC);
    add_lpc(U, 1);
    execute_one(U, op);
    U->cycles = base + (uint64_t)(budget - U->m_icount) * 100 / sp;
    if (op != 0x9a98) check_irqs(U);
  }
  return (int)(U->cycles - base);
}
