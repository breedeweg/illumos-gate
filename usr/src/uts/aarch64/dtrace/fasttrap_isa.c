/*
 * CDDL HEADER START
 *
 * The contents of this file are subject to the terms of the
 * Common Development and Distribution License (the "License").
 * You may not use this file except in compliance with the License.
 *
 * You can obtain a copy of the license at usr/src/OPENSOLARIS.LICENSE
 * or http://www.opensolaris.org/os/licensing.
 * See the License for the specific language governing permissions
 * and limitations under the License.
 *
 * When distributing Covered Code, include this CDDL HEADER in each
 * file and include the License file at usr/src/OPENSOLARIS.LICENSE.
 * If applicable, add the following below this CDDL HEADER, with the
 * fields enclosed by brackets "[]" replaced with your own identifying
 * information: Portions Copyright [yyyy] [name of copyright owner]
 *
 * CDDL HEADER END
 */

/*
 * Copyright 2008 Sun Microsystems, Inc.  All rights reserved.
 * Use is subject to license terms.
 */

/*
 * The ISA part of the fasttrap (pid and USDT) provider for aarch64, after
 * uts/intel/dtrace/fasttrap_isa.c.
 *
 * A tracepoint replaces an instruction with "svc #T_DTRACE_PID"
 * (FASTTRAP_INSTR), which brings the thread to fasttrap_pid_probe() with
 * the pc after the svc.  After firing the probes, the replaced instruction
 * has to take effect:
 *
 * - Instructions whose effect depends on the pc, or that change the flow of
 *   control (b, bl, b.cond, cbz/cbnz, tbz/tbnz, br, blr, ret, adr, adrp and
 *   ldr literal), are emulated here from the saved registers.
 *
 * - Anything else is executed out of line, in the two words libc reserves
 *   for this immediately below the thread pointer (ul_dinstr and ul_dftret
 *   in the ulwp_t, or the PT_SUNWDTRACE segment before libc has set up the
 *   thread): the original instruction, followed by "svc #T_DTRACE_RET"
 *   (FASTTRAP_RET_INSTR).  That second trap ends in dtrace_user_probe(),
 *   which fires any return probes and continues at the instruction after
 *   the tracepoint.  Unlike x86 there is no room for a jump back, so every
 *   instruction executed out of line costs a second trap, and t_dtrace_scrpc
 *   and t_dtrace_astpc are the same address (see dtrace_safe_defer_signal()
 *   in armv8/os/dtrace_subr.c).
 *
 * Load and store exclusive instructions are never traced: every trap
 * clears the exclusive monitor, so a store exclusive after a traced
 * instruction would always fail, and a retry loop would never end.  For the
 * same reason, an offset probe on an instruction between a load exclusive
 * and its store exclusive makes that loop spin forever.
 */

#include <sys/fasttrap_isa.h>
#include <sys/fasttrap_impl.h>
#include <sys/dtrace.h>
#include <sys/dtrace_impl.h>
#include <sys/cmn_err.h>
#include <sys/regset.h>
#include <sys/privregs.h>
#include <sys/sysmacros.h>
#include <sys/trap.h>
#include <sys/archsystm.h>
#include <sys/controlregs.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/debug.h>

/*
 * Instruction encodings.
 */
#define	OP_B_MASK		0x7c000000	/* b, bl */
#define	OP_B			0x14000000
#define	OP_BL_BIT		0x80000000
#define	OP_BCOND_MASK		0xff000000	/* b.cond, bc.cond */
#define	OP_BCOND		0x54000000
#define	OP_CBZ_MASK		0x7e000000	/* cbz, cbnz */
#define	OP_CBZ			0x34000000
#define	OP_TBZ_MASK		0x7e000000	/* tbz, tbnz */
#define	OP_TBZ			0x36000000
#define	OP_NZ_BIT		0x01000000	/* cbnz, tbnz */
#define	OP_BRANCH_REG_MASK	0xfe000000	/* br, blr, ret and others */
#define	OP_BRANCH_REG		0xd6000000
#define	OP_RN_MASK		0xfffffc1f
#define	OP_BR			0xd61f0000
#define	OP_BLR			0xd63f0000
#define	OP_RET			0xd65f0000
#define	OP_ADR_MASK		0x1f000000	/* adr, adrp */
#define	OP_ADR			0x10000000
#define	OP_ADRP_BIT		0x80000000
#define	OP_LDR_LIT_MASK		0x3b000000	/* ldr, ldrsw, prfm literal */
#define	OP_LDR_LIT		0x18000000
#define	OP_LDR_LIT_SIMD_BIT	0x04000000
#define	OP_EXCL_MASK		0x3f800000	/* ld*xr, st*xr, ld*xp, st*xp */
#define	OP_EXCL			0x08000000
#define	OP_BRK_MASK		0xffe0001f
#define	OP_BRK			0xd4200000

#define	OP_RT(i)		((i) & 0x1f)
#define	OP_RN(i)		(((i) >> 5) & 0x1f)

/*
 * Sign-extend the low "bits" bits of "v".
 */
#define	SEXT(v, bits)		\
	((int64_t)((uint64_t)(v) << (64 - (bits))) >> (64 - (bits)))

#define	OP_IMM26(i)		SEXT(((i) & 0x3ffffff) << 2, 28)
#define	OP_IMM19(i)		SEXT((((i) >> 5) & 0x7ffff) << 2, 21)
#define	OP_IMM14(i)		SEXT((((i) >> 5) & 0x3fff) << 2, 16)

/*
 * x0-x30 are consecutive in struct regs; register 31 reads as zero.
 */
CTASSERT(offsetof(struct regs, r_x30) - offsetof(struct regs, r_x0) ==
    30 * sizeof (greg_t));

static uint64_t
fasttrap_getreg64(struct regs *rp, uint_t reg)
{
	if (reg == 31)
		return (0);
	return ((&rp->r_x0)[reg]);
}

static void
fasttrap_setreg64(struct regs *rp, uint_t reg, uint64_t value)
{
	if (reg != 31)
		(&rp->r_x0)[reg] = value;
}

/*
 * Evaluate a condition code against the NZCV flags in the saved SPSR.
 */
static int
fasttrap_cond(uint64_t spsr, uint_t cond)
{
	int n = (spsr >> 31) & 1;
	int z = (spsr >> 30) & 1;
	int c = (spsr >> 29) & 1;
	int v = (spsr >> 28) & 1;
	int r;

	switch (cond >> 1) {
	case 0:
		r = z;				/* eq, ne */
		break;
	case 1:
		r = c;				/* cs, cc */
		break;
	case 2:
		r = n;				/* mi, pl */
		break;
	case 3:
		r = v;				/* vs, vc */
		break;
	case 4:
		r = c && !z;			/* hi, ls */
		break;
	case 5:
		r = n == v;			/* ge, lt */
		break;
	case 6:
		r = n == v && !z;		/* gt, le */
		break;
	default:
		return (1);			/* al, nv */
	}

	return ((cond & 1) ? !r : r);
}

static uint64_t
fasttrap_anarg(struct regs *rp, int argno)
{
	uint64_t value;
	uintptr_t *stack;

	/*
	 * The first eight arguments are in x0-x7, the rest on the stack.
	 */
	if (argno < 8)
		return ((&rp->r_x0)[argno]);

	stack = (uintptr_t *)rp->r_sp;
	DTRACE_CPUFLAG_SET(CPU_DTRACE_NOFAULT);
	value = dtrace_fulword(&stack[argno - 8]);
	DTRACE_CPUFLAG_CLEAR(CPU_DTRACE_NOFAULT | CPU_DTRACE_BADADDR);

	return (value);
}

/*ARGSUSED*/
int
fasttrap_tracepoint_init(proc_t *p, fasttrap_tracepoint_t *tp, uintptr_t pc,
    fasttrap_probe_type_t type)
{
	uint32_t instr;

	if (!IS_P2ALIGNED(pc, sizeof (instr)))
		return (-1);

	if (uread(p, &instr, sizeof (instr), pc) != 0)
		return (-1);

	tp->ftt_instr = instr;

	/*
	 * Don't trace our own trap instructions or a debugger's breakpoint,
	 * nor a load or store exclusive (see the comment at the top).
	 */
	if (instr == FASTTRAP_INSTR || instr == FASTTRAP_RET_INSTR ||
	    (instr & OP_BRK_MASK) == OP_BRK ||
	    (instr & OP_EXCL_MASK) == OP_EXCL)
		return (-1);

	if ((instr & OP_B_MASK) == OP_B) {
		tp->ftt_type = (instr & OP_BL_BIT) ?
		    FASTTRAP_T_BL : FASTTRAP_T_B;
	} else if ((instr & OP_BCOND_MASK) == OP_BCOND) {
		tp->ftt_type = FASTTRAP_T_B_COND;
	} else if ((instr & OP_CBZ_MASK) == OP_CBZ) {
		tp->ftt_type = FASTTRAP_T_CBZ;
	} else if ((instr & OP_TBZ_MASK) == OP_TBZ) {
		tp->ftt_type = FASTTRAP_T_TBZ;
	} else if ((instr & OP_BRANCH_REG_MASK) == OP_BRANCH_REG) {
		switch (instr & OP_RN_MASK) {
		case OP_BR:
			tp->ftt_type = FASTTRAP_T_BR;
			break;
		case OP_BLR:
			tp->ftt_type = FASTTRAP_T_BLR;
			break;
		case OP_RET:
			tp->ftt_type = FASTTRAP_T_RET;
			break;
		default:
			/*
			 * The pointer-authenticating forms, and eret and drps
			 * (undefined at EL0).
			 */
			return (-1);
		}
	} else if ((instr & OP_ADR_MASK) == OP_ADR) {
		tp->ftt_type = FASTTRAP_T_ADR;
	} else if ((instr & OP_LDR_LIT_MASK) == OP_LDR_LIT) {
		/*
		 * A literal load into a SIMD&FP register would have to be
		 * emulated into the saved FP state; compilers rarely emit
		 * one, so don't trace it.
		 */
		if (instr & OP_LDR_LIT_SIMD_BIT)
			return (-1);
		tp->ftt_type = FASTTRAP_T_LDR_LITERAL;
	} else {
		tp->ftt_type = FASTTRAP_T_COMMON;
	}

	return (0);
}

int
fasttrap_tracepoint_install(proc_t *p, fasttrap_tracepoint_t *tp)
{
	fasttrap_instr_t instr = FASTTRAP_INSTR;

	if (uwrite(p, &instr, sizeof (instr), tp->ftt_pc) != 0)
		return (-1);

	return (0);
}

int
fasttrap_tracepoint_remove(proc_t *p, fasttrap_tracepoint_t *tp)
{
	fasttrap_instr_t instr;

	/*
	 * Distinguish between read or write failures and a changed
	 * instruction.
	 */
	if (uread(p, &instr, sizeof (instr), tp->ftt_pc) != 0)
		return (0);
	if (instr != FASTTRAP_INSTR)
		return (0);
	if (uwrite(p, &tp->ftt_instr, sizeof (instr), tp->ftt_pc) != 0)
		return (-1);

	return (0);
}

static void
fasttrap_return_common(struct regs *rp, uintptr_t pc, pid_t pid,
    uintptr_t new_pc)
{
	fasttrap_tracepoint_t *tp;
	fasttrap_bucket_t *bucket;
	fasttrap_id_t *id;
	kmutex_t *pid_mtx;
	dtrace_icookie_t cookie;

	pid_mtx = &cpu_core[CPU->cpu_id].cpuc_pid_lock;
	mutex_enter(pid_mtx);
	bucket = &fasttrap_tpoints.fth_table[FASTTRAP_TPOINTS_INDEX(pid, pc)];

	for (tp = bucket->ftb_data; tp != NULL; tp = tp->ftt_next) {
		if (pid == tp->ftt_pid && pc == tp->ftt_pc &&
		    tp->ftt_proc->ftpc_acount != 0)
			break;
	}

	/*
	 * Don't sweat it if we can't find the tracepoint again; unlike
	 * when we're in fasttrap_pid_probe(), finding the tracepoint here
	 * is not essential to the correct execution of the process.
	 */
	if (tp == NULL) {
		mutex_exit(pid_mtx);
		return;
	}

	for (id = tp->ftt_retids; id != NULL; id = id->fti_next) {
		/*
		 * If there's a branch that could act as a return site, we
		 * need to trace it, and check here if the program counter is
		 * external to the function.
		 */
		if (tp->ftt_type != FASTTRAP_T_RET &&
		    new_pc - id->fti_probe->ftp_faddr <
		    id->fti_probe->ftp_fsize)
			continue;

		/*
		 * By the time a function returns it has restored the frame
		 * pointer and link register of its caller, as at the entry:
		 * the caller is in the link register.  Tell ustack().
		 */
		cookie = dtrace_interrupt_disable();
		DTRACE_CPUFLAG_SET(CPU_DTRACE_ENTRY);
		dtrace_probe(id->fti_probe->ftp_id,
		    pc - id->fti_probe->ftp_faddr,
		    rp->r_x0, rp->r_x1, 0, 0);
		DTRACE_CPUFLAG_CLEAR(CPU_DTRACE_ENTRY);
		dtrace_interrupt_enable(cookie);
	}

	mutex_exit(pid_mtx);
}

static void
fasttrap_sigsegv(proc_t *p, kthread_t *t, uintptr_t addr)
{
	sigqueue_t *sqp = kmem_zalloc(sizeof (sigqueue_t), KM_SLEEP);

	sqp->sq_info.si_signo = SIGSEGV;
	sqp->sq_info.si_code = SEGV_MAPERR;
	sqp->sq_info.si_addr = (caddr_t)addr;

	mutex_enter(&p->p_lock);
	sigaddqa(p, t, sqp);
	mutex_exit(&p->p_lock);

	if (t != NULL)
		aston(t);
}

static ulong_t
fasttrap_fulword_noerr(const void *uaddr)
{
	ulong_t ret;

	if (fasttrap_fulword(uaddr, &ret) == 0)
		return (ret);

	return (0);
}

static void
fasttrap_usdt_args(fasttrap_probe_t *probe, struct regs *rp, int argc,
    uintptr_t *argv)
{
	int i, x, cap = MIN(argc, probe->ftp_nargs);
	uintptr_t *stack = (uintptr_t *)rp->r_sp;

	for (i = 0; i < cap; i++) {
		x = probe->ftp_argmap[i];

		if (x < 8)
			argv[i] = (&rp->r_x0)[x];
		else
			argv[i] = fasttrap_fulword_noerr(&stack[x - 8]);
	}

	for (; i < argc; i++) {
		argv[i] = 0;
	}
}

/*
 * Make the two instructions just written to the user scratch space visible
 * to instruction fetches on every CPU: the thread may be preempted and run
 * them elsewhere.  Both words are in one cache line.
 */
static int
fasttrap_sync_scratch(uintptr_t addr)
{
	label_t ljb;

	if (on_fault(&ljb)) {
		no_fault();
		return (-1);
	}

	__asm__ __volatile__(
	    "dc	cvau, %0\n\t"
	    "dsb	ish\n\t"
	    "ic	ivau, %0\n\t"
	    "dsb	ish\n\t"
	    "isb"
	    : : "r" (addr) : "memory");

	no_fault();
	return (0);
}

int
fasttrap_pid_probe(struct regs *rp)
{
	proc_t *p = curproc;
	uintptr_t pc = rp->r_pc - sizeof (fasttrap_instr_t);
	uintptr_t npc = pc + sizeof (fasttrap_instr_t);
	uintptr_t new_pc = 0;
	fasttrap_bucket_t *bucket;
	kmutex_t *pid_mtx;
	fasttrap_tracepoint_t *tp, tp_local;
	pid_t pid;
	dtrace_icookie_t cookie;
	uint_t is_enabled = 0;
	uint32_t instr;

	/*
	 * It's possible that a user (in a veritable orgy of bad planning)
	 * could redirect this thread's flow of control before it reached the
	 * return probe fasttrap. In this case we need to kill the process
	 * since it's in a unrecoverable state.
	 */
	if (curthread->t_dtrace_step) {
		ASSERT(curthread->t_dtrace_on);
		fasttrap_sigtrap(p, curthread, pc);
		return (0);
	}

	/*
	 * Clear all user tracing flags.
	 */
	curthread->t_dtrace_ft = 0;
	curthread->t_dtrace_pc = 0;
	curthread->t_dtrace_npc = 0;
	curthread->t_dtrace_scrpc = 0;
	curthread->t_dtrace_astpc = 0;

	/*
	 * Treat a child created by a call to vfork(2) as if it were its
	 * parent. We know that there's only one thread of control in such a
	 * process: this one.
	 */
	while (p->p_flag & SVFORK) {
		p = p->p_parent;
	}

	pid = p->p_pid;
	pid_mtx = &cpu_core[CPU->cpu_id].cpuc_pid_lock;
	mutex_enter(pid_mtx);
	bucket = &fasttrap_tpoints.fth_table[FASTTRAP_TPOINTS_INDEX(pid, pc)];

	/*
	 * Lookup the tracepoint that the process just hit.
	 */
	for (tp = bucket->ftb_data; tp != NULL; tp = tp->ftt_next) {
		if (pid == tp->ftt_pid && pc == tp->ftt_pc &&
		    tp->ftt_proc->ftpc_acount != 0)
			break;
	}

	/*
	 * If we couldn't find a matching tracepoint, either a tracepoint has
	 * been inserted without using the pid<pid> ioctl interface (see
	 * fasttrap_ioctl), or somehow we have mislaid this tracepoint.
	 */
	if (tp == NULL) {
		mutex_exit(pid_mtx);
		return (-1);
	}

	/*
	 * Set the program counter to the address of the traced instruction
	 * so that it looks right in ustack() output.
	 */
	rp->r_pc = pc;

	if (tp->ftt_ids != NULL) {
		fasttrap_id_t *id;

		for (id = tp->ftt_ids; id != NULL; id = id->fti_next) {
			fasttrap_probe_t *probe = id->fti_probe;

			if (id->fti_ptype == DTFTP_ENTRY) {
				/*
				 * We note that this was an entry probe to
				 * help ustack() find the first caller.
				 */
				cookie = dtrace_interrupt_disable();
				DTRACE_CPUFLAG_SET(CPU_DTRACE_ENTRY);
				dtrace_probe(probe->ftp_id, rp->r_x0,
				    rp->r_x1, rp->r_x2, rp->r_x3, rp->r_x4);
				DTRACE_CPUFLAG_CLEAR(CPU_DTRACE_ENTRY);
				dtrace_interrupt_enable(cookie);
			} else if (id->fti_ptype == DTFTP_IS_ENABLED) {
				/*
				 * Note that in this case, we don't call
				 * dtrace_probe() since it's only an
				 * artificial probe meant to change the flow
				 * of control so that it encounters the true
				 * probe.
				 */
				is_enabled = 1;
			} else if (probe->ftp_argmap == NULL) {
				dtrace_probe(probe->ftp_id, rp->r_x0,
				    rp->r_x1, rp->r_x2, rp->r_x3, rp->r_x4);
			} else {
				uintptr_t t[5];

				fasttrap_usdt_args(probe, rp,
				    sizeof (t) / sizeof (t[0]), t);

				dtrace_probe(probe->ftp_id, t[0], t[1],
				    t[2], t[3], t[4]);
			}
		}
	}

	/*
	 * We're about to do a bunch of work so we cache a local copy of
	 * the tracepoint to emulate the instruction, and then find the
	 * tracepoint again later if we need to light up any return probes.
	 */
	tp_local = *tp;
	mutex_exit(pid_mtx);
	tp = &tp_local;
	instr = tp->ftt_instr;

	/*
	 * If there's an is-enabled probe connected to this tracepoint it
	 * means that there was a "mov x0, #0" instruction that was placed
	 * there by DTrace when the binary was linked. As this probe is, in
	 * fact, enabled, we need to stuff 1 into x0. Accordingly, we can
	 * bypass all the instruction emulation logic since we know the
	 * inevitable result.
	 */
	if (is_enabled) {
		rp->r_x0 = 1;
		new_pc = npc;
		goto done;
	}

	switch (tp->ftt_type) {
	case FASTTRAP_T_RET:
	case FASTTRAP_T_BR:
		new_pc = fasttrap_getreg64(rp, OP_RN(instr));
		break;

	case FASTTRAP_T_BLR:
		new_pc = fasttrap_getreg64(rp, OP_RN(instr));
		rp->r_x30 = npc;
		break;

	case FASTTRAP_T_B:
		new_pc = pc + OP_IMM26(instr);
		break;

	case FASTTRAP_T_BL:
		new_pc = pc + OP_IMM26(instr);
		rp->r_x30 = npc;
		break;

	case FASTTRAP_T_B_COND:
		if (fasttrap_cond(rp->r_spsr, instr & 0xf))
			new_pc = pc + OP_IMM19(instr);
		else
			new_pc = npc;
		break;

	case FASTTRAP_T_CBZ:
	{
		uint64_t value = fasttrap_getreg64(rp, OP_RT(instr));

		if ((instr & 0x80000000) == 0)
			value = (uint32_t)value;

		if ((value != 0) == ((instr & OP_NZ_BIT) != 0))
			new_pc = pc + OP_IMM19(instr);
		else
			new_pc = npc;
		break;
	}

	case FASTTRAP_T_TBZ:
	{
		uint_t bit = ((instr >> 26) & 0x20) | ((instr >> 19) & 0x1f);
		uint64_t value = fasttrap_getreg64(rp, OP_RT(instr));

		if ((((value >> bit) & 1) != 0) == ((instr & OP_NZ_BIT) != 0))
			new_pc = pc + OP_IMM14(instr);
		else
			new_pc = npc;
		break;
	}

	case FASTTRAP_T_ADR:
	{
		int64_t imm = SEXT((((instr >> 5) & 0x7ffff) << 2) |
		    ((instr >> 29) & 0x3), 21);

		if (instr & OP_ADRP_BIT) {
			fasttrap_setreg64(rp, OP_RT(instr),
			    (pc & ~(uintptr_t)0xfff) + (imm << 12));
		} else {
			fasttrap_setreg64(rp, OP_RT(instr), pc + imm);
		}
		new_pc = npc;
		break;
	}

	case FASTTRAP_T_LDR_LITERAL:
	{
		uintptr_t addr = pc + OP_IMM19(instr);
		uint32_t value32;
		ulong_t value64;
		int ret = 0;

		switch (instr >> 30) {
		case 0:				/* ldr wt */
			ret = fasttrap_fuword32((void *)addr, &value32);
			if (ret == 0)
				fasttrap_setreg64(rp, OP_RT(instr), value32);
			break;
		case 1:				/* ldr xt */
			ret = fasttrap_fulword((void *)addr, &value64);
			if (ret == 0)
				fasttrap_setreg64(rp, OP_RT(instr), value64);
			break;
		case 2:				/* ldrsw xt */
			ret = fasttrap_fuword32((void *)addr, &value32);
			if (ret == 0) {
				fasttrap_setreg64(rp, OP_RT(instr),
				    (uint64_t)(int64_t)(int32_t)value32);
			}
			break;
		default:			/* prfm */
			break;
		}

		if (ret != 0) {
			fasttrap_sigsegv(p, curthread, addr);
			new_pc = pc;
			break;
		}

		new_pc = npc;
		break;
	}

	case FASTTRAP_T_COMMON:
	{
		uintptr_t tpidr = read_tpidr_el0();
		uintptr_t addr = tpidr - 2 * sizeof (fasttrap_instr_t);
		fasttrap_instr_t scratch[2];

		/*
		 * Execute the instruction out of line, in the words below
		 * the thread pointer (see the comment at the top), followed
		 * by a trap back into the kernel.
		 */
		scratch[0] = instr;
		scratch[1] = FASTTRAP_RET_INSTR;

		if (tpidr < sizeof (scratch) ||
		    fasttrap_copyout(scratch, (void *)addr,
		    sizeof (scratch)) != 0 ||
		    fasttrap_sync_scratch(addr) != 0) {
			fasttrap_sigtrap(p, curthread, pc);
			new_pc = pc;
			break;
		}

		curthread->t_dtrace_scrpc = addr;
		curthread->t_dtrace_astpc = addr;
		curthread->t_dtrace_pc = pc;
		curthread->t_dtrace_npc = npc;
		curthread->t_dtrace_step = 1;
		if (tp->ftt_retids != NULL)
			curthread->t_dtrace_ret = 1;
		curthread->t_dtrace_on = 1;
		new_pc = addr;
		break;
	}

	default:
		panic("fasttrap: mishandled an instruction");
	}

done:
	/*
	 * If there were no return probes when we first found the tracepoint,
	 * we should feel no obligation to honor any return probes that were
	 * subsequently enabled -- they'll just have to wait until the next
	 * time around.
	 */
	if (tp->ftt_retids != NULL) {
		/*
		 * We need to wait until the results of the instruction are
		 * apparent before invoking any return probes. If this
		 * instruction was emulated we can just call
		 * fasttrap_return_common(); if it needs to be executed, we
		 * need to wait until the user thread returns to the kernel.
		 */
		if (tp->ftt_type != FASTTRAP_T_COMMON) {
			fasttrap_return_common(rp, pc, pid, new_pc);
		} else {
			ASSERT(curthread->t_dtrace_ret != 0);
			ASSERT(curthread->t_dtrace_pc == pc);
			ASSERT(curthread->t_dtrace_scrpc != 0);
			ASSERT(new_pc == curthread->t_dtrace_astpc);
		}
	}

	rp->r_pc = new_pc;

	return (0);
}

int
fasttrap_return_probe(struct regs *rp)
{
	proc_t *p = curproc;
	uintptr_t pc = curthread->t_dtrace_pc;
	uintptr_t npc = curthread->t_dtrace_npc;

	curthread->t_dtrace_pc = 0;
	curthread->t_dtrace_npc = 0;
	curthread->t_dtrace_scrpc = 0;
	curthread->t_dtrace_astpc = 0;

	/*
	 * Treat a child created by a call to vfork(2) as if it were its
	 * parent. We know that there's only one thread of control in such a
	 * process: this one.
	 */
	while (p->p_flag & SVFORK) {
		p = p->p_parent;
	}

	/*
	 * We set rp->r_pc to the address of the traced instruction so
	 * that it appears to dtrace_probe() that we're on the original
	 * instruction, and so that the user can't easily detect our
	 * complex web of lies. dtrace_return_probe() (our caller)
	 * will correctly set the pc after we return.
	 */
	rp->r_pc = pc;

	fasttrap_return_common(rp, pc, p->p_pid, npc);

	return (0);
}

/*ARGSUSED*/
uint64_t
fasttrap_pid_getarg(void *arg, dtrace_id_t id, void *parg, int argno,
    int aframes)
{
	return (fasttrap_anarg(ttolwp(curthread)->lwp_regs, argno));
}

/*ARGSUSED*/
uint64_t
fasttrap_usdt_getarg(void *arg, dtrace_id_t id, void *parg, int argno,
    int aframes)
{
	return (fasttrap_anarg(ttolwp(curthread)->lwp_regs, argno));
}
