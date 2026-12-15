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
 * Copyright 2009 Sun Microsystems, Inc.  All rights reserved.
 * Use is subject to license terms.
 */

/*
 * The FBT provider for aarch64, after uts/intel/dtrace/fbt.c.
 */

#include <sys/modctl.h>
#include <sys/dtrace.h>
#include <sys/kobj.h>
#include <sys/stat.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/conf.h>

#include <sys/dtrace_impl.h>
#include <sys/sysmacros.h>
#include <sys/systm.h>
#include <sys/archsystm.h>
#include <sys/frame.h>
#include <sys/privregs.h>
#include <sys/sdt.h>

/*
 * The aarch64 FBT provider.
 *
 * A function is instrumented only if it sets up a frame record in one of the
 * two ways gcc does it:
 *
 *	stp	x29, x30, [sp, #-N]!		sub	sp, sp, #N
 *	mov	x29, sp				stp	x29, x30, [sp, #M]
 *						add	x29, sp, #M
 *
 * The entry probe is on the instruction that sets x29 ("mov x29, sp" is
 * "add x29, sp, #0").  At that point the frame record is stored and the
 * arguments are untouched, and the instruction is easy to emulate: x29 =
 * sp + M, on the saved registers.  (Emulating the stp would need a store
 * below the interrupted stack pointer, where the exception handler keeps the
 * saved registers, and a change of sp, which the return from an exception
 * to EL1 doesn't restore.)  Each ret is a return probe; trap() emulates it.
 *
 * Neither the prologue instruction nor ret may be changed while another CPU
 * might execute it, so the patching goes through
 * hot_patch_kernel_text_stopped(), which holds the other CPUs meanwhile.
 */

#define	FBT_PATCHVAL		0xd4200220	/* brk #0x11 */
#define	FBT_RET			0xd65f03c0	/* ret */

#define	FBT_STP_FP_LR_PRE_MASK	0xffc07fff	/* stp x29, x30, [sp, #imm]! */
#define	FBT_STP_FP_LR_PRE	0xa9807bfd
#define	FBT_STP_FP_LR_MASK	0xffc07fff	/* stp x29, x30, [sp, #imm] */
#define	FBT_STP_FP_LR		0xa9007bfd
#define	FBT_STP_IMM(i)		((((int32_t)((i) << 10)) >> 25) * 8)
#define	FBT_SUB_SP_MASK		0xff8003ff	/* sub sp, sp, #imm (lsl 12) */
#define	FBT_SUB_SP		0xd10003ff
#define	FBT_ADD_FP_SP_MASK	0xffc003ff	/* add x29, sp, #imm */
#define	FBT_ADD_FP_SP		0x910003fd
#define	FBT_ADDSUB_IMM(i)	\
	((((i) >> 10) & 0xfff) << (((i) & (1U << 22)) != 0 ? 12 : 0))

#define	FBT_ENTRY	"entry"
#define	FBT_RETURN	"return"
#define	FBT_ADDR2NDX(addr)	((((uintptr_t)(addr)) >> 2) & fbt_probetab_mask)
#define	FBT_PROBETAB_SIZE	0x8000		/* 32k entries -- 256K total */

/*
 * Frames between the probe site and dtrace_probe(): fbt_invop(),
 * dtrace_invop(), trap(), the exception handler's frame record for the saved
 * registers, and the probed function itself.  The last one is replaced by
 * the caller (cpu_dtrace_caller, the saved x30), as on x86: neither at the
 * entry probe nor at a ret is the probed function's frame record linked in.
 */
#define	FBT_AFRAMES	5

typedef struct fbt_probe {
	struct fbt_probe *fbtp_hashnext;
	uint32_t	*fbtp_patchpoint;
	int8_t		fbtp_rval;
	uint32_t	fbtp_patchval;
	uint32_t	fbtp_savedval;
	uintptr_t	fbtp_roffset;
	uintptr_t	fbtp_fpoff;	/* entry: x29 = sp + fbtp_fpoff */
	uintptr_t	fbtp_framesize;	/* entry: stack args at sp + this */
	dtrace_id_t	fbtp_id;
	char		*fbtp_name;
	struct modctl	*fbtp_ctl;
	int		fbtp_loadcnt;
	int		fbtp_symndx;
	int		fbtp_primary;
	struct fbt_probe *fbtp_next;
} fbt_probe_t;

static dev_info_t		*fbt_devi;
static dtrace_provider_id_t	fbt_id;
static fbt_probe_t		**fbt_probetab;
static int			fbt_probetab_size;
static int			fbt_probetab_mask;
static int			fbt_verbose = 0;

/*
 * The number of times an fbt probe was hit while this CPU was already in
 * fbt_invop() for another one.  That means a function that runs in probe
 * context is instrumented, and is missing from the exclusions below.
 */
static uint_t			fbt_recursed;

/*
 * Functions outside the dtrace module (and without a dtrace_ or kdi_ name)
 * that run in probe context or while fbt patches text, and that are plain C
 * functions with a frame record on aarch64.
 */
static const char *fbt_aarch64_excluded[] = {
	"trap",				/* the breakpoint lands here */
	"arch_timer_count",		/* dtrace_gethrtime() */
	"arch_timer_freq",		/* dtrace_gethrtime() */
	"read_cntvct",			/* arch_timer_count(), via a pointer */
	"read_cntpct",			/* arch_timer_count(), via a pointer */
	"read_cntfrq",			/* arch_timer_freq() */
	"hot_patch_kernel_text_stopped", /* patching */
	"hot_patch_hold",		/* the other CPUs while patching */
	"sync_icache",
	"clean_dcache_impl",
	NULL
};

static int
fbt_invop(uintptr_t addr, uintptr_t *stack, uintptr_t x0)
{
	struct regs *rp = (struct regs *)stack;
	fbt_probe_t *fbt = fbt_probetab[FBT_ADDR2NDX(addr)];

	for (; fbt != NULL; fbt = fbt->fbtp_hashnext) {
		if ((uintptr_t)fbt->fbtp_patchpoint != addr)
			continue;

		/*
		 * fbt_invop() runs with interrupts disabled, so it can only
		 * be entered again from probe context.  Don't fire the probe
		 * then (that would recurse until the stack overflows); just
		 * do what the instruction does.
		 */
		if (CPU->cpu_dtrace_caller != 0) {
			fbt_recursed++;
			if (fbt->fbtp_roffset == 0)
				rp->r_x29 = rp->r_sp + fbt->fbtp_fpoff;
			return (fbt->fbtp_rval);
		}

		CPU->cpu_dtrace_caller = rp->r_x30;

		if (fbt->fbtp_roffset == 0) {
			dtrace_probe(fbt->fbtp_id, rp->r_x0, rp->r_x1,
			    rp->r_x2, rp->r_x3, rp->r_x4);
			/*
			 * Emulate "add x29, sp, #fpoff".
			 */
			rp->r_x29 = rp->r_sp + fbt->fbtp_fpoff;
		} else {
			dtrace_probe(fbt->fbtp_id, fbt->fbtp_roffset,
			    rp->r_x0, 0, 0, 0);
		}

		CPU->cpu_dtrace_caller = 0;

		return (fbt->fbtp_rval);
	}

	return (0);
}

/*
 * Is this ret an SDT tail-call site?  krtld turns a tail call to a probe
 * (b __dtrace_probe_...) into a ret, and that ret is then SDT's patch point.
 * On x86 the site is a run of nops before the ret, so the two providers use
 * different instructions; here there is only the one, and an FBT return probe
 * on it would never fire (SDT claims the breakpoint) and would remove SDT's
 * breakpoint when disabled.  So such a ret is no return probe.
 */
static boolean_t
fbt_sdt_site(struct module *mp, uint32_t *instr)
{
	sdt_probedesc_t *sdpd;

	for (sdpd = mp->sdt_probes; sdpd != NULL; sdpd = sdpd->sdpd_next) {
		if (sdpd->sdpd_offset == (uintptr_t)instr)
			return (B_TRUE);
	}

	return (B_FALSE);
}

/*
 * If the function starts with one of the two frame setups, return the
 * instruction that sets x29, with the offset it adds to sp and the size of
 * the frame (the distance from sp there to the stack arguments).
 */
static uint32_t *
fbt_prologue(uint32_t *instr, uint32_t *limit, uintptr_t *fpoff,
    uintptr_t *framesize)
{
	int32_t off;

	if (instr + 2 <= limit &&
	    (instr[0] & FBT_STP_FP_LR_PRE_MASK) == FBT_STP_FP_LR_PRE &&
	    instr[1] == FBT_ADD_FP_SP) {
		off = FBT_STP_IMM(instr[0]);
		if (off >= 0)
			return (NULL);
		*fpoff = 0;
		*framesize = -off;
		return (&instr[1]);
	}

	if (instr + 3 <= limit &&
	    (instr[0] & FBT_SUB_SP_MASK) == FBT_SUB_SP &&
	    (instr[1] & FBT_STP_FP_LR_MASK) == FBT_STP_FP_LR &&
	    (instr[2] & FBT_ADD_FP_SP_MASK) == FBT_ADD_FP_SP) {
		off = FBT_STP_IMM(instr[1]);
		if (off < 0 || FBT_ADDSUB_IMM(instr[2]) != off)
			return (NULL);
		*fpoff = off;
		*framesize = FBT_ADDSUB_IMM(instr[0]);
		return (&instr[2]);
	}

	return (NULL);
}

/*ARGSUSED*/
static void
fbt_provide_module(void *arg, struct modctl *ctl)
{
	struct module *mp = ctl->mod_mp;
	char *str = mp->strings;
	int nsyms = mp->nsyms;
	Shdr *symhdr = mp->symhdr;
	char *modname = ctl->mod_modname;
	char *name;
	fbt_probe_t *fbt, *retfbt;
	size_t symsize;
	int i, j;

	/*
	 * Employees of dtrace and their families are ineligible.  Void
	 * where prohibited.
	 */
	if (strcmp(modname, "dtrace") == 0)
		return;

	if (ctl->mod_requisites != NULL) {
		struct modctl_list *list;

		list = (struct modctl_list *)ctl->mod_requisites;

		for (; list != NULL; list = list->modl_next) {
			if (strcmp(list->modl_modp->mod_modname, "dtrace") == 0)
				return;
		}
	}

	/*
	 * KMDB is ineligible for instrumentation -- it may execute in
	 * any context, including probe context.
	 */
	if (strcmp(modname, "kmdbmod") == 0)
		return;

	if (str == NULL || symhdr == NULL || symhdr->sh_addr == 0) {
		/*
		 * If this module doesn't (yet) have its string or symbol
		 * table allocated, clear out.
		 */
		return;
	}

	symsize = symhdr->sh_entsize;

	if (mp->fbt_nentries) {
		/*
		 * This module has some FBT entries allocated; we're afraid
		 * to screw with it.
		 */
		return;
	}

	for (i = 1; i < nsyms; i++) {
		uint32_t *instr, *limit, *entry;
		uintptr_t fpoff, framesize;
		Sym *sym = (Sym *)(symhdr->sh_addr + i * symsize);

		if (ELF_ST_TYPE(sym->st_info) != STT_FUNC)
			continue;

		/*
		 * Weak symbols are not candidates.  This could be made to
		 * work (where weak functions and their underlying function
		 * appear as two disjoint probes), but it's not simple.
		 */
		if (ELF_ST_BIND(sym->st_info) == STB_WEAK)
			continue;

		name = str + sym->st_name;

		if (strstr(name, "dtrace_") == name &&
		    strstr(name, "dtrace_safe_") != name) {
			/*
			 * Anything beginning with "dtrace_" may be called
			 * from probe context unless it explitly indicates
			 * that it won't be called from probe context by
			 * using the prefix "dtrace_safe_".
			 */
			continue;
		}

		if (strstr(name, "kdi_") == name ||
		    strstr(name, "_kdi_") != NULL) {
			/*
			 * Any function name beginning with "kdi_" or
			 * containing the string "_kdi_" is a part of the
			 * kernel debugger interface and may be called in
			 * arbitrary context -- including probe context.
			 */
			continue;
		}

		/*
		 * EFI runtime services run with the firmware's mappings.
		 */
		if (strstr(name, "efirt_") == name)
			continue;

		for (j = 0; fbt_aarch64_excluded[j] != NULL; j++) {
			if (strcmp(name, fbt_aarch64_excluded[j]) == 0)
				break;
		}
		if (fbt_aarch64_excluded[j] != NULL)
			continue;

		if (strcmp(name, "_init") == 0)
			continue;

		if (strcmp(name, "_fini") == 0)
			continue;

		if (sym->st_value == 0 ||
		    !IS_P2ALIGNED(sym->st_value, sizeof (uint32_t)))
			continue;

		instr = (uint32_t *)sym->st_value;
		limit = (uint32_t *)(sym->st_value +
		    P2ALIGN(sym->st_size, sizeof (uint32_t)));

		if ((entry = fbt_prologue(instr, limit, &fpoff,
		    &framesize)) == NULL) {
			/*
			 * No frame record set up in a way we know (a leaf
			 * function, or assembly): no probes.
			 */
			continue;
		}

		fbt = kmem_zalloc(sizeof (fbt_probe_t), KM_SLEEP);
		fbt->fbtp_name = name;
		fbt->fbtp_id = dtrace_probe_create(fbt_id, modname,
		    name, FBT_ENTRY, FBT_AFRAMES, fbt);
		fbt->fbtp_patchpoint = entry;
		fbt->fbtp_ctl = ctl;
		fbt->fbtp_loadcnt = ctl->mod_loadcnt;
		fbt->fbtp_rval = DTRACE_INVOP_NOP;
		fbt->fbtp_fpoff = fpoff;
		fbt->fbtp_framesize = framesize;
		fbt->fbtp_savedval = *entry;
		fbt->fbtp_patchval = FBT_PATCHVAL;

		fbt->fbtp_hashnext = fbt_probetab[FBT_ADDR2NDX(entry)];
		fbt->fbtp_symndx = i;
		fbt_probetab[FBT_ADDR2NDX(entry)] = fbt;

		mp->fbt_nentries++;

		/*
		 * Every ret in the function is a return probe, but for an SDT
		 * tail-call site (see fbt_sdt_site()).  gcc puts
		 * literal pools after the end of a function (its st_size), so
		 * everything in [st_value, st_value + st_size) is code.
		 */
		retfbt = NULL;
		for (instr = entry + 1; instr < limit; instr++) {
			if (*instr != FBT_RET || fbt_sdt_site(mp, instr))
				continue;

			fbt = kmem_zalloc(sizeof (fbt_probe_t), KM_SLEEP);
			fbt->fbtp_name = name;

			if (retfbt == NULL) {
				fbt->fbtp_id = dtrace_probe_create(fbt_id,
				    modname, name, FBT_RETURN, FBT_AFRAMES,
				    fbt);
			} else {
				retfbt->fbtp_next = fbt;
				fbt->fbtp_id = retfbt->fbtp_id;
			}

			retfbt = fbt;
			fbt->fbtp_patchpoint = instr;
			fbt->fbtp_ctl = ctl;
			fbt->fbtp_loadcnt = ctl->mod_loadcnt;
			fbt->fbtp_rval = DTRACE_INVOP_RET;
			fbt->fbtp_roffset =
			    (uintptr_t)instr - (uintptr_t)sym->st_value;
			fbt->fbtp_savedval = *instr;
			fbt->fbtp_patchval = FBT_PATCHVAL;
			fbt->fbtp_hashnext = fbt_probetab[FBT_ADDR2NDX(instr)];
			fbt->fbtp_symndx = i;
			fbt_probetab[FBT_ADDR2NDX(instr)] = fbt;

			mp->fbt_nentries++;
		}
	}
}

/*ARGSUSED*/
static void
fbt_destroy(void *arg, dtrace_id_t id, void *parg)
{
	fbt_probe_t *fbt = parg, *next, *hash, *last;
	struct modctl *ctl = fbt->fbtp_ctl;
	int ndx;

	do {
		if (ctl != NULL && ctl->mod_loadcnt == fbt->fbtp_loadcnt) {
			if ((ctl->mod_loadcnt == fbt->fbtp_loadcnt &&
			    ctl->mod_loaded)) {
				((struct module *)
				    (ctl->mod_mp))->fbt_nentries--;
			}
		}

		/*
		 * Now we need to remove this probe from the fbt_probetab.
		 */
		ndx = FBT_ADDR2NDX(fbt->fbtp_patchpoint);
		last = NULL;
		hash = fbt_probetab[ndx];

		while (hash != fbt) {
			ASSERT(hash != NULL);
			last = hash;
			hash = hash->fbtp_hashnext;
		}

		if (last != NULL) {
			last->fbtp_hashnext = fbt->fbtp_hashnext;
		} else {
			fbt_probetab[ndx] = fbt->fbtp_hashnext;
		}

		next = fbt->fbtp_next;
		kmem_free(fbt, sizeof (fbt_probe_t));

		fbt = next;
	} while (fbt != NULL);
}

static void
fbt_patch(fbt_probe_t *fbt, boolean_t on)
{
	for (; fbt != NULL; fbt = fbt->fbtp_next) {
		hot_patch_kernel_text_stopped((caddr_t)fbt->fbtp_patchpoint,
		    on ? fbt->fbtp_patchval : fbt->fbtp_savedval);
	}
}

/*ARGSUSED*/
static int
fbt_enable(void *arg, dtrace_id_t id, void *parg)
{
	fbt_probe_t *fbt = parg;
	struct modctl *ctl = fbt->fbtp_ctl;

	ctl->mod_nenabled++;

	if (!ctl->mod_loaded) {
		if (fbt_verbose) {
			cmn_err(CE_NOTE, "fbt is failing for probe %s "
			    "(module %s unloaded)",
			    fbt->fbtp_name, ctl->mod_modname);
		}

		return (0);
	}

	/*
	 * Now check that our modctl has the expected load count.  If it
	 * doesn't, this module must have been unloaded and reloaded -- and
	 * we're not going to touch it.
	 */
	if (ctl->mod_loadcnt != fbt->fbtp_loadcnt) {
		if (fbt_verbose) {
			cmn_err(CE_NOTE, "fbt is failing for probe %s "
			    "(module %s reloaded)",
			    fbt->fbtp_name, ctl->mod_modname);
		}

		return (0);
	}

	fbt_patch(fbt, B_TRUE);

	return (0);
}

/*ARGSUSED*/
static void
fbt_disable(void *arg, dtrace_id_t id, void *parg)
{
	fbt_probe_t *fbt = parg;
	struct modctl *ctl = fbt->fbtp_ctl;

	ASSERT(ctl->mod_nenabled > 0);
	ctl->mod_nenabled--;

	if (!ctl->mod_loaded || (ctl->mod_loadcnt != fbt->fbtp_loadcnt))
		return;

	fbt_patch(fbt, B_FALSE);
}

/*ARGSUSED*/
static void
fbt_suspend(void *arg, dtrace_id_t id, void *parg)
{
	fbt_probe_t *fbt = parg;
	struct modctl *ctl = fbt->fbtp_ctl;

	ASSERT(ctl->mod_nenabled > 0);

	if (!ctl->mod_loaded || (ctl->mod_loadcnt != fbt->fbtp_loadcnt))
		return;

	fbt_patch(fbt, B_FALSE);
}

/*ARGSUSED*/
static void
fbt_resume(void *arg, dtrace_id_t id, void *parg)
{
	fbt_probe_t *fbt = parg;
	struct modctl *ctl = fbt->fbtp_ctl;

	ASSERT(ctl->mod_nenabled > 0);

	if (!ctl->mod_loaded || (ctl->mod_loadcnt != fbt->fbtp_loadcnt))
		return;

	fbt_patch(fbt, B_TRUE);
}

/*ARGSUSED*/
static void
fbt_getargdesc(void *arg, dtrace_id_t id, void *parg, dtrace_argdesc_t *desc)
{
	fbt_probe_t *fbt = parg;
	struct modctl *ctl = fbt->fbtp_ctl;
	struct module *mp = ctl->mod_mp;
	ctf_file_t *fp = NULL, *pfp;
	ctf_funcinfo_t f;
	int error;
	ctf_id_t argv[32], type;
	int argc = sizeof (argv) / sizeof (ctf_id_t);
	const char *parent;

	if (!ctl->mod_loaded || (ctl->mod_loadcnt != fbt->fbtp_loadcnt))
		goto err;

	if (fbt->fbtp_roffset != 0 && desc->dtargd_ndx == 0) {
		(void) strcpy(desc->dtargd_native, "int");
		return;
	}

	if ((fp = ctf_modopen(mp, &error)) == NULL) {
		/*
		 * We have no CTF information for this module -- and therefore
		 * no args[] information.
		 */
		goto err;
	}

	/*
	 * If we have a parent container, we must manually import it.
	 */
	if ((parent = ctf_parent_name(fp)) != NULL) {
		struct modctl *mp = &modules;
		struct modctl *mod = NULL;

		/*
		 * We must iterate over all modules to find the module that
		 * is our parent.
		 */
		do {
			if (strcmp(mp->mod_modname, parent) == 0) {
				mod = mp;
				break;
			}
		} while ((mp = mp->mod_next) != &modules);

		if (mod == NULL)
			goto err;

		if ((pfp = ctf_modopen(mod->mod_mp, &error)) == NULL) {
			goto err;
		}

		if (ctf_import(fp, pfp) != 0) {
			ctf_close(pfp);
			goto err;
		}

		ctf_close(pfp);
	}

	if (ctf_func_info(fp, fbt->fbtp_symndx, &f) == CTF_ERR)
		goto err;

	if (fbt->fbtp_roffset != 0) {
		if (desc->dtargd_ndx > 1)
			goto err;

		ASSERT(desc->dtargd_ndx == 1);
		type = f.ctc_return;
	} else {
		if (desc->dtargd_ndx + 1 > f.ctc_argc)
			goto err;

		if (ctf_func_args(fp, fbt->fbtp_symndx, argc, argv) == CTF_ERR)
			goto err;

		type = argv[desc->dtargd_ndx];
	}

	if (ctf_type_name(fp, type, desc->dtargd_native,
	    DTRACE_ARGTYPELEN) != NULL) {
		ctf_close(fp);
		return;
	}
err:
	if (fp != NULL)
		ctf_close(fp);

	desc->dtargd_ndx = DTRACE_ARGNONE;
}

/*
 * Arguments 5 and up.  The probe fired through trap(), whose frame record
 * points at the saved registers: arguments 0-7 are in the saved x0-x7, and
 * the rest are on the stack, above the frame that the prologue allocated.
 */
/*ARGSUSED*/
static uint64_t
fbt_getarg(void *arg, dtrace_id_t id, void *parg, int argno, int aframes)
{
	fbt_probe_t *fbt = parg;
	struct frame *fp = (struct frame *)dtrace_getfp();
	struct regs *rp = NULL;
	uintptr_t *stack;
	uint64_t val;
	int i;

	for (i = 1; i <= aframes; i++) {
		fp = (struct frame *)fp->fr_savfp;
		if (fp->fr_savpc == (pc_t)dtrace_invop_callsite) {
			rp = (struct regs *)fp->fr_savfp;
			break;
		}
	}

	if (rp == NULL || fbt->fbtp_roffset != 0) {
		DTRACE_CPUFLAG_SET(CPU_DTRACE_ILLOP);
		return (0);
	}

	if (argno <= 7) {
		stack = (uintptr_t *)&rp->r_x0;
	} else {
		stack = (uintptr_t *)(rp->r_sp + fbt->fbtp_framesize);
		argno -= 8;
	}

	DTRACE_CPUFLAG_SET(CPU_DTRACE_NOFAULT);
	val = stack[argno];
	DTRACE_CPUFLAG_CLEAR(CPU_DTRACE_NOFAULT);

	return (val);
}

static dtrace_pattr_t fbt_attr = {
{ DTRACE_STABILITY_EVOLVING, DTRACE_STABILITY_EVOLVING, DTRACE_CLASS_ISA },
{ DTRACE_STABILITY_PRIVATE, DTRACE_STABILITY_PRIVATE, DTRACE_CLASS_UNKNOWN },
{ DTRACE_STABILITY_PRIVATE, DTRACE_STABILITY_PRIVATE, DTRACE_CLASS_UNKNOWN },
{ DTRACE_STABILITY_EVOLVING, DTRACE_STABILITY_EVOLVING, DTRACE_CLASS_ISA },
{ DTRACE_STABILITY_PRIVATE, DTRACE_STABILITY_PRIVATE, DTRACE_CLASS_ISA },
};

static dtrace_pops_t fbt_pops = {
	NULL,
	fbt_provide_module,
	fbt_enable,
	fbt_disable,
	fbt_suspend,
	fbt_resume,
	fbt_getargdesc,
	fbt_getarg,
	NULL,
	fbt_destroy
};

static void
fbt_cleanup(dev_info_t *devi)
{
	dtrace_invop_remove(fbt_invop);
	ddi_remove_minor_node(devi, NULL);
	kmem_free(fbt_probetab, fbt_probetab_size * sizeof (fbt_probe_t *));
	fbt_probetab = NULL;
	fbt_probetab_mask = 0;
}

static int
fbt_attach(dev_info_t *devi, ddi_attach_cmd_t cmd)
{
	switch (cmd) {
	case DDI_ATTACH:
		break;
	case DDI_RESUME:
		return (DDI_SUCCESS);
	default:
		return (DDI_FAILURE);
	}

	if (fbt_probetab_size == 0)
		fbt_probetab_size = FBT_PROBETAB_SIZE;

	fbt_probetab_mask = fbt_probetab_size - 1;
	fbt_probetab =
	    kmem_zalloc(fbt_probetab_size * sizeof (fbt_probe_t *), KM_SLEEP);

	dtrace_invop_add(fbt_invop);

	if (ddi_create_minor_node(devi, "fbt", S_IFCHR, 0,
	    DDI_PSEUDO, 0) == DDI_FAILURE ||
	    dtrace_register("fbt", &fbt_attr, DTRACE_PRIV_KERNEL, NULL,
	    &fbt_pops, NULL, &fbt_id) != 0) {
		fbt_cleanup(devi);
		return (DDI_FAILURE);
	}

	ddi_report_dev(devi);
	fbt_devi = devi;

	return (DDI_SUCCESS);
}

static int
fbt_detach(dev_info_t *devi, ddi_detach_cmd_t cmd)
{
	switch (cmd) {
	case DDI_DETACH:
		break;
	case DDI_SUSPEND:
		return (DDI_SUCCESS);
	default:
		return (DDI_FAILURE);
	}

	if (dtrace_unregister(fbt_id) != 0)
		return (DDI_FAILURE);

	fbt_cleanup(devi);

	return (DDI_SUCCESS);
}

/*ARGSUSED*/
static int
fbt_info(dev_info_t *dip, ddi_info_cmd_t infocmd, void *arg, void **result)
{
	int error;

	switch (infocmd) {
	case DDI_INFO_DEVT2DEVINFO:
		*result = (void *)fbt_devi;
		error = DDI_SUCCESS;
		break;
	case DDI_INFO_DEVT2INSTANCE:
		*result = (void *)0;
		error = DDI_SUCCESS;
		break;
	default:
		error = DDI_FAILURE;
	}
	return (error);
}

/*ARGSUSED*/
static int
fbt_open(dev_t *devp, int flag, int otyp, cred_t *cred_p)
{
	return (0);
}

static struct cb_ops fbt_cb_ops = {
	fbt_open,		/* open */
	nodev,			/* close */
	nulldev,		/* strategy */
	nulldev,		/* print */
	nodev,			/* dump */
	nodev,			/* read */
	nodev,			/* write */
	nodev,			/* ioctl */
	nodev,			/* devmap */
	nodev,			/* mmap */
	nodev,			/* segmap */
	nochpoll,		/* poll */
	ddi_prop_op,		/* cb_prop_op */
	0,			/* streamtab  */
	D_NEW | D_MP		/* Driver compatibility flag */
};

static struct dev_ops fbt_ops = {
	DEVO_REV,		/* devo_rev */
	0,			/* refcnt */
	fbt_info,		/* get_dev_info */
	nulldev,		/* identify */
	nulldev,		/* probe */
	fbt_attach,		/* attach */
	fbt_detach,		/* detach */
	nodev,			/* reset */
	&fbt_cb_ops,		/* driver operations */
	NULL,			/* bus operations */
	nodev,			/* dev power */
	ddi_quiesce_not_needed,		/* quiesce */
};

/*
 * Module linkage information for the kernel.
 */
static struct modldrv modldrv = {
	&mod_driverops,		/* module type (this is a pseudo driver) */
	"Function Boundary Tracing",	/* name of module */
	&fbt_ops,		/* driver ops */
};

static struct modlinkage modlinkage = {
	MODREV_1,
	(void *)&modldrv,
	NULL
};

int
_init(void)
{
	return (mod_install(&modlinkage));
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&modlinkage, modinfop));
}

int
_fini(void)
{
	return (mod_remove(&modlinkage));
}
