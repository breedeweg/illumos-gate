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
 * Copyright (c) 1999, 2010, Oracle and/or its affiliates. All rights reserved.
 */

#include <sys/types.h>
#include <sys/time.h>
#include <sys/atomic.h>
#include <sys/regset.h>
#include <sys/privregs.h>
#include <sys/cpuvar.h>
#include <sys/machcpuvar.h>
#include <sys/archsystm.h>
#include <sys/cpc_pcbe.h>
#include <sys/cpc_impl.h>
#include <sys/x_call.h>
#include <sys/cmn_err.h>
#include <sys/cmt.h>
#include <sys/spl.h>
#include <sys/bitext.h>
#include <sys/cpuid.h>
#include <sys/cpuinfo.h>
#include <sys/kcpc.h>
#include <sys/avintr.h>
#include <sys/byteorder.h>
#include <sys/promif.h>
#include <sys/prom_plat.h>
#include <sys/sunddi.h>
#include <sys/syspic.h>
#include <sys/syspic_impl.h>

extern int kcpc_counts_include_idle; /* Project Private /etc/system variable */

/*
 * Set once the PMU's overflow interrupt goes to kcpc_hw_overflow_intr().
 * The back end offers overflow notification (CPC_CAP_OVERFLOW_INTERRUPT)
 * only then.
 */
int kcpc_hw_overflow_intr_installed;

/*
 * The overflow interrupt is a PPI, the same on every CPU.  A device tree
 * gives it in the PMU node as "interrupts" = <type number flags>, type 1 for
 * a PPI.  Only the generic compatible string is looked for: QEMU's virt
 * machine has it, and device trees that name only a core's PMU (such as
 * "arm,cortex-a76-pmu") get no interrupt for now.  On ACPI systems each
 * CPU's GICC entry in the MADT has the interrupt's GSIV, which for a PPI is
 * its INTID; the one of the CPU the back end loads on is used, as the
 * handler is registered once for all.  Without the interrupt, counting works
 * as before and only overflow notification is missing.
 *
 * The level is the one x86 uses for its counter overflow vector: high, but
 * below the cross-call level, as kcpc_hw_overflow_intr() expects.  It is
 * registered the way syspic_impl.h describes for DDI interrupts: the state
 * from syspic_get_state(), which returns with syspic_intrs_lock held, the
 * trigger mode, add_avintr(), then the lock dropped.
 */
#define	PMU_INTR_IPL		14
#define	PMU_INTR_TYPE_PPI	1
#define	PMU_GIC_PPI_BASE	16
#define	PMU_GIC_SPI_BASE	32

/*
 * The INTID of the overflow interrupt, or -1 if there is none.
 */
static int
kcpc_hw_pmu_intid(void)
{
#ifdef _USE_FDT
	pnode_t node;
	uint32_t cells[3];

	node = prom_fdt_find_compatible(prom_rootnode(), "arm,armv8-pmuv3");
	if (node <= 0 ||
	    prom_getproplen(node, "interrupts") != (int)sizeof (cells))
		return (-1);

	(void) prom_getprop(node, "interrupts", (caddr_t)cells);
	if (ntohl(cells[0]) != PMU_INTR_TYPE_PPI)
		return (-1);

	return (PMU_GIC_PPI_BASE + (int)ntohl(cells[1]));
#else
	uint32_t gsiv = CPU->cpu_m.mcpu_ci->ci_pmu_gsiv;

	if (gsiv < PMU_GIC_PPI_BASE || gsiv >= PMU_GIC_SPI_BASE)
		return (-1);
	return ((int)gsiv);
#endif
}

static void
kcpc_hw_add_ovf_intr(void)
{
	syspic_intr_state_t *state;
	int intid;

	if (kcpc_hw_overflow_intr_installed)
		return;

	if ((intid = kcpc_hw_pmu_intid()) < 0)
		return;

	state = syspic_get_state(intid);
	state->si_edge_triggered = B_FALSE;
	state->si_prio = PMU_INTR_IPL;

	if (syspic_config_irq(intid, B_FALSE) != DDI_SUCCESS ||
	    add_avintr(NULL, PMU_INTR_IPL, (avfunc)kcpc_hw_overflow_intr,
	    "pmu", intid, NULL, NULL, NULL, NULL) == 0) {
		syspic_remove_state(intid);
		mutex_exit(&syspic_intrs_lock);
		cmn_err(CE_WARN, "!cpc: no overflow interrupt (INTID %d)",
		    intid);
		return;
	}
	mutex_exit(&syspic_intrs_lock);
	kcpc_hw_overflow_intr_installed = 1;
}

/*
 * Load the performance counter back end for this CPU.  The name comes from
 * the Main ID Register: pcbe.ARM.<implementer>.<part>.<variant>, and kcpc
 * tries the shorter names down to pcbe.ARM, the generic PMUv3 back end.  A
 * back end for one CPU model can then be added without changing this.
 */
int
kcpc_hw_load_pcbe(void)
{
	uint64_t midr = CPU->cpu_m.mcpu_midr;

	/* Before the back end loads: it looks at the result. */
	kcpc_hw_add_ovf_intr();

	return (kcpc_pcbe_tryload("ARM", (uint_t)MIDR_IMPL(midr),
	    (uint_t)MIDR_PART(midr), (uint_t)bitx64(midr, 23, 20)));
}

void
kcpc_hw_init(cpu_t *cp)
{
	kthread_t *t = cp->cpu_idle_thread;

	mutex_init(&cp->cpu_cpc_ctxlock, "cpu_cpc_ctxlock", MUTEX_DEFAULT, 0);

	if (kcpc_counts_include_idle)
		return;

	kcpc_idle_ctxop_install(t, cp);
}

void
kcpc_hw_fini(cpu_t *cp)
{
	ASSERT(cp->cpu_idle_thread == NULL);

	mutex_destroy(&cp->cpu_cpc_ctxlock);
}

/*
 * Each CPU has its own PMU: nothing is shared between hardware threads, so
 * there is nothing to refuse when binding to a CPU or counting an LWP.
 */
int
kcpc_hw_cpu_hook(processorid_t cpuid, ulong_t *kcpc_cpumap)
{
	return (0);
}

int
kcpc_hw_lwp_hook(void)
{
	return (0);
}
