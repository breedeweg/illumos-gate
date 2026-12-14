/*
 * This file and its contents are supplied under the terms of the
 * Common Development and Distribution License ("CDDL"), version 1.0.
 * You may only use this file in accordance with the terms of version
 * 1.0 of the CDDL.
 *
 * A full copy of the text of the CDDL should have accompanied this
 * source.  A copy of the CDDL is also available via the Internet at
 * http://www.illumos.org/license/CDDL.
 */

/*
 * Changing a kernel instruction that another CPU may be executing.
 *
 * The architecture allows an instruction to be changed while another CPU
 * may execute it only if both the old and the new instruction are B, BL,
 * BRK, NOP, ISB, SVC, HVC or SMC (concurrent modification and execution of
 * instructions, in the Arm ARM).  hot_patch_kernel_text() is fine for those;
 * lockstat and sdt only switch between them.
 *
 * For any other pair (fbt puts a BRK in place of a prologue instruction or
 * a RET), hot_patch_kernel_text_stopped() holds every other ready CPU in a
 * cross-call, spinning with interrupts masked, while this CPU writes the
 * instruction and does the cache maintenance.  Each held CPU then executes
 * an ISB before it goes back to what it was doing.  pause_cpus() is not
 * enough for this: a paused CPU still takes interrupts above LOCK_LEVEL,
 * and runs their handlers.
 *
 * This CPU keeps interrupts masked from before it sends the cross-call until
 * every held CPU has left.  A held CPU may have been running a thread that
 * owns an adaptive mutex; an interrupt handler here that wanted it would see
 * the owner running and spin forever, and the patch would never finish.
 *
 * The hold goes out as a priority cross-call.  An ordinary one would make
 * this CPU wait in xc_serv() until its message came back, and while there
 * it would also serve other CPUs' messages: if a held CPU was the master of
 * an xc_sync() that includes this CPU, this CPU could never leave xc_serv().
 * xc_priority() sends the IPIs and returns.  A CPU checks for a priority
 * request before anything else, both when the IPI arrives and while it waits
 * in xc_serv() itself, and a CPU spinning on a lock still takes the IPI.
 *
 * The caller holds cpu_lock, so the set of ready CPUs can't change, and only
 * one patch is in progress at a time.
 */

#include <sys/types.h>
#include <sys/param.h>
#include <sys/sysmacros.h>
#include <sys/mman.h>
#include <sys/systm.h>
#include <sys/cpuvar.h>
#include <sys/x_call.h>
#include <sys/archsystm.h>
#include <sys/machsystm.h>
#include <sys/atomic.h>
#include <sys/debug.h>
#include <vm/as.h>
#include <vm/hat.h>
#include <vm/seg_kmem.h>

extern cpuset_t cpu_ready_set;	/* CPUs ready for cross-calls */

static volatile uint_t hot_patch_held;
static volatile uint_t hot_patch_go;
static volatile uint_t hot_patch_left;

/*
 * Runs on every other CPU.  Nothing in here may be patched by fbt, which
 * excludes it by name.
 */
/*ARGSUSED*/
static int
hot_patch_hold(xc_arg_t arg1, xc_arg_t arg2, xc_arg_t arg3)
{
	uint64_t daif = disable_interrupts();

	atomic_inc_uint(&hot_patch_held);
	while (hot_patch_go == 0)
		SMT_PAUSE();
	isb();
	atomic_inc_uint(&hot_patch_left);
	restore_interrupts(daif);

	return (0);
}

void
hot_patch_kernel_text_stopped(caddr_t iaddr, uint32_t new_instr)
{
	const uintptr_t pageoff = (uintptr_t)iaddr & PAGEOFFSET;
	caddr_t ipageaddr = iaddr - pageoff;
	caddr_t vaddr;
	page_t **ppp;
	cpuset_t set;
	uint_t others = 0;
	uint64_t daif;
	int c;

	ASSERT(MUTEX_HELD(&cpu_lock));
	ASSERT(IS_P2ALIGNED(iaddr, sizeof (uint32_t)));

	/*
	 * Map the page writable first, while we can still sleep.
	 */
	vaddr = vmem_alloc(heap_arena, PAGESIZE, VM_SLEEP);
	(void) as_pagelock(&kas, &ppp, ipageaddr, PAGESIZE, S_WRITE);
	hat_devload(kas.a_hat, vaddr, PAGESIZE,
	    hat_getpfnum(kas.a_hat, ipageaddr), PROT_READ | PROT_WRITE,
	    HAT_LOAD_LOCK | HAT_LOAD_NOCONSIST);

	kpreempt_disable();
	daif = disable_interrupts();

	set = cpu_ready_set;
	CPUSET_DEL(set, CPU->cpu_id);
	for (c = 0; c < NCPU; c++) {
		if (CPU_IN_SET(set, c))
			others++;
	}

	hot_patch_held = 0;
	hot_patch_go = 0;
	hot_patch_left = 0;
	membar_producer();

	if (others != 0) {
		xc_priority(0, 0, 0, CPUSET2BV(set), hot_patch_hold);
		while (hot_patch_held < others)
			SMT_PAUSE();
	}

	*(uint32_t *)(vaddr + pageoff) = new_instr;
	sync_icache(vaddr + pageoff, sizeof (uint32_t));
	sync_icache(iaddr, sizeof (uint32_t));
	hot_patch_go = 1;
	membar_producer();

	while (hot_patch_left < others)
		SMT_PAUSE();

	restore_interrupts(daif);
	kpreempt_enable();

	as_pageunlock(&kas, ppp, ipageaddr, PAGESIZE, S_WRITE);
	hat_unload(kas.a_hat, vaddr, PAGESIZE, HAT_UNLOAD_UNLOCK);
	vmem_free(heap_arena, vaddr, PAGESIZE);
}
