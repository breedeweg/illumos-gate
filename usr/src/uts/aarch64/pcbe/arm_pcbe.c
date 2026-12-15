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
 * Performance counter back end for the Arm Performance Monitors Extension,
 * version 3 (PMUv3).  This is the generic back end, pcbe.ARM: it uses only
 * what the architecture defines, and offers the common architectural events
 * that the CPU says it implements (PMCEID0_EL0 and PMCEID1_EL0).
 *
 * Counters
 *
 *	Before PMUv3p5 the event counters are 32 bits wide, and at a few GHz
 *	they wrap in seconds.  So event counters are used in pairs: the even
 *	counter counts the event and the odd one counts the CHAIN event, the
 *	even counter's overflows, which makes a 64-bit counter without an
 *	overflow interrupt.  With N event counters (PMCR_EL0.N, 6 on a
 *	Cortex-A76) that gives N / 2 64-bit counters, up to ARM_PCBE_MAXPAIRS.
 *	The cycle counter, PMCCNTR_EL0, is 64 bits wide with PMCR_EL0.LC set.
 *
 *	KVM emulates CHAIN with the host perf event behind the even counter:
 *	when that event overflows, the host's handler increments the odd
 *	counter.  It takes the first overflow period from the counter's value
 *	S (2^32 - S), but each later one from the perf event's own count,
 *	which started at 0 when the counter was written.  So after the first
 *	wrap the odd counter is incremented whenever the low half passes S
 *	again, not 0, and a value of 0 gives a period of 0: an event that never
 *	overflows.  arm_pcbe_program() therefore always writes 1 into a pair:
 *	then the increments stay within a few events of the real wraps.  The
 *	configuration keeps the value written (apc_hwpic) apart from the count
 *	(apc_rawpic), and only differences of the hardware value are added to
 *	the count, so it stays exact.
 *
 *	The odd counter may also lag the even counter's wrap until the host's
 *	handler runs.  A read in that window is 2^32 too low, so
 *	arm_pcbe_sample() adds 2^32 to a pair that reads up to 2^32 lower than
 *	the hardware value it last saw: a counter that counts never goes back,
 *	except when the whole pair wraps, which leaves it almost 2^64 lower.
 *
 *	pic0 .. pic(n-1)	the chained pairs (counters 0/1, 2/3, 4/5)
 *	pic(n)			the cycle counter, for cpu_cycles only
 *
 * Events are named after the Arm Architecture Reference Manual's names, in
 * lower case, and there are the PAPI generic names libcpc knows.  Any other
 * event can be given by number (for example 0x40), which is written to the
 * event type register as it is.
 *
 * Filtering: CPC_COUNT_USER counts EL0, CPC_COUNT_SYSTEM counts EL1.  EL2 is
 * never counted (PMEVTYPER<n>_EL0.NSH is clear).
 *
 * Overflow interrupts
 *
 *	If the platform delivers the PMU's interrupt to kcpc
 *	(kcpc_hw_overflow_intr_installed, see cpc_subr.c), a request may ask
 *	for overflow notification (CPC_OVF_NOTIFY_EMT): its counter is written
 *	with the request's preset rather than 1, and the interrupt is enabled
 *	for the odd counter of its pair, which overflows when the 64-bit count
 *	does, or for the cycle counter.  A preset whose low half is 0 is
 *	written as preset + 1, one event early, because KVM would never let
 *	that pair overflow (see above).  For the same reason an overflow more
 *	than 2^32 events away may come late by up to the low half of the
 *	preset; one that is closer, such as every overflow DTrace's cpc
 *	provider asks for, comes exactly.  PMOVSSET says which counter
 *	overflowed, so the back end claims CPC_CAP_OVERFLOW_PRECISE as well.
 */

#include <sys/types.h>
#include <sys/param.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/sysmacros.h>
#include <sys/cmn_err.h>
#include <sys/kmem.h>
#include <sys/modctl.h>
#include <sys/sunddi.h>
#include <sys/sdt.h>
#include <sys/bitext.h>
#include <sys/controlregs.h>
#include <sys/cpc_impl.h>
#include <sys/cpc_pcbe.h>

#define	PMCR_E			(1UL << 0)	/* enable all counters */
#define	PMCR_P			(1UL << 1)	/* reset the event counters */
#define	PMCR_C			(1UL << 2)	/* reset the cycle counter */
#define	PMCR_LC			(1UL << 6)	/* 64-bit cycle counter */
#define	PMCR_N(pmcr)		((uint_t)bitx64(pmcr, 15, 11))

#define	PMEVTYPER_P		(1UL << 31)	/* don't count at EL1 */
#define	PMEVTYPER_U		(1UL << 30)	/* don't count at EL0 */
#define	PMEVTYPER_EVTCOUNT	0xffffUL	/* the event number */

#define	PMCNT_CYCLES		(1UL << 31)	/* PMCCNTR in the enable regs */
#define	PMCNT_ALL		0xffffffffUL

#define	ID_AA64DFR0_PMUVER(dfr)	((uint_t)bitx64(dfr, 11, 8))
#define	PMUVER_NONE		0x0
#define	PMUVER_IMPDEF		0xf

#define	ARM_EV_CHAIN		0x1e
#define	ARM_EV_CPU_CYCLES	0x11

#define	ARM_PCBE_MAXPAIRS	3
#define	ARM_PCBE_MAXPICS	(ARM_PCBE_MAXPAIRS + 1)

#define	ARM_PCBE_ISB()		__asm__ __volatile__("isb":::"memory")

typedef struct arm_event {
	const char	*ae_name;
	uint_t		ae_num;
} arm_event_t;

/*
 * The common architectural and microarchitectural events, 0x00 to 0x3f.
 * SW_INCR (0x00) and CHAIN (0x1e) are left out: one counts writes to a
 * register nothing writes, and the other is how the pairs are built.
 */
static const arm_event_t arm_events[] = {
	{ "l1i_cache_refill",		0x01 },
	{ "l1i_tlb_refill",		0x02 },
	{ "l1d_cache_refill",		0x03 },
	{ "l1d_cache",			0x04 },
	{ "l1d_tlb_refill",		0x05 },
	{ "ld_retired",			0x06 },
	{ "st_retired",			0x07 },
	{ "inst_retired",		0x08 },
	{ "exc_taken",			0x09 },
	{ "exc_return",			0x0a },
	{ "cid_write_retired",		0x0b },
	{ "pc_write_retired",		0x0c },
	{ "br_immed_retired",		0x0d },
	{ "br_return_retired",		0x0e },
	{ "unaligned_ldst_retired",	0x0f },
	{ "br_mis_pred",		0x10 },
	{ "cpu_cycles",			0x11 },
	{ "br_pred",			0x12 },
	{ "mem_access",			0x13 },
	{ "l1i_cache",			0x14 },
	{ "l1d_cache_wb",		0x15 },
	{ "l2d_cache",			0x16 },
	{ "l2d_cache_refill",		0x17 },
	{ "l2d_cache_wb",		0x18 },
	{ "bus_access",			0x19 },
	{ "memory_error",		0x1a },
	{ "inst_spec",			0x1b },
	{ "ttbr_write_retired",		0x1c },
	{ "bus_cycles",			0x1d },
	{ "l1d_cache_allocate",		0x1f },
	{ "l2d_cache_allocate",		0x20 },
	{ "br_retired",			0x21 },
	{ "br_mis_pred_retired",	0x22 },
	{ "stall_frontend",		0x23 },
	{ "stall_backend",		0x24 },
	{ "l1d_tlb",			0x25 },
	{ "l1i_tlb",			0x26 },
	{ "l2i_cache",			0x27 },
	{ "l2i_cache_refill",		0x28 },
	{ "l3d_cache_allocate",		0x29 },
	{ "l3d_cache_refill",		0x2a },
	{ "l3d_cache",			0x2b },
	{ "l3d_cache_wb",		0x2c },
	{ "l2d_tlb_refill",		0x2d },
	{ "l2i_tlb_refill",		0x2e },
	{ "l2d_tlb",			0x2f },
	{ "l2i_tlb",			0x30 },
	{ "remote_access",		0x31 },
	{ "ll_cache",			0x32 },
	{ "ll_cache_miss",		0x33 },
	{ "dtlb_walk",			0x34 },
	{ "itlb_walk",			0x35 },
	{ "ll_cache_rd",		0x36 },
	{ "ll_cache_miss_rd",		0x37 },
	{ "remote_access_rd",		0x38 },
	{ "l1d_cache_lmiss_rd",		0x39 },
	{ "op_retired",			0x3a },
	{ "op_spec",			0x3b },
	{ "stall",			0x3c },
	{ "stall_slot_backend",		0x3d },
	{ "stall_slot_frontend",	0x3e },
	{ "stall_slot",			0x3f },
	{ NULL,				0 }
};

static const arm_event_t arm_generic_events[] = {
	{ "PAPI_tot_cyc",		0x11 },
	{ "PAPI_tot_ins",		0x08 },
	{ "PAPI_br_ins",		0x21 },
	{ "PAPI_br_msp",		0x22 },
	{ "PAPI_l1_dca",		0x04 },
	{ "PAPI_l1_dcm",		0x03 },
	{ "PAPI_l1_ica",		0x14 },
	{ "PAPI_l1_icm",		0x01 },
	{ "PAPI_l2_dca",		0x16 },
	{ "PAPI_l2_dcm",		0x17 },
	{ "PAPI_tlb_dm",		0x05 },
	{ "PAPI_tlb_im",		0x02 },
	{ NULL,				0 }
};

typedef struct arm_pcbe_config {
	uint_t		apc_picno;
	uint64_t	apc_evtyper;	/* event and filter (cycles: filter) */
	uint64_t	apc_rawpic;	/* the count at the last sample */
	uint64_t	apc_hwpic;	/* the counter's value then */
	boolean_t	apc_ovf;	/* overflow interrupt wanted */
} arm_pcbe_config_t;

static uint_t arm_npairs;		/* chained 64-bit event counters */
static uint_t arm_cycpic;		/* pic number of the cycle counter */
static pcbe_ops_t arm_pcbe_ops;
static uint64_t arm_ceid;		/* bit n: common event n is there */
static char *arm_evlist;		/* events for the chained pairs */
static size_t arm_evlist_sz;
static char arm_cyclist[] = "cpu_cycles,PAPI_tot_cyc";

static const char arm_pcbe_impl_str[] = "Arm PMUv3";
static const char arm_pcbe_cpuref_str[] = "See the chapter \"The Performance "
	"Monitors Extension\" in the Arm Architecture Reference Manual for "
	"A-profile architecture, and the Technical Reference Manual of the "
	"processor for its implementation defined events";

/*
 * The event counters and their type registers have the counter number in the
 * register name.  Only the counters of the pairs are ever used.
 */
static uint32_t
arm_read_evcntr(uint_t n)
{
	uint64_t v;

	switch (n) {
	case 0:
		__asm__ __volatile__("mrs %0, pmevcntr0_el0":"=r"(v));
		break;
	case 1:
		__asm__ __volatile__("mrs %0, pmevcntr1_el0":"=r"(v));
		break;
	case 2:
		__asm__ __volatile__("mrs %0, pmevcntr2_el0":"=r"(v));
		break;
	case 3:
		__asm__ __volatile__("mrs %0, pmevcntr3_el0":"=r"(v));
		break;
	case 4:
		__asm__ __volatile__("mrs %0, pmevcntr4_el0":"=r"(v));
		break;
	case 5:
		__asm__ __volatile__("mrs %0, pmevcntr5_el0":"=r"(v));
		break;
	default:
		panic("arm_pcbe: no event counter %u", n);
	}
	return ((uint32_t)v);
}

static void
arm_write_evcntr(uint_t n, uint32_t val)
{
	uint64_t v = val;

	switch (n) {
	case 0:
		__asm__ __volatile__("msr pmevcntr0_el0, %0"::"r"(v));
		break;
	case 1:
		__asm__ __volatile__("msr pmevcntr1_el0, %0"::"r"(v));
		break;
	case 2:
		__asm__ __volatile__("msr pmevcntr2_el0, %0"::"r"(v));
		break;
	case 3:
		__asm__ __volatile__("msr pmevcntr3_el0, %0"::"r"(v));
		break;
	case 4:
		__asm__ __volatile__("msr pmevcntr4_el0, %0"::"r"(v));
		break;
	case 5:
		__asm__ __volatile__("msr pmevcntr5_el0, %0"::"r"(v));
		break;
	default:
		panic("arm_pcbe: no event counter %u", n);
	}
}

static void
arm_write_evtyper(uint_t n, uint64_t v)
{
	switch (n) {
	case 0:
		__asm__ __volatile__("msr pmevtyper0_el0, %0"::"r"(v));
		break;
	case 1:
		__asm__ __volatile__("msr pmevtyper1_el0, %0"::"r"(v));
		break;
	case 2:
		__asm__ __volatile__("msr pmevtyper2_el0, %0"::"r"(v));
		break;
	case 3:
		__asm__ __volatile__("msr pmevtyper3_el0, %0"::"r"(v));
		break;
	case 4:
		__asm__ __volatile__("msr pmevtyper4_el0, %0"::"r"(v));
		break;
	case 5:
		__asm__ __volatile__("msr pmevtyper5_el0, %0"::"r"(v));
		break;
	default:
		panic("arm_pcbe: no event counter %u", n);
	}
}

/*
 * Read a chained pair as one 64-bit value.  The pair keeps counting, so read
 * the high half again and retry if the low half wrapped in between.
 */
static uint64_t
arm_read_pair(uint_t pair)
{
	uint32_t hi, lo;

	do {
		hi = arm_read_evcntr(2 * pair + 1);
		lo = arm_read_evcntr(2 * pair);
	} while (hi != arm_read_evcntr(2 * pair + 1));

	return (((uint64_t)hi << 32) | lo);
}

static uint64_t
arm_pairs_mask(void)
{
	return ((1ULL << arm_npairs) - 1);
}

static boolean_t
arm_event_present(uint_t num)
{
	return (num < 64 && (arm_ceid & (1ULL << num)) != 0);
}

static const arm_event_t *
arm_find_event(const arm_event_t *tab, const char *name)
{
	for (; tab->ae_name != NULL; tab++) {
		if (strcmp(tab->ae_name, name) == 0)
			return (tab);
	}
	return (NULL);
}

/*
 * Map an event name to its number.  Returns B_FALSE for a name that is
 * neither a known event the CPU has nor a number.
 */
static boolean_t
arm_event_number(const char *event, uint_t *nump, boolean_t *rawp)
{
	const arm_event_t *evp;
	long num;

	*rawp = B_FALSE;
	if ((evp = arm_find_event(arm_events, event)) != NULL ||
	    (evp = arm_find_event(arm_generic_events, event)) != NULL) {
		if (!arm_event_present(evp->ae_num))
			return (B_FALSE);
		*nump = evp->ae_num;
		return (B_TRUE);
	}

	if (ddi_strtol(event, NULL, 0, &num) != 0 || num < 0 ||
	    num > PMEVTYPER_EVTCOUNT || num == ARM_EV_CHAIN)
		return (B_FALSE);

	*nump = (uint_t)num;
	*rawp = B_TRUE;
	return (B_TRUE);
}

static void
arm_evlist_add(char **pp, const char *name)
{
	size_t n = strlen(name);

	bcopy(name, *pp, n);
	(*pp)[n] = ',';
	*pp += n + 1;
}

static int
arm_pcbe_init(void)
{
	uint64_t pmcr;
	uint_t pmuver;
	const arm_event_t *evp;
	char *p;

	pmuver = ID_AA64DFR0_PMUVER(read_id_aa64dfr0());
	if (pmuver == PMUVER_NONE || pmuver == PMUVER_IMPDEF)
		return (-1);

	pmcr = read_pmcr();
	arm_ceid = (read_pmceid0() & 0xffffffffULL) |
	    (read_pmceid1() << 32);

	/*
	 * Without CHAIN there are no 64-bit event counters, and only the
	 * cycle counter is offered.
	 */
	if (arm_event_present(ARM_EV_CHAIN))
		arm_npairs = MIN(PMCR_N(pmcr) / 2, ARM_PCBE_MAXPAIRS);
	else
		arm_npairs = 0;
	arm_cycpic = arm_npairs;

	/*
	 * The event list for the pairs: the events the CPU has, then the
	 * generic names for them.  One byte more for the terminating NUL.
	 */
	arm_evlist_sz = 1;
	for (evp = arm_events; evp->ae_name != NULL; evp++) {
		if (arm_event_present(evp->ae_num))
			arm_evlist_sz += strlen(evp->ae_name) + 1;
	}
	for (evp = arm_generic_events; evp->ae_name != NULL; evp++) {
		if (arm_event_present(evp->ae_num))
			arm_evlist_sz += strlen(evp->ae_name) + 1;
	}

	arm_evlist = kmem_zalloc(arm_evlist_sz, KM_SLEEP);
	p = arm_evlist;
	for (evp = arm_events; evp->ae_name != NULL; evp++) {
		if (arm_event_present(evp->ae_num))
			arm_evlist_add(&p, evp->ae_name);
	}
	for (evp = arm_generic_events; evp->ae_name != NULL; evp++) {
		if (arm_event_present(evp->ae_num))
			arm_evlist_add(&p, evp->ae_name);
	}
	if (p != arm_evlist)
		p[-1] = '\0';	/* the trailing comma */

	return (0);
}

static uint_t
arm_pcbe_ncounters(void)
{
	return (arm_npairs + 1);
}

static const char *
arm_pcbe_impl_name(void)
{
	return (arm_pcbe_impl_str);
}

static const char *
arm_pcbe_cpuref(void)
{
	return (arm_pcbe_cpuref_str);
}

static char *
arm_pcbe_list_events(uint_t picnum)
{
	if (picnum == arm_cycpic)
		return (arm_cyclist);
	return (arm_evlist);
}

static char *
arm_pcbe_list_attrs(void)
{
	return ("");
}

static uint64_t
arm_pcbe_event_coverage(char *event)
{
	uint_t num;
	boolean_t raw;
	uint64_t mask;

	if (!arm_event_number(event, &num, &raw))
		return (0);

	mask = arm_pairs_mask();
	if (!raw && num == ARM_EV_CPU_CYCLES)
		mask |= 1ULL << arm_cycpic;
	return (mask);
}

/*
 * Called from the overflow interrupt.  Returns the pics that overflowed with
 * their interrupt enabled, and clears their overflow flags: the interrupt is
 * level-triggered and stays asserted while a flag is set.
 */
static uint64_t
arm_pcbe_overflow_bitmap(void)
{
	uint64_t ovf, bitmap = 0;
	uint_t i;

	ovf = read_pmovsset() & read_pmintenset();
	if (ovf == 0)
		return (0);

	write_pmovsclr(ovf);
	ARM_PCBE_ISB();

	for (i = 0; i < arm_npairs; i++) {
		if (ovf & (1ULL << (2 * i + 1)))
			bitmap |= 1ULL << i;
	}
	if (ovf & PMCNT_CYCLES)
		bitmap |= 1ULL << arm_cycpic;

	return (bitmap);
}

static int
arm_pcbe_configure(uint_t picnum, char *event, uint64_t preset,
    uint32_t flags, uint_t nattrs, kcpc_attr_t *attrs, void **data,
    void *token)
{
	arm_pcbe_config_t *cfg;
	uint_t num;
	boolean_t raw;
	uint64_t evtyper;

	/*
	 * An existing configuration only needs the new preset.
	 */
	if (*data != NULL) {
		cfg = *data;
		cfg->apc_rawpic = preset;
		return (0);
	}

	if (picnum >= arm_pcbe_ncounters())
		return (CPC_INVALID_PICNUM);

	if (!arm_event_number(event, &num, &raw))
		return (CPC_INVALID_EVENT);

	if (picnum == arm_cycpic && (raw || num != ARM_EV_CPU_CYCLES))
		return (CPC_PIC_NOT_CAPABLE);

	if ((flags & CPC_OVF_NOTIFY_EMT) &&
	    (arm_pcbe_ops.pcbe_caps & CPC_CAP_OVERFLOW_INTERRUPT) == 0)
		return (CPC_PIC_NOT_CAPABLE);

	if (nattrs > 0)
		return (CPC_INVALID_ATTRIBUTE);

	/*
	 * The cycle counter's filter register has the same P and U bits as
	 * the event type registers.
	 */
	evtyper = (picnum == arm_cycpic) ? 0 : num;
	if ((flags & CPC_COUNT_USER) == 0)
		evtyper |= PMEVTYPER_U;
	if ((flags & CPC_COUNT_SYSTEM) == 0)
		evtyper |= PMEVTYPER_P;

	cfg = kmem_alloc(sizeof (*cfg), KM_SLEEP);
	cfg->apc_picno = picnum;
	cfg->apc_evtyper = evtyper;
	cfg->apc_rawpic = preset;
	cfg->apc_hwpic = preset;
	cfg->apc_ovf = (flags & CPC_OVF_NOTIFY_EMT) != 0;

	*data = cfg;
	return (0);
}

static void
arm_pcbe_program(void *token)
{
	arm_pcbe_config_t *pcfg = NULL;
	uint64_t enable = 0, inten = 0;
	uint_t pair;

	write_pmcntenclr(PMCNT_ALL);
	write_pmintenclr(PMCNT_ALL);
	write_pmuserenr(0);
	ARM_PCBE_ISB();

	while ((pcfg = kcpc_next_config(token, pcfg, NULL)) != NULL) {
		ASSERT3U(pcfg->apc_picno, <, arm_pcbe_ncounters());

		pcfg->apc_hwpic = pcfg->apc_rawpic;
		if (pcfg->apc_picno == arm_cycpic) {
			write_pmccfiltr(pcfg->apc_evtyper);
			write_pmccntr(pcfg->apc_hwpic);
			enable |= PMCNT_CYCLES;
			if (pcfg->apc_ovf)
				inten |= PMCNT_CYCLES;
			continue;
		}

		/*
		 * A pair starts at 1, or at the preset if it is to interrupt,
		 * but never with a low half of 0 (see the top).
		 */
		pair = pcfg->apc_picno;
		if (pcfg->apc_ovf) {
			if ((uint32_t)pcfg->apc_hwpic == 0)
				pcfg->apc_hwpic++;
			inten |= 1ULL << (2 * pair + 1);
		} else {
			pcfg->apc_hwpic = 1;
		}

		/*
		 * The odd counter counts the even counter's overflows.  It
		 * has no filter: the even counter only overflows while it
		 * counts.
		 */
		arm_write_evtyper(2 * pair, pcfg->apc_evtyper);
		arm_write_evtyper(2 * pair + 1, ARM_EV_CHAIN);
		arm_write_evcntr(2 * pair, (uint32_t)pcfg->apc_hwpic);
		arm_write_evcntr(2 * pair + 1,
		    (uint32_t)(pcfg->apc_hwpic >> 32));
		enable |= 3ULL << (2 * pair);
	}

	write_pmovsclr(PMCNT_ALL);
	write_pmintenset(inten);
	write_pmcr((read_pmcr() & ~(PMCR_P | PMCR_C)) | PMCR_LC | PMCR_E);
	ARM_PCBE_ISB();

	/* Both counters of a pair are enabled by the same write. */
	write_pmcntenset(enable);
	ARM_PCBE_ISB();
}

static void
arm_pcbe_allstop(void)
{
	write_pmcntenclr(PMCNT_ALL);
	write_pmcr(read_pmcr() & ~(PMCR_P | PMCR_C | PMCR_E));
	ARM_PCBE_ISB();
}

static void
arm_pcbe_sample(void *token)
{
	arm_pcbe_config_t *pcfg = NULL;
	uint64_t cur[ARM_PCBE_MAXPICS];
	uint64_t *addr;
	uint64_t diff;
	uint_t i;

	for (i = 0; i < arm_npairs; i++)
		cur[i] = arm_read_pair(i);
	cur[arm_cycpic] = read_pmccntr();

	while ((pcfg = kcpc_next_config(token, pcfg, &addr)) != NULL) {
		ASSERT3U(pcfg->apc_picno, <, arm_pcbe_ncounters());

		/*
		 * A pair whose high half lags its wrap (see the top), not one
		 * that wrapped as a whole.
		 */
		if (pcfg->apc_picno != arm_cycpic &&
		    cur[pcfg->apc_picno] < pcfg->apc_hwpic &&
		    pcfg->apc_hwpic - cur[pcfg->apc_picno] <= (1ULL << 32))
			cur[pcfg->apc_picno] += 1ULL << 32;

		diff = cur[pcfg->apc_picno] - pcfg->apc_hwpic;
		*addr += diff;
		DTRACE_PROBE4(arm__pcbe__sample, uint_t, pcfg->apc_picno,
		    uint64_t, *addr, uint64_t, cur[pcfg->apc_picno],
		    uint64_t, pcfg->apc_hwpic);
		pcfg->apc_rawpic = *addr;
		pcfg->apc_hwpic = cur[pcfg->apc_picno];
	}
}

static void
arm_pcbe_free(void *config)
{
	kmem_free(config, sizeof (arm_pcbe_config_t));
}

static pcbe_ops_t arm_pcbe_ops = {
	PCBE_VER_1,
	0,
	arm_pcbe_ncounters,
	arm_pcbe_impl_name,
	arm_pcbe_cpuref,
	arm_pcbe_list_events,
	arm_pcbe_list_attrs,
	arm_pcbe_event_coverage,
	arm_pcbe_overflow_bitmap,
	arm_pcbe_configure,
	arm_pcbe_program,
	arm_pcbe_allstop,
	arm_pcbe_sample,
	arm_pcbe_free
};

static struct modlpcbe modlpcbe = {
	&mod_pcbeops,
	"Arm PMUv3 Performance Counters",
	&arm_pcbe_ops
};

static struct modlinkage modl = {
	MODREV_1,
	&modlpcbe,
	NULL
};

int
_init(void)
{
	extern int kcpc_hw_overflow_intr_installed;
	int ret;

	if (arm_pcbe_init() != 0)
		return (ENOTSUP);

	if (kcpc_hw_overflow_intr_installed) {
		arm_pcbe_ops.pcbe_caps = CPC_CAP_OVERFLOW_INTERRUPT |
		    CPC_CAP_OVERFLOW_PRECISE;
	}

	if ((ret = mod_install(&modl)) != 0)
		kmem_free(arm_evlist, arm_evlist_sz);

	return (ret);
}

int
_fini(void)
{
	int ret;

	if ((ret = mod_remove(&modl)) == 0)
		kmem_free(arm_evlist, arm_evlist_sz);

	return (ret);
}

int
_info(struct modinfo *mi)
{
	return (mod_info(&modl, mi));
}
