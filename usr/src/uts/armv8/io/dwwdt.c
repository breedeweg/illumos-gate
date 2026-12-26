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
 * Copyright 2026 William Wanders
 */

/*
 * Synopsys DesignWare APB watchdog timer ("dw_wdt"): the RK356x watchdog,
 * described by the EDK2 port's DSDT as a PRP0001 device with the compatible
 * "snps,dw-wdt", its registers, and the counter's "clock-frequency" (acpidev
 * makes the node).
 *
 * The kernel keeps it from firing: a ddi_periodic(9F) handler restarts the
 * counter every quarter of the timeout, so the system is reset when the
 * kernel stops running its periodic handlers (a hard hang); a hang of user
 * processes alone is not seen.  The counter counts down 2^(16 + TOP) cycles
 * (TOP 0-15, the fixed set; a block built with user-defined periods is
 * refused) and then resets the system (RMOD 0: no interrupt first).
 *
 * Once enabled the watchdog cannot be stopped short of a reset, so the
 * driver never detaches, and a kmdb session longer than the timeout resets
 * the system: set dwwdt_enable to 0 in /etc/system to leave it off.  If the
 * firmware already started it, it is kept from firing with this timeout
 * regardless of dwwdt_enable.
 * At panic the timeout goes to its maximum (2^31 cycles, about 89 s at
 * 24 MHz) and the counter is restarted once, which leaves the dump that
 * long; nothing restarts it after that, so a system that doesn't reboot by
 * itself after a panic is reset then.
 *
 * Tunables:
 *	dwwdt_enable	0: attach, but don't start the watchdog (one the
 *			firmware started is restarted all the same)
 *	dwwdt_timeout	the timeout wanted, in seconds; the shortest
 *			period at least this long is used (default 30,
 *			which is 2^30 cycles, 44.7 s, at 24 MHz)
 *	dwwdt_pet	0: stop restarting the counter (to test the reset)
 *
 * Possible improvements:
 * - Interrupt mode (RMOD 1): the first timeout raises the interrupt (in the
 *   DSDT), the second resets.  A handler could panic on the first one, so a
 *   hang leaves a dump and a stack instead of a bare reset.
 * - Blocks built with user-defined periods (USE_FIX_TOP clear), read from
 *   COMP_PARAMS_2..5, are refused for now.
 * - The clock: "clock-frequency" is trusted as given; nothing checks it.
 * - Watching more than the kernel: an interface for a userland daemon (or
 *   svc.startd) to pet it, so a userland hang is seen too.  illumos has no
 *   common watchdog framework to plug into yet.
 * - Timeouts other than the 16 fixed powers of two, and changing the timeout
 *   at run time (the period is set once, at attach).
 */

#include <sys/types.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/modctl.h>
#include <sys/cmn_err.h>
#include <sys/callb.h>
#include <sys/time.h>

#define	WDT_CR			0x00	/* control */
#define	WDT_CR_EN		(1U << 0)	/* only a reset clears it */
#define	WDT_CR_RMOD		(1U << 1)	/* interrupt, then reset */
#define	WDT_TORR		0x04	/* timeout range */
#define	WDT_TORR_TOP(t)		(((t) & 0xf) | (((t) & 0xf) << 4))
#define	WDT_CCVR		0x08	/* current counter value (for mdb) */
#define	WDT_CRR			0x0c	/* counter restart */
#define	WDT_CRR_KICK		0x76
#define	WDT_COMP_PARAMS_1	0xf4
#define	WDT_PARAMS_USE_FIX_TOP	(1U << 6)
#define	WDT_COMP_VERSION	0xf8
#define	WDT_COMP_TYPE		0xfc
#define	WDT_COMP_TYPE_DW	0x44570120	/* "DW", 0x0120 */

#define	WDT_TOP_MAX		15
#define	WDT_TOP_CYCLES(t)	(1ULL << (16 + (t)))

int dwwdt_enable = 1;
int dwwdt_timeout = 30;
volatile int dwwdt_pet = 1;

typedef struct dwwdt {
	dev_info_t		*dd_dip;
	ddi_acc_handle_t	dd_regh;
	caddr_t			dd_regs;
	uint64_t		dd_freq;	/* "clock-frequency", Hz */
	uint_t			dd_top;		/* for mdb */
	ddi_periodic_t		dd_periodic;
	callb_id_t		dd_panic_cb;	/* never deleted, see below */
	uint64_t		dd_pets;	/* restarts, for mdb */
} dwwdt_t;

static ddi_device_acc_attr_t dwwdt_regattr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V0,
	.devacc_attr_endian_flags = DDI_STRUCTURE_LE_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
	.devacc_attr_access = DDI_DEFAULT_ACC
};

#define	GET32(dd, r)	\
	ddi_get32((dd)->dd_regh, (uint32_t *)((dd)->dd_regs + (r)))
#define	PUT32(dd, r, v)	\
	ddi_put32((dd)->dd_regh, (uint32_t *)((dd)->dd_regs + (r)), (v))

/* The period of TOP t, in milliseconds. */
static uint64_t
dwwdt_top_ms(dwwdt_t *dd, uint_t t)
{
	return (WDT_TOP_CYCLES(t) * 1000 / dd->dd_freq);
}

static void
dwwdt_kick(dwwdt_t *dd)
{
	PUT32(dd, WDT_CRR, WDT_CRR_KICK);
}

static void
dwwdt_periodic(void *arg)
{
	dwwdt_t *dd = arg;

	if (dwwdt_pet != 0) {
		dwwdt_kick(dd);
		dd->dd_pets++;
	}
}

/*
 * At panic: the longest timeout, and one restart.  Runs with the other CPUs
 * stopped and panicstr set; touches only the registers.
 */
static boolean_t
dwwdt_panic(void *arg, int code)
{
	dwwdt_t *dd = arg;

	PUT32(dd, WDT_TORR, WDT_TORR_TOP(WDT_TOP_MAX));
	dwwdt_kick(dd);
	return (B_TRUE);
}

static void
dwwdt_teardown(dwwdt_t *dd)
{
	if (dd->dd_regh != NULL)
		ddi_regs_map_free(&dd->dd_regh);
	kmem_free(dd, sizeof (*dd));
}

static int
dwwdt_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	dwwdt_t *dd;
	uint32_t type, params, cr;
	uint64_t want_ms;
	uint_t t;

	if (cmd != DDI_ATTACH)
		return (DDI_FAILURE);

	dd = kmem_zalloc(sizeof (*dd), KM_SLEEP);
	dd->dd_dip = dip;

	if (ddi_regs_map_setup(dip, 0, &dd->dd_regs, 0, 0, &dwwdt_regattr,
	    &dd->dd_regh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot map the registers");
		goto fail;
	}
	type = GET32(dd, WDT_COMP_TYPE);
	params = GET32(dd, WDT_COMP_PARAMS_1);
	if (type != WDT_COMP_TYPE_DW) {
		dev_err(dip, CE_WARN, "component type 0x%x: not a DW watchdog",
		    type);
		goto fail;
	}
	if ((params & WDT_PARAMS_USE_FIX_TOP) == 0) {
		dev_err(dip, CE_WARN, "user-defined timeout periods "
		    "(COMP_PARAMS_1 0x%x): not supported", params);
		goto fail;
	}

	dd->dd_freq = (uint64_t)ddi_prop_get_int64(DDI_DEV_T_ANY, dip,
	    DDI_PROP_DONTPASS, "clock-frequency", 0);
	if (dd->dd_freq == 0) {
		dd->dd_freq = (uint64_t)ddi_prop_get_int(DDI_DEV_T_ANY, dip,
		    DDI_PROP_DONTPASS, "clock-frequency", 0);
	}
	if (dd->dd_freq == 0) {
		dev_err(dip, CE_WARN, "no clock-frequency");
		goto fail;
	}

	cr = GET32(dd, WDT_CR);
	ddi_set_driver_private(dip, dd);

	/* One the firmware started has to be restarted regardless. */
	if (dwwdt_enable == 0 && (cr & WDT_CR_EN) == 0) {
		dev_err(dip, CE_NOTE, "!version 0x%x, %llu Hz; not started "
		    "(dwwdt_enable is 0)", GET32(dd, WDT_COMP_VERSION),
		    (u_longlong_t)dd->dd_freq);
		return (DDI_SUCCESS);
	}

	want_ms = (dwwdt_timeout > 0 ? dwwdt_timeout : 1) * 1000ULL;
	for (t = 0; t < WDT_TOP_MAX && dwwdt_top_ms(dd, t) < want_ms; t++)
		;
	dd->dd_top = t;

	/* TOP and TOP_INIT, then reset at the first timeout */
	PUT32(dd, WDT_TORR, WDT_TORR_TOP(t));
	dwwdt_kick(dd);
	PUT32(dd, WDT_CR, (cr & ~WDT_CR_RMOD) | WDT_CR_EN);
	dwwdt_kick(dd);

	dd->dd_periodic = ddi_periodic_add(dwwdt_periodic, dd,
	    MSEC2NSEC(dwwdt_top_ms(dd, t)) / 4, DDI_IPL_1);
	dd->dd_panic_cb = callb_add(dwwdt_panic, dd, CB_CL_PANIC, "dwwdt");

	dev_err(dip, CE_NOTE, "!%s, timeout %llu ms (2^%u cycles at %llu Hz), "
	    "restarted every %llu ms", (cr & WDT_CR_EN) ?
	    "was running (firmware)" : "started",
	    (u_longlong_t)dwwdt_top_ms(dd, t), 16 + t,
	    (u_longlong_t)dd->dd_freq,
	    (u_longlong_t)dwwdt_top_ms(dd, t) / 4);
	ddi_report_dev(dip);
	return (DDI_SUCCESS);

fail:
	dwwdt_teardown(dd);
	return (DDI_FAILURE);
}

/*
 * A started watchdog can't be stopped, so the driver stays: the periodic
 * handler and the panic callback are never removed.  If it never started
 * it, it added neither and may go.
 */
static int
dwwdt_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
	dwwdt_t *dd = ddi_get_driver_private(dip);

	if (cmd != DDI_DETACH || dd == NULL || dd->dd_periodic != NULL)
		return (DDI_FAILURE);
	ddi_set_driver_private(dip, NULL);
	dwwdt_teardown(dd);
	return (DDI_SUCCESS);
}

/*
 * Fast reboot: the next kernel would have to restart the counter before the
 * timeout, which nothing guarantees.
 */
static int
dwwdt_quiesce(dev_info_t *dip)
{
	dwwdt_t *dd = ddi_get_driver_private(dip);

	if (dd != NULL && dd->dd_periodic != NULL)
		return (DDI_FAILURE);
	return (DDI_SUCCESS);
}

static struct dev_ops dwwdt_dev_ops = {
	.devo_rev = DEVO_REV,
	.devo_refcnt = 0,
	.devo_getinfo = ddi_no_info,
	.devo_identify = nulldev,
	.devo_probe = nulldev,
	.devo_attach = dwwdt_attach,
	.devo_detach = dwwdt_detach,
	.devo_reset = nodev,
	.devo_quiesce = dwwdt_quiesce
};

static struct modldrv dwwdt_modldrv = {
	.drv_modops = &mod_driverops,
	.drv_linkinfo = "DesignWare watchdog",
	.drv_dev_ops = &dwwdt_dev_ops
};

static struct modlinkage dwwdt_modlinkage = {
	.ml_rev = MODREV_1,
	.ml_linkage = { &dwwdt_modldrv, NULL }
};

int
_init(void)
{
	return (mod_install(&dwwdt_modlinkage));
}

int
_fini(void)
{
	return (mod_remove(&dwwdt_modlinkage));
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&dwwdt_modlinkage, modinfop));
}
