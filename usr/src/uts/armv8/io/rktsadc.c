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
 * Rockchip RK356x TS-ADC: the high-temperature alarm.
 *
 * The EDK2 port's DSDT describes the TS-ADC as a PRP0001 device with the
 * compatible "rockchip,rk3568-tsadc", its registers and its interrupt
 * (acpidev makes the node).  The firmware has the two sensors (0: CPU,
 * 1: GPU) sampling in auto mode and may have set the hardware shutdown
 * (COMP_SHUT, through the CRU: 120 C on the ODROID-M1S).  The temperatures
 * themselves are acpitz(4D)'s: the DSDT's thermal zones read the same data
 * registers, and acpitz shuts the system down at their _CRT.
 *
 * This driver adds an early warning.  The block compares each sample with
 * COMP_INT(n) and, after HIGHT_INT_DEBOUNCE samples above it (the firmware
 * sets 4), raises the interrupt.  The handler masks that sensor and warns
 * at once; a periodic check, once a second, unmasks it when the temperature
 * is back below the alarm less the hysteresis, and says so.  Codes and
 * temperatures convert with the RK3568 table (as in Linux's
 * rockchip_thermal.c and the DSDT), linear between its 5 C steps.
 *
 * Tunables (in /etc/system, or with mdb -kw at run time: the periodic
 * check re-arms with the new values):
 *	rktsadc_alarm		the alarm, in degrees C (default 105; 0: off).
 *				It has to be in 40-120 and below the hardware
 *				shutdown, if there is one; else it is off.
 *	rktsadc_hysteresis	how far below the alarm, in degrees C, the
 *				temperature has to fall to re-arm (default 5,
 *				1-20)
 *
 * Possible improvements:
 * - An FMA ereport at the alarm, not only the console message.
 * - Temperature sensors (ksensor) of its own, reading the registers rather
 *   than having acpitz evaluate the AML.
 * - Passive cooling at the alarm, once there is CPU frequency control.
 * - The trip from the DSDT (_PSV or _HOT of the zones), were there one,
 *   rather than a tunable.
 */

#include <sys/types.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/modctl.h>
#include <sys/cmn_err.h>
#include <sys/time.h>

#define	TSADC_AUTO_CON		0x04
#define	AUTO_EN			(1U << 0)
#define	AUTO_SRC_EN(n)		(1U << (4 + (n)))
#define	TSADC_INT_EN		0x08
#define	INT_HT_EN(n)		(1U << (n))	/* high temperature interrupt */
#define	INT_SHUT_2CRU_EN(n)	(1U << (8 + (n)))
#define	TSADC_INT_PD		0x0c
#define	INT_PD_HT(n)		(1U << (n))
#define	INT_PD_CLEAR_MASK	(~(1U << 16))	/* rk_tsadcv3_irq_ack */
#define	TSADC_DATA(n)		(0x20 + (n) * 4)
#define	TSADC_COMP_INT(n)	(0x30 + (n) * 4)
#define	TSADC_COMP_SHUT(n)	(0x40 + (n) * 4)
#define	TSADC_DATA_MASK		0xfff

#define	RKTSADC_NSENSORS	2

#define	RKTSADC_ALARM_MIN	40
#define	RKTSADC_ALARM_MAX	120
#define	RKTSADC_HYST_MAX	20

int rktsadc_alarm = 105;
int rktsadc_hysteresis = 5;

static const char *rktsadc_names[RKTSADC_NSENSORS] = { "CPU", "GPU" };

/* The RK3568 codes from -40 to 125 C, in 5 C steps; they rise with it. */
#define	RKTSADC_TABLE_MIN	(-40)
#define	RKTSADC_TABLE_STEP	5
static const uint16_t rktsadc_codes[] = {
	1584, 1620, 1652, 1688, 1720, 1756, 1788, 1824, 1856, 1892,
	1924, 1956, 1992, 2024, 2060, 2092, 2128, 2160, 2196, 2228,
	2264, 2300, 2332, 2368, 2400, 2436, 2468, 2500, 2536, 2572,
	2604, 2636, 2672, 2704
};
#define	RKTSADC_NCODES	(sizeof (rktsadc_codes) / sizeof (rktsadc_codes[0]))

typedef struct rktsadc {
	dev_info_t		*rt_dip;
	ddi_acc_handle_t	rt_regh;
	caddr_t			rt_regs;
	ddi_intr_handle_t	rt_ih;
	uint_t			rt_ipri;
	boolean_t		rt_ih_added;
	kmutex_t		rt_lock;
	boolean_t		rt_lock_init;
	ddi_periodic_t		rt_periodic;
	int			rt_want_alarm;	/* the tunables as last seen */
	int			rt_want_hyst;
	int			rt_alarm;	/* armed with, C; 0: off */
	int			rt_hyst;
	uint32_t		rt_alarm_code;
	uint32_t		rt_rearm_code;
	int			rt_shut;	/* shutdown at, C; 0: none */
	boolean_t		rt_alarmed[RKTSADC_NSENSORS];
	uint64_t		rt_alarms[RKTSADC_NSENSORS];	/* for mdb */
} rktsadc_t;

static ddi_device_acc_attr_t rktsadc_regattr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V0,
	.devacc_attr_endian_flags = DDI_STRUCTURE_LE_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
	.devacc_attr_access = DDI_DEFAULT_ACC
};

#define	GET32(rt, r)	\
	ddi_get32((rt)->rt_regh, (uint32_t *)((rt)->rt_regs + (r)))
#define	PUT32(rt, r, v)	\
	ddi_put32((rt)->rt_regh, (uint32_t *)((rt)->rt_regs + (r)), (v))

/* A code as millidegrees C, clamped to the table. */
static int
rktsadc_code_to_mc(uint32_t code)
{
	uint_t i;

	if (code <= rktsadc_codes[0])
		return (RKTSADC_TABLE_MIN * 1000);
	for (i = 0; i < RKTSADC_NCODES - 1; i++) {
		if (code < rktsadc_codes[i + 1]) {
			return ((RKTSADC_TABLE_MIN + RKTSADC_TABLE_STEP *
			    (int)i) * 1000 + RKTSADC_TABLE_STEP * 1000 *
			    (int)(code - rktsadc_codes[i]) /
			    (int)(rktsadc_codes[i + 1] - rktsadc_codes[i]));
		}
	}
	return ((RKTSADC_TABLE_MIN + RKTSADC_TABLE_STEP *
	    (int)(RKTSADC_NCODES - 1)) * 1000);
}

/* Degrees C as a code; c is within the table. */
static uint32_t
rktsadc_c_to_code(int c)
{
	uint_t i = (c - RKTSADC_TABLE_MIN) / RKTSADC_TABLE_STEP;
	uint_t r = (c - RKTSADC_TABLE_MIN) % RKTSADC_TABLE_STEP;

	if (i >= RKTSADC_NCODES - 1)
		return (rktsadc_codes[RKTSADC_NCODES - 1]);
	return (rktsadc_codes[i] + (rktsadc_codes[i + 1] - rktsadc_codes[i]) *
	    r / RKTSADC_TABLE_STEP);
}

static int
rktsadc_temp_mc(rktsadc_t *rt, uint_t n)
{
	return (rktsadc_code_to_mc(GET32(rt, TSADC_DATA(n)) &
	    TSADC_DATA_MASK));
}

/*
 * Arm the alarm with the tunables' values, or leave it off; returns why
 * it's off, for the caller to warn outside the lock, or NULL.
 */
static const char *
rktsadc_arm(rktsadc_t *rt)
{
	int alarm = rktsadc_alarm, hyst = rktsadc_hysteresis;
	const char *why = NULL;
	uint32_t en;
	uint_t n;

	ASSERT(MUTEX_HELD(&rt->rt_lock));

	en = GET32(rt, TSADC_INT_EN);
	for (n = 0; n < RKTSADC_NSENSORS; n++) {
		en &= ~INT_HT_EN(n);
		rt->rt_alarmed[n] = B_FALSE;
	}
	PUT32(rt, TSADC_INT_EN, en);

	rt->rt_want_alarm = alarm;
	rt->rt_want_hyst = hyst;
	rt->rt_alarm = 0;
	if (alarm == 0)
		return (NULL);
	if (alarm < RKTSADC_ALARM_MIN || alarm > RKTSADC_ALARM_MAX) {
		why = "rktsadc_alarm is not within 40-120 C";
	} else if (rt->rt_shut != 0 && alarm >= rt->rt_shut) {
		why = "rktsadc_alarm is not below the hardware shutdown";
	} else if (hyst < 1 || hyst > RKTSADC_HYST_MAX) {
		why = "rktsadc_hysteresis is not within 1-20 C";
	}
	if (why != NULL)
		return (why);

	rt->rt_alarm = alarm;
	rt->rt_hyst = hyst;
	rt->rt_alarm_code = rktsadc_c_to_code(alarm);
	rt->rt_rearm_code = rktsadc_c_to_code(alarm - hyst);
	for (n = 0; n < RKTSADC_NSENSORS; n++) {
		PUT32(rt, TSADC_COMP_INT(n), rt->rt_alarm_code);
		PUT32(rt, TSADC_INT_PD, INT_PD_HT(n));
		en |= INT_HT_EN(n);
	}
	PUT32(rt, TSADC_INT_EN, en);
	return (NULL);
}

static uint_t
rktsadc_intr(caddr_t arg1, caddr_t arg2)
{
	rktsadc_t *rt = (rktsadc_t *)arg1;
	int mc[RKTSADC_NSENSORS] = { 0 };
	uint32_t pd, en, hit = 0;
	int alarm;
	uint_t n;

	mutex_enter(&rt->rt_lock);
	pd = GET32(rt, TSADC_INT_PD);
	if ((pd & INT_PD_CLEAR_MASK) == 0) {
		mutex_exit(&rt->rt_lock);
		return (DDI_INTR_UNCLAIMED);
	}
	PUT32(rt, TSADC_INT_PD, pd & INT_PD_CLEAR_MASK);

	en = GET32(rt, TSADC_INT_EN);
	for (n = 0; n < RKTSADC_NSENSORS; n++) {
		if ((pd & INT_PD_HT(n)) == 0 || (en & INT_HT_EN(n)) == 0)
			continue;
		en &= ~INT_HT_EN(n);
		rt->rt_alarmed[n] = B_TRUE;
		rt->rt_alarms[n]++;
		mc[n] = rktsadc_temp_mc(rt, n);
		hit |= 1U << n;
	}
	PUT32(rt, TSADC_INT_EN, en);
	alarm = rt->rt_alarm;
	mutex_exit(&rt->rt_lock);

	for (n = 0; n < RKTSADC_NSENSORS; n++) {
		if ((hit & (1U << n)) == 0)
			continue;
		dev_err(rt->rt_dip, CE_WARN, "%s temperature %d.%d C: above "
		    "the alarm at %d C", rktsadc_names[n], mc[n] / 1000,
		    (mc[n] % 1000) / 100, alarm);
	}
	return (DDI_INTR_CLAIMED);
}

/*
 * Once a second: re-arm with changed tunables, and unmask a sensor that
 * is back below the alarm less the hysteresis.
 */
static void
rktsadc_periodic(void *arg)
{
	rktsadc_t *rt = arg;
	int mc[RKTSADC_NSENSORS] = { 0 };
	boolean_t changed = B_FALSE;
	const char *why = NULL;
	uint32_t en, back = 0;
	int alarm, hyst;
	uint_t n;

	mutex_enter(&rt->rt_lock);
	if (rktsadc_alarm != rt->rt_want_alarm ||
	    rktsadc_hysteresis != rt->rt_want_hyst) {
		why = rktsadc_arm(rt);
		changed = B_TRUE;
	}
	en = GET32(rt, TSADC_INT_EN);
	for (n = 0; n < RKTSADC_NSENSORS && rt->rt_alarm != 0; n++) {
		if (!rt->rt_alarmed[n])
			continue;
		if ((GET32(rt, TSADC_DATA(n)) & TSADC_DATA_MASK) >=
		    rt->rt_rearm_code)
			continue;
		rt->rt_alarmed[n] = B_FALSE;
		mc[n] = rktsadc_temp_mc(rt, n);
		PUT32(rt, TSADC_INT_PD, INT_PD_HT(n));
		en |= INT_HT_EN(n);
		back |= 1U << n;
	}
	if (back != 0)
		PUT32(rt, TSADC_INT_EN, en);
	alarm = rt->rt_alarm;
	hyst = rt->rt_hyst;
	mutex_exit(&rt->rt_lock);

	if (why != NULL) {
		dev_err(rt->rt_dip, CE_WARN, "%s: the alarm is off", why);
	} else if (changed && alarm == 0) {
		dev_err(rt->rt_dip, CE_NOTE, "the alarm is off");
	} else if (changed) {
		dev_err(rt->rt_dip, CE_NOTE, "alarm at %d C, re-armed below "
		    "%d C", alarm, alarm - hyst);
	}
	for (n = 0; n < RKTSADC_NSENSORS; n++) {
		if ((back & (1U << n)) == 0)
			continue;
		dev_err(rt->rt_dip, CE_NOTE, "%s temperature %d.%d C: below "
		    "%d C again, the alarm is re-armed", rktsadc_names[n],
		    mc[n] / 1000, (mc[n] % 1000) / 100, alarm - hyst);
	}
}

/* Mask the alarm; the firmware's settings stay. */
static void
rktsadc_mask(rktsadc_t *rt)
{
	uint32_t en = GET32(rt, TSADC_INT_EN);
	uint_t n;

	for (n = 0; n < RKTSADC_NSENSORS; n++)
		en &= ~INT_HT_EN(n);
	PUT32(rt, TSADC_INT_EN, en);
	PUT32(rt, TSADC_INT_PD, GET32(rt, TSADC_INT_PD) & INT_PD_CLEAR_MASK);
}

static void
rktsadc_teardown(rktsadc_t *rt)
{
	if (rt->rt_periodic != NULL)
		ddi_periodic_delete(rt->rt_periodic);
	if (rt->rt_regh != NULL)
		rktsadc_mask(rt);
	if (rt->rt_ih != NULL) {
		(void) ddi_intr_disable(rt->rt_ih);
		if (rt->rt_ih_added)
			(void) ddi_intr_remove_handler(rt->rt_ih);
		(void) ddi_intr_free(rt->rt_ih);
	}
	if (rt->rt_lock_init)
		mutex_destroy(&rt->rt_lock);
	if (rt->rt_regh != NULL)
		ddi_regs_map_free(&rt->rt_regh);
	kmem_free(rt, sizeof (*rt));
}

static int
rktsadc_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	rktsadc_t *rt;
	const char *why;
	uint32_t auto_con, en;
	int n, i;

	if (cmd != DDI_ATTACH)
		return (DDI_FAILURE);

	rt = kmem_zalloc(sizeof (*rt), KM_SLEEP);
	rt->rt_dip = dip;

	if (ddi_regs_map_setup(dip, 0, &rt->rt_regs, 0, 0, &rktsadc_regattr,
	    &rt->rt_regh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot map the registers");
		rt->rt_regh = NULL;
		goto fail;
	}

	auto_con = GET32(rt, TSADC_AUTO_CON);
	if ((auto_con & AUTO_EN) == 0 || (auto_con &
	    (AUTO_SRC_EN(0) | AUTO_SRC_EN(1))) !=
	    (AUTO_SRC_EN(0) | AUTO_SRC_EN(1))) {
		dev_err(dip, CE_WARN, "the sensors are not sampling "
		    "(AUTO_CON 0x%x): the firmware starts them", auto_con);
		goto fail;
	}
	rktsadc_mask(rt);

	/* The hardware shutdown: the lower of the two, if both are set. */
	en = GET32(rt, TSADC_INT_EN);
	for (i = 0; i < RKTSADC_NSENSORS; i++) {
		int c;

		if ((en & INT_SHUT_2CRU_EN(i)) == 0)
			continue;
		c = rktsadc_code_to_mc(GET32(rt, TSADC_COMP_SHUT(i)) &
		    TSADC_DATA_MASK) / 1000;
		if (rt->rt_shut == 0 || c < rt->rt_shut)
			rt->rt_shut = c;
	}

	if (ddi_intr_alloc(dip, &rt->rt_ih, DDI_INTR_TYPE_FIXED, 0, 1, &n,
	    DDI_INTR_ALLOC_STRICT) != DDI_SUCCESS || n != 1) {
		dev_err(dip, CE_WARN, "cannot allocate the interrupt");
		rt->rt_ih = NULL;
		goto fail;
	}
	if (ddi_intr_get_pri(rt->rt_ih, &rt->rt_ipri) != DDI_SUCCESS ||
	    ddi_intr_add_handler(rt->rt_ih, rktsadc_intr, rt, NULL) !=
	    DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot add the interrupt handler");
		goto fail;
	}
	rt->rt_ih_added = B_TRUE;
	mutex_init(&rt->rt_lock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(rt->rt_ipri));
	rt->rt_lock_init = B_TRUE;

	if (ddi_intr_enable(rt->rt_ih) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot enable the interrupt");
		goto fail;
	}
	mutex_enter(&rt->rt_lock);
	why = rktsadc_arm(rt);
	mutex_exit(&rt->rt_lock);
	if (why != NULL)
		dev_err(dip, CE_WARN, "%s: the alarm is off", why);

	rt->rt_periodic = ddi_periodic_add(rktsadc_periodic, rt,
	    NANOSEC, DDI_IPL_0);
	ddi_set_driver_private(dip, rt);

	/*
	 * Nothing opens the driver, so the system would detach it when idle,
	 * and the alarm with it: it stays.
	 */
	(void) ddi_prop_update_int(DDI_DEV_T_NONE, dip, DDI_NO_AUTODETACH, 1);

	if (rt->rt_alarm != 0) {
		dev_err(dip, CE_NOTE, "!alarm at %d C, re-armed below %d C; "
		    "CPU %d C, GPU %d C", rt->rt_alarm,
		    rt->rt_alarm - rt->rt_hyst, rktsadc_temp_mc(rt, 0) / 1000,
		    rktsadc_temp_mc(rt, 1) / 1000);
	}
	if (rt->rt_shut != 0)
		dev_err(dip, CE_NOTE, "!hardware shutdown at %d C",
		    rt->rt_shut);
	else
		dev_err(dip, CE_NOTE, "!no hardware shutdown set");
	ddi_report_dev(dip);
	return (DDI_SUCCESS);

fail:
	rktsadc_teardown(rt);
	return (DDI_FAILURE);
}

static int
rktsadc_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
	rktsadc_t *rt = ddi_get_driver_private(dip);

	if (cmd != DDI_DETACH || rt == NULL)
		return (DDI_FAILURE);
	ddi_set_driver_private(dip, NULL);
	rktsadc_teardown(rt);
	return (DDI_SUCCESS);
}

static int
rktsadc_quiesce(dev_info_t *dip)
{
	rktsadc_t *rt = ddi_get_driver_private(dip);

	if (rt != NULL)
		rktsadc_mask(rt);
	return (DDI_SUCCESS);
}

static struct dev_ops rktsadc_dev_ops = {
	.devo_rev = DEVO_REV,
	.devo_refcnt = 0,
	.devo_getinfo = ddi_no_info,
	.devo_identify = nulldev,
	.devo_probe = nulldev,
	.devo_attach = rktsadc_attach,
	.devo_detach = rktsadc_detach,
	.devo_reset = nodev,
	.devo_quiesce = rktsadc_quiesce
};

static struct modldrv rktsadc_modldrv = {
	.drv_modops = &mod_driverops,
	.drv_linkinfo = "Rockchip TS-ADC alarm",
	.drv_dev_ops = &rktsadc_dev_ops
};

static struct modlinkage rktsadc_modlinkage = {
	.ml_rev = MODREV_1,
	.ml_linkage = { &rktsadc_modldrv, NULL }
};

int
_init(void)
{
	return (mod_install(&rktsadc_modlinkage));
}

int
_fini(void)
{
	return (mod_remove(&rktsadc_modlinkage));
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&rktsadc_modlinkage, modinfop));
}
