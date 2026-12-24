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
 * ACPI thermal zones as sensors.
 *
 * A thermal zone (an ACPI ThermalZone object, not a device, so acpidev makes no
 * node for it) reports its temperature through its _TMP method, in tenths of a
 * Kelvin; firmware such as the Rockchip RK356x EDK2 port reads the SoC's
 * sensors there.  This pseudo driver (one instance, from acpitz.conf) finds
 * every thermal zone in the namespace and registers a temperature ksensor for
 * each whose _TMP works, named after the zone (TCPU becomes "tcpu"), class
 * ddi_sensor:temperature:acpi, so /dev/sensors/temperature/acpi/.  A reading
 * evaluates _TMP.
 *
 * Critical trip points: a zone with _CRT is polled (every _TZP, or
 * acpitz_poll_secs when the zone gives none), and at or above _CRT the driver
 * asks init for an orderly power-off (SIGPWR, as acpipwrbtn does for the power
 * button), once.  acpitz_critical_shutdown = 0 only logs it.  Passive and
 * active cooling (_PSV, _ACx) are not handled: nothing here could act on them.
 */

#include <sys/types.h>
#include <sys/cmn_err.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/modctl.h>
#include <sys/proc.h>
#include <sys/signal.h>
#include <sys/systm.h>
#include <sys/reboot.h>
#include <sys/sensors.h>
#include <sys/sysmacros.h>
#include <sys/callo.h>
#include <sys/disp.h>
#include <sys/thread.h>

#include <sys/acpi/acpi.h>
#include <sys/acpica.h>

#define	ACPITZ_CLASS		"ddi_sensor:temperature:acpi"
#define	ACPITZ_MAX_ZONES	16
#define	ACPITZ_KELVIN_TENTHS	2732	/* 0 C, in tenths of a Kelvin */

/*
 * Tunables.
 */
int	acpitz_critical_shutdown = 1;
int	acpitz_poll_secs = 10;		/* when a zone has _CRT but no _TZP */

typedef struct acpitz_zone {
	struct acpitz	*az_acpitz;
	ACPI_HANDLE	az_hdl;
	char		az_name[8];		/* "tcpu" */
	id_t		az_sensor;
	boolean_t	az_has_crt;
	uint64_t	az_crt;			/* tenths of a Kelvin */
	uint_t		az_poll_secs;
	hrtime_t	az_next_poll;
	boolean_t	az_critical;		/* reported */
} acpitz_zone_t;

typedef struct acpitz {
	dev_info_t	*at_dip;
	kmutex_t	at_mutex;
	kcondvar_t	at_cv;
	kthread_t	*at_thread;
	boolean_t	at_stop;
	boolean_t	at_shutdown_sent;
	uint_t		at_nzones;
	acpitz_zone_t	at_zones[ACPITZ_MAX_ZONES];
} acpitz_t;

static acpitz_t *acpitz_state;

static boolean_t
acpitz_eval_int(ACPI_HANDLE hdl, const char *method, uint64_t *valp)
{
	ACPI_BUFFER	rb;
	ACPI_OBJECT	obj;

	rb.Length = sizeof (obj);
	rb.Pointer = &obj;
	if (ACPI_FAILURE(AcpiEvaluateObjectTyped(hdl, (ACPI_STRING)method,
	    NULL, &rb, ACPI_TYPE_INTEGER))) {
		return (B_FALSE);
	}
	*valp = obj.Integer.Value;
	return (B_TRUE);
}

/*
 * _TMP in tenths of a Kelvin.  0 and values past 200 C are not a reading.
 */
static boolean_t
acpitz_read(acpitz_zone_t *az, uint64_t *tmpp)
{
	uint64_t tmp;

	if (!acpitz_eval_int(az->az_hdl, "_TMP", &tmp) || tmp == 0 ||
	    tmp > ACPITZ_KELVIN_TENTHS + 2000) {
		return (B_FALSE);
	}
	*tmpp = tmp;
	return (B_TRUE);
}

static int
acpitz_temp_read(void *arg, sensor_ioctl_scalar_t *scalar)
{
	acpitz_zone_t *az = arg;
	uint64_t tmp;

	if (!acpitz_read(az, &tmp)) {
		return (EIO);
	}
	scalar->sis_unit = SENSOR_UNIT_CELSIUS;
	scalar->sis_gran = 10;			/* tenths of a degree */
	scalar->sis_prec = 0;			/* not known */
	scalar->sis_value = (int64_t)tmp - ACPITZ_KELVIN_TENTHS;
	return (0);
}

static const ksensor_ops_t acpitz_temp_ops = {
	.kso_kind = ksensor_kind_temperature,
	.kso_scalar = acpitz_temp_read
};

static void
acpitz_critical(acpitz_t *at, acpitz_zone_t *az, uint64_t tmp)
{
	proc_t *initpp;

	if (!az->az_critical) {
		az->az_critical = B_TRUE;
		dev_err(at->at_dip, CE_WARN, "thermal zone %s at %d.%d C, at or "
		    "above its critical %d.%d C", az->az_name,
		    (int)(tmp - ACPITZ_KELVIN_TENTHS) / 10,
		    (int)(tmp - ACPITZ_KELVIN_TENTHS) % 10,
		    (int)(az->az_crt - ACPITZ_KELVIN_TENTHS) / 10,
		    (int)(az->az_crt - ACPITZ_KELVIN_TENTHS) % 10);
	}
	if (acpitz_critical_shutdown == 0 || at->at_shutdown_sent) {
		return;
	}
	at->at_shutdown_sent = B_TRUE;
	dev_err(at->at_dip, CE_WARN, "critical temperature: powering down the "
	    "system");

	mutex_enter(&pidlock);
	initpp = prfind(P_INITPID);
	mutex_exit(&pidlock);
	if (initpp == NULL) {
		halt("Critical temperature");
	}
	psignal(initpp, SIGPWR);
}

/*
 * Polls the zones that have a critical trip point.  AML may block, so this is
 * a thread rather than a timeout.
 */
static void
acpitz_thread(void *arg)
{
	acpitz_t *at = arg;

	mutex_enter(&at->at_mutex);
	while (!at->at_stop) {
		hrtime_t now = gethrtime();
		hrtime_t next = now + SEC2NSEC(3600);

		for (uint_t i = 0; i < at->at_nzones; i++) {
			acpitz_zone_t *az = &at->at_zones[i];
			uint64_t tmp;

			if (!az->az_has_crt) {
				continue;
			}
			if (az->az_next_poll <= now) {
				mutex_exit(&at->at_mutex);
				boolean_t ok = acpitz_read(az, &tmp);
				mutex_enter(&at->at_mutex);
				if (ok && tmp >= az->az_crt) {
					acpitz_critical(at, az, tmp);
				} else if (ok && az->az_critical) {
					az->az_critical = B_FALSE;
					dev_err(at->at_dip, CE_NOTE, "thermal "
					    "zone %s below its critical "
					    "temperature again", az->az_name);
				}
				az->az_next_poll = now +
				    SEC2NSEC(az->az_poll_secs);
			}
			next = MIN(next, az->az_next_poll);
		}
		(void) cv_timedwait_hires(&at->at_cv, &at->at_mutex, next,
		    USEC2NSEC(100000), CALLOUT_FLAG_ABSOLUTE);
	}
	mutex_exit(&at->at_mutex);
	thread_exit();
}

static ACPI_STATUS
acpitz_walk(ACPI_HANDLE hdl, UINT32 level __unused, void *ctx,
    void **rv __unused)
{
	acpitz_t *at = ctx;
	acpitz_zone_t *az;
	ACPI_BUFFER nb;
	char path[5];
	uint64_t tmp, v;

	if (at->at_nzones == ACPITZ_MAX_ZONES) {
		dev_err(at->at_dip, CE_WARN, "more than %d thermal zones, the "
		    "rest are ignored", ACPITZ_MAX_ZONES);
		return (AE_CTRL_TERMINATE);
	}
	az = &at->at_zones[at->at_nzones];
	az->az_acpitz = at;
	az->az_hdl = hdl;

	nb.Length = sizeof (path);
	nb.Pointer = path;
	if (ACPI_FAILURE(AcpiGetName(hdl, ACPI_SINGLE_NAME, &nb))) {
		return (AE_OK);
	}
	path[4] = '\0';
	for (uint_t i = 0; i < 4; i++) {
		char c = path[i];
		az->az_name[i] = (c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c;
	}
	az->az_name[4] = '\0';
	/* names may be padded with underscores: TZ0_ */
	for (int i = 3; i > 0 && az->az_name[i] == '_'; i--) {
		az->az_name[i] = '\0';
	}

	if (!acpitz_read(az, &tmp)) {
		dev_err(at->at_dip, CE_NOTE, "thermal zone %s: no reading from "
		    "_TMP, ignored", az->az_name);
		return (AE_OK);
	}
	if (acpitz_eval_int(hdl, "_CRT", &v) && v > ACPITZ_KELVIN_TENTHS) {
		az->az_has_crt = B_TRUE;
		az->az_crt = v;
	}
	az->az_poll_secs = acpitz_poll_secs;
	if (acpitz_eval_int(hdl, "_TZP", &v) && v != 0) {
		/* tenths of a second; at least a second */
		az->az_poll_secs = MAX(1, (uint_t)(v / 10));
	}

	if (az->az_has_crt) {
		dev_err(at->at_dip, CE_CONT, "?thermal zone %s: %d.%d C, "
		    "critical %d.%d C, polled every %u s\n", az->az_name,
		    (int)(tmp - ACPITZ_KELVIN_TENTHS) / 10,
		    (int)(tmp - ACPITZ_KELVIN_TENTHS) % 10,
		    (int)(az->az_crt - ACPITZ_KELVIN_TENTHS) / 10,
		    (int)(az->az_crt - ACPITZ_KELVIN_TENTHS) % 10,
		    az->az_poll_secs);
	} else {
		dev_err(at->at_dip, CE_CONT, "?thermal zone %s: %d.%d C\n",
		    az->az_name, (int)(tmp - ACPITZ_KELVIN_TENTHS) / 10,
		    (int)(tmp - ACPITZ_KELVIN_TENTHS) % 10);
	}
	at->at_nzones++;
	return (AE_OK);
}

static void
acpitz_destroy(acpitz_t *at)
{
	if (at->at_thread != NULL) {
		mutex_enter(&at->at_mutex);
		at->at_stop = B_TRUE;
		cv_broadcast(&at->at_cv);
		mutex_exit(&at->at_mutex);
		thread_join(at->at_thread->t_did);
	}
	(void) ksensor_remove(at->at_dip, KSENSOR_ALL_IDS);
	cv_destroy(&at->at_cv);
	mutex_destroy(&at->at_mutex);
	kmem_free(at, sizeof (*at));
}

static int
acpitz_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	acpitz_t *at;
	boolean_t poll = B_FALSE;

	if (cmd == DDI_RESUME) {
		return (DDI_SUCCESS);
	} else if (cmd != DDI_ATTACH) {
		return (DDI_FAILURE);
	}
	if (ddi_get_instance(dip) != 0 || acpitz_state != NULL) {
		return (DDI_FAILURE);
	}

	at = kmem_zalloc(sizeof (*at), KM_SLEEP);
	at->at_dip = dip;
	mutex_init(&at->at_mutex, NULL, MUTEX_DRIVER, NULL);
	cv_init(&at->at_cv, NULL, CV_DRIVER, NULL);

	if (ACPI_FAILURE(AcpiWalkNamespace(ACPI_TYPE_THERMAL, ACPI_ROOT_OBJECT,
	    ACPI_UINT32_MAX, acpitz_walk, NULL, at, NULL))) {
		dev_err(dip, CE_WARN, "cannot walk the ACPI namespace");
		acpitz_destroy(at);
		return (DDI_FAILURE);
	}
	if (at->at_nzones == 0) {
		acpitz_destroy(at);
		return (DDI_FAILURE);
	}

	for (uint_t i = 0; i < at->at_nzones; i++) {
		acpitz_zone_t *az = &at->at_zones[i];
		int err;

		err = ksensor_create(dip, &acpitz_temp_ops, az, az->az_name,
		    ACPITZ_CLASS, &az->az_sensor);
		if (err != 0) {
			dev_err(dip, CE_WARN, "cannot create the sensor for "
			    "thermal zone %s: %d", az->az_name, err);
			acpitz_destroy(at);
			return (DDI_FAILURE);
		}
		poll |= az->az_has_crt;
	}

	if (poll) {
		at->at_thread = thread_create(NULL, 0, acpitz_thread, at, 0,
		    &p0, TS_RUN, minclsyspri);
	}
	acpitz_state = at;
	ddi_report_dev(dip);
	return (DDI_SUCCESS);
}

static int
acpitz_detach(dev_info_t *dip __unused, ddi_detach_cmd_t cmd)
{
	if (cmd == DDI_SUSPEND) {
		return (DDI_SUCCESS);
	} else if (cmd != DDI_DETACH || acpitz_state == NULL) {
		return (DDI_FAILURE);
	}
	acpitz_destroy(acpitz_state);
	acpitz_state = NULL;
	return (DDI_SUCCESS);
}

static struct dev_ops acpitz_dev_ops = {
	.devo_rev = DEVO_REV,
	.devo_refcnt = 0,
	.devo_getinfo = nodev,
	.devo_identify = nulldev,
	.devo_probe = nulldev,
	.devo_attach = acpitz_attach,
	.devo_detach = acpitz_detach,
	.devo_reset = nodev,
	.devo_quiesce = ddi_quiesce_not_needed
};

static struct modldrv acpitz_modldrv = {
	.drv_modops = &mod_driverops,
	.drv_linkinfo = "ACPI thermal zones",
	.drv_dev_ops = &acpitz_dev_ops
};

static struct modlinkage acpitz_modlinkage = {
	.ml_rev = MODREV_1,
	.ml_linkage = { &acpitz_modldrv, NULL }
};

int
_init(void)
{
	return (mod_install(&acpitz_modlinkage));
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&acpitz_modlinkage, modinfop));
}

int
_fini(void)
{
	return (mod_remove(&acpitz_modlinkage));
}
