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
 * MMIO UART implementation for NS16550 compatible UARTs.
 *
 * The registers are the classic 8250/16450/16550 set, placed at
 * (index << ns_reg_shift) from the base and accessed ns_reg_width bytes
 * wide. Arm SoCs commonly use a stride of 4 with 32-bit access (ACPI:
 * SPCR/DBG2 interface types 0x0, 0x1 and 0x12 with a 32-bit GAS, or the
 * "reg-shift" and "reg-io-width" _DSD properties).
 *
 * The Synopsys DesignWare APB UART (HID HISI0031, as used for example by
 * Rockchip RK35xx firmware) ignores writes to LCR while it is busy unless
 * it was configured as 16550-compatible, so LCR writes are made only once
 * the transmitter is empty, are read back, and are retried after clearing
 * the FIFOs.
 */
#include "ns16550.h"
#include "mmio_uart.h"

#include <bootstrap.h>
#include <stand.h>

#define	NS_RBR		0	/* Receive Buffer (DLAB=0, read)	*/
#define	NS_THR		0	/* Transmit Holding (DLAB=0, write)	*/
#define	NS_DLL		0	/* Divisor Latch LSB (DLAB=1)		*/
#define	NS_IER		1	/* Interrupt Enable (DLAB=0)		*/
#define	NS_DLM		1	/* Divisor Latch MSB (DLAB=1)		*/
#define	NS_IIR		2	/* Interrupt Identification (read)	*/
#define	NS_FCR		2	/* FIFO Control (write)			*/
#define	NS_FCR_FIFOEN			(1U << 0)
#define	NS_FCR_RXCLR			(1U << 1)
#define	NS_FCR_TXCLR			(1U << 2)
#define	NS_LCR		3	/* Line Control				*/
#define	NS_LCR_WLS			(3U << 0)
#define	NS_LCR_STB			(1U << 2)
#define	NS_LCR_PEN			(1U << 3)
#define	NS_LCR_EPS			(1U << 4)
#define	NS_LCR_SP			(1U << 5)
#define	NS_LCR_BRK			(1U << 6)
#define	NS_LCR_DLAB			(1U << 7)
#define	NS_MCR		4	/* Modem Control			*/
#define	NS_MCR_DTR			(1U << 0)
#define	NS_MCR_RTS			(1U << 1)
#define	NS_LSR		5	/* Line Status				*/
#define	NS_LSR_DR			(1U << 0)
#define	NS_LSR_THRE			(1U << 5)
#define	NS_LSR_TEMT			(1U << 6)
#define	NS_MSR		6	/* Modem Status				*/
#define	NS_MSR_DCD			(1U << 7)
#define	NS_SCR		7	/* Scratch				*/
#define	DW_USR		31	/* DesignWare UART Status (0x7c @ shift 2) */
#define	DW_USR_BUSY			(1U << 0)

/* Upper bound on polling loops; the UART is either working or it isn't. */
#define	NS_SPIN_MAX	1000000

typedef struct {
	uint64_t	bm_min;
	uint64_t	bm_max;
	uint64_t	bm_val;
} ns16550_baud_match_t;

/*
 * The divisor is an integer, so the rate we read back is approximate:
 * accept anything within 2% of a standard rate.
 */
#define	BAUDMATCH_ENTRY(__b)	{		\
	.bm_min = (__b) - ((__b) / 50),		\
	.bm_max = (__b) + ((__b) / 50),		\
	.bm_val = (__b)				\
}

static const ns16550_baud_match_t ns16550_baud_matchers[] = {
	BAUDMATCH_ENTRY(UINT64_C(115200)),
	BAUDMATCH_ENTRY(UINT64_C(1500000)),
	BAUDMATCH_ENTRY(UINT64_C(57600)),
	BAUDMATCH_ENTRY(UINT64_C(38400)),
	BAUDMATCH_ENTRY(UINT64_C(19200)),
	BAUDMATCH_ENTRY(UINT64_C(9600)),
	BAUDMATCH_ENTRY(UINT64_C(4800)),
	BAUDMATCH_ENTRY(UINT64_C(2400)),
	BAUDMATCH_ENTRY(UINT64_C(1200)),
	BAUDMATCH_ENTRY(UINT64_C(230400)),
	BAUDMATCH_ENTRY(UINT64_C(460800)),
	BAUDMATCH_ENTRY(UINT64_C(921600)),
	BAUDMATCH_ENTRY(UINT64_C(1000000)),
	BAUDMATCH_ENTRY(UINT64_C(1152000)),
	BAUDMATCH_ENTRY(UINT64_C(2000000)),
	BAUDMATCH_ENTRY(UINT64_C(3000000)),
	BAUDMATCH_ENTRY(UINT64_C(4000000)),
};
static const size_t num_ns16550_baud_matchers =
    sizeof (ns16550_baud_matchers) / sizeof (ns16550_baud_matchers[0]);

static uint64_t
ns16550_match_baud(uint64_t baud)
{
	size_t n;

	for (n = 0; n < num_ns16550_baud_matchers; ++n) {
		if (ns16550_baud_matchers[n].bm_min <= baud &&
		    ns16550_baud_matchers[n].bm_max >= baud) {
			return (ns16550_baud_matchers[n].bm_val);
		}
	}

	return (0);
}

static uint8_t
ns16550_read(ns16550_info_t *ns, uint32_t reg)
{
	uint64_t addr = ns->ns_addr + ((uint64_t)reg << ns->ns_reg_shift);

	if (ns->ns_reg_width == 4)
		return ((uint8_t)(*(volatile uint32_t *)addr & 0xFF));
	return (*(volatile uint8_t *)addr);
}

static void
ns16550_write(ns16550_info_t *ns, uint32_t reg, uint8_t val)
{
	uint64_t addr = ns->ns_addr + ((uint64_t)reg << ns->ns_reg_shift);

	if (ns->ns_reg_width == 4)
		*(volatile uint32_t *)addr = val;
	else
		*(volatile uint8_t *)addr = val;
}

static void
ns16550_drain(ns16550_info_t *ns)
{
	uint32_t n;

	for (n = 0; n < NS_SPIN_MAX; ++n) {
		if (ns16550_read(ns, NS_LSR) & NS_LSR_TEMT)
			break;
	}
}

/*
 * Write LCR and make sure that it took. On a DesignWare UART that was not
 * built 16550-compatible, LCR writes are dropped while USR.BUSY is set;
 * clearing the FIFOs ends a pending receive.
 */
static bool
ns16550_write_lcr(ns16550_info_t *ns, uint8_t lcr)
{
	uint32_t tries;

	ns16550_drain(ns);

	for (tries = 0; tries < 1000; ++tries) {
		ns16550_write(ns, NS_LCR, lcr);
		if (ns16550_read(ns, NS_LCR) == lcr)
			return (true);

		if (!ns->ns_dw_apb)
			return (false);

		ns16550_write(ns, NS_FCR,
		    NS_FCR_FIFOEN | NS_FCR_RXCLR | NS_FCR_TXCLR);
		ns16550_drain(ns);
	}

	return (false);
}

/*
 * Read the divisor latch. This needs DLAB, so it changes LCR briefly.
 */
static bool
ns16550_read_divisor(ns16550_info_t *ns, uint8_t lcr, uint16_t *divisor)
{
	uint8_t dll, dlm;

	if (!ns16550_write_lcr(ns, lcr | NS_LCR_DLAB))
		return (false);
	dll = ns16550_read(ns, NS_DLL);
	dlm = ns16550_read(ns, NS_DLM);
	if (!ns16550_write_lcr(ns, lcr & ~NS_LCR_DLAB))
		return (false);

	*divisor = ((uint16_t)dlm << 8) | dll;
	return (true);
}

static bool
ns16550_setup(void *ctx)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;
	uint16_t	divisor = ns->ns_divisor;
	uint8_t		lcr;
	uint8_t		mcr;

	/*
	 * If we have both a clock frequency and a desired speed we can
	 * calculate the divisor. If we can't we keep the current one.
	 */
	if (ns->ns_frequency != 0 && uart->mu_speed != 0) {
		uint64_t d = (ns->ns_frequency + 8 * uart->mu_speed) /
		    (16 * uart->mu_speed);

		if (d == 0 || d > 0xFFFF)
			return (false);
		divisor = (uint16_t)d;
	}

	lcr = 0;
	switch (uart->mu_data_bits) {
	case MMIO_UART_DATA_BITS_8:
		lcr |= 3;
		break;
	case MMIO_UART_DATA_BITS_7:
		lcr |= 2;
		break;
	case MMIO_UART_DATA_BITS_6:
		lcr |= 1;
		break;
	case MMIO_UART_DATA_BITS_5:
		break;
	default:
		return (false);
	}

	switch (uart->mu_parity) {
	case MMIO_UART_PARITY_NONE:
		break;
	case MMIO_UART_PARITY_ODD:
		lcr |= NS_LCR_PEN;
		break;
	case MMIO_UART_PARITY_EVEN:
		lcr |= NS_LCR_PEN | NS_LCR_EPS;
		break;
	case MMIO_UART_PARITY_MARK:
		lcr |= NS_LCR_PEN | NS_LCR_SP;
		break;
	case MMIO_UART_PARITY_SPACE:
		lcr |= NS_LCR_PEN | NS_LCR_EPS | NS_LCR_SP;
		break;
	default:
		return (false);
	}

	switch (uart->mu_stop_bits) {
	case MMIO_UART_STOP_BITS_1:
		break;
	case MMIO_UART_STOP_BITS_2:	/* 1.5 with 5 data bits */
	case MMIO_UART_STOP_BITS_1_5:
		lcr |= NS_LCR_STB;
		break;
	default:
		return (false);
	}

	mcr = ns->ns_mcr & ~(NS_MCR_RTS | NS_MCR_DTR);
	if (!uart->mu_rtsdtr_off)
		mcr |= NS_MCR_RTS | NS_MCR_DTR;

	if (divisor == ns->ns_divisor && lcr == ns->ns_lcr &&
	    mcr == ns->ns_mcr)
		return (true);

	if (divisor != 0 && divisor != ns->ns_divisor) {
		if (!ns16550_write_lcr(ns, lcr | NS_LCR_DLAB))
			return (false);
		ns16550_write(ns, NS_DLL, divisor & 0xFF);
		ns16550_write(ns, NS_DLM, (divisor >> 8) & 0xFF);
		ns->ns_divisor = divisor;
	}

	if (!ns16550_write_lcr(ns, lcr))
		return (false);
	ns->ns_lcr = lcr;

	/*
	 * As with the PL011, we only touch the FIFOs if we're not the stdout,
	 * leaving the firmware's console set-up alone.
	 */
	if (!(uart->mu_flags & MMIO_UART_STDOUT)) {
		ns16550_write(ns, NS_FCR,
		    NS_FCR_FIFOEN | NS_FCR_RXCLR | NS_FCR_TXCLR);
	}

	if (mcr != ns->ns_mcr) {
		ns16550_write(ns, NS_MCR, mcr);
		ns->ns_mcr = mcr;
	}

	return (true);
}

static bool
ns16550_config_check(void *ctx __attribute((unused)), mmio_uart_speed_t speed,
    mmio_uart_data_bits_t dbits, mmio_uart_parity_t parity,
    mmio_uart_stop_bits_t sbits)
{
	/*
	 * LCR.STB means 1.5 stop bits with 5 data bits and 2 otherwise.
	 */
	if (sbits == MMIO_UART_STOP_BITS_1_5 && dbits != MMIO_UART_DATA_BITS_5)
		return (false);
	if (sbits == MMIO_UART_STOP_BITS_2 && dbits == MMIO_UART_DATA_BITS_5)
		return (false);

	return (true);
}

static bool
ns16550_has_carrier(void *ctx)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;

	return ((ns16550_read(ns, NS_MSR) & NS_MSR_DCD) ? true : false);
}

static void
ns16550_putchar(void *ctx, int c)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;
	uint32_t	n;

	for (n = 0; n < NS_SPIN_MAX; ++n) {
		if (ns16550_read(ns, NS_LSR) & NS_LSR_THRE)
			break;
	}
	ns16550_write(ns, NS_THR, (uint8_t)(c & 0xFF));
}

static int
ns16550_ischar(void *ctx)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;

	return ((ns16550_read(ns, NS_LSR) & NS_LSR_DR) ? 1 : 0);
}

static int
ns16550_getchar(void *ctx)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;

	if (ns16550_ischar(ctx) == 0)
		return (-1);

	return ((int)ns16550_read(ns, NS_RBR));
}

static int
ns16550_getspeed(void *ctx)
{
	mmio_uart_t	*uart = ctx;

	return (uart->mu_speed);
}

static void
ns16550_devinfo(void *ctx)
{
	mmio_uart_t	*uart = ctx;
	ns16550_info_t	*ns = uart->mu_ctx;

	printf("\tmmio %#lx (16550%s, stride %u, %u-bit)", ns->ns_addr,
	    ns->ns_dw_apb ? " DesignWare" : "", 1U << ns->ns_reg_shift,
	    ns->ns_reg_width * 8);
}

static int
ns16550_make_tty_hook(void *ctx)
{
	mmio_uart_t		*uart = ctx;
	ns16550_info_t		*ns = uart->mu_ctx;
	mmio_uart_speed_t	speed;
	mmio_uart_data_bits_t	data_bits;
	mmio_uart_parity_t	parity;
	mmio_uart_stop_bits_t	stop_bits;
	uint16_t		divisor = 0;
	uint8_t			lcr;

	if (ns->ns_addr == 0 || ns->ns_addr_len == 0)
		return (-1);

	if (ns->ns_reg_width != 1 && ns->ns_reg_width != 4)
		return (-1);

	/* polled I/O only: mask all interrupts */
	lcr = ns16550_read(ns, NS_LCR);
	if (lcr & NS_LCR_DLAB) {
		lcr &= ~NS_LCR_DLAB;
		(void) ns16550_write_lcr(ns, lcr);
	}
	ns16550_write(ns, NS_IER, 0);

	ns->ns_lcr = lcr;
	ns->ns_mcr = ns16550_read(ns, NS_MCR);
	if (ns16550_read_divisor(ns, lcr, &divisor))
		ns->ns_divisor = divisor;

	/*
	 * We can only determine the speed if we know the clock frequency.
	 */
	speed = 0;
	if (ns->ns_frequency != 0 && ns->ns_divisor != 0)
		speed = ns16550_match_baud(ns->ns_frequency /
		    (16 * (uint64_t)ns->ns_divisor));

	switch (lcr & NS_LCR_WLS) {
	case 3:
		data_bits = MMIO_UART_DATA_BITS_8;
		break;
	case 2:
		data_bits = MMIO_UART_DATA_BITS_7;
		break;
	case 1:
		data_bits = MMIO_UART_DATA_BITS_6;
		break;
	default:
		data_bits = MMIO_UART_DATA_BITS_5;
		break;
	}

	if (!(lcr & NS_LCR_PEN))
		parity = MMIO_UART_PARITY_NONE;
	else if (lcr & NS_LCR_SP)
		parity = (lcr & NS_LCR_EPS) ?
		    MMIO_UART_PARITY_SPACE : MMIO_UART_PARITY_MARK;
	else
		parity = (lcr & NS_LCR_EPS) ?
		    MMIO_UART_PARITY_EVEN : MMIO_UART_PARITY_ODD;

	if (!(lcr & NS_LCR_STB))
		stop_bits = MMIO_UART_STOP_BITS_1;
	else if (data_bits == MMIO_UART_DATA_BITS_5)
		stop_bits = MMIO_UART_STOP_BITS_1_5;
	else
		stop_bits = MMIO_UART_STOP_BITS_2;

	/*
	 * Update the configuration to match the hardware when required.
	 */
	if (uart->mu_flags & MMIO_UART_CONFIG_FROM_HW) {
		if (speed != 0 || uart->mu_speed == 0)
			uart->mu_speed = speed;
		if (uart->mu_speed == 0)
			uart->mu_speed = MMIO_UART_DEFAULT_COMSPEED;
		uart->mu_data_bits = data_bits;
		uart->mu_parity = parity;
		uart->mu_stop_bits = stop_bits;
		uart->mu_ignore_cd = true;
		uart->mu_rtsdtr_off =
		    ((ns->ns_mcr & (NS_MCR_RTS | NS_MCR_DTR)) !=
		    (NS_MCR_RTS | NS_MCR_DTR));
	} else if (uart->mu_speed == 0 && speed != 0) {
		/*
		 * Firmware-specified but "as is" (SPCR baud rate 0): report
		 * the speed the UART is actually running at.
		 */
		uart->mu_speed = speed;
	}

	return (0);
}

static int
ns16550_no_set(struct env_var *ev __attribute((unused)),
    int flags __attribute((unused)), const void *value __attribute((unused)))
{
	return (CMD_OK);
}

static void
ns16550_setenv_u64(struct console *cp, const char *suffix, const char *fmt,
    uint64_t v)
{
	char		name[50];
	char		value[30];

	snprintf(name, sizeof (name), "%s-%s", cp->c_name, suffix);
	snprintf(value, sizeof (value), fmt, (unsigned long long)v);
	unsetenv(name);
	env_setenv(name, EV_VOLATILE, value, ns16550_no_set, env_nounset);
}

static void
ns16550_set_environment(void *ctx)
{
	struct console	*cp = ctx;
	mmio_uart_t	*uart = cp->c_private;
	ns16550_info_t	*ns = uart->mu_ctx;

	ns16550_setenv_u64(cp, "mmio-base", "0x%llx", ns->ns_addr);
	ns16550_setenv_u64(cp, "mmio-size", "0x%llx", ns->ns_addr_len);
	ns16550_setenv_u64(cp, "clock-frequency", "%llu", ns->ns_frequency);
	ns16550_setenv_u64(cp, "reg-shift", "%llu", ns->ns_reg_shift);
	ns16550_setenv_u64(cp, "reg-io-width", "%llu", ns->ns_reg_width);
}

const mmio_uart_ops_t mmio_uart_ns16550_ops = {
	.op_setup		= ns16550_setup,
	.op_config_check	= ns16550_config_check,
	.op_has_carrier		= ns16550_has_carrier,
	.op_putchar		= ns16550_putchar,
	.op_getchar		= ns16550_getchar,
	.op_ischar		= ns16550_ischar,
	.op_getspeed		= ns16550_getspeed,
	.op_devinfo		= ns16550_devinfo,
	.op_make_tty_hook	= ns16550_make_tty_hook,
	.op_set_environment	= ns16550_set_environment,
};
