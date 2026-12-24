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

#ifndef _MMIO_UART_NS16550_H
#define	_MMIO_UART_NS16550_H

#include <mmio_uart.h>

/*
 * MMIO UART declarations for NS16550 compatible UARTs, including the
 * Synopsys DesignWare APB UART (as found in Rockchip SoCs).
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint64_t		ns_addr;
	uint64_t		ns_addr_len;
	uint64_t		ns_frequency;
	mmio_uart_type_t	ns_variant;
	uint32_t		ns_reg_shift;	/* register stride, log2 */
	uint32_t		ns_reg_width;	/* access width, bytes: 1 or 4 */
	bool			ns_dw_apb;	/* DesignWare APB (has USR) */

	/* cached register values */
	uint16_t		ns_divisor;
	uint8_t			ns_lcr;
	uint8_t			ns_mcr;
} ns16550_info_t;

extern const mmio_uart_ops_t mmio_uart_ns16550_ops;

#ifdef __cplusplus
}
#endif

#endif /* _MMIO_UART_NS16550_H */
