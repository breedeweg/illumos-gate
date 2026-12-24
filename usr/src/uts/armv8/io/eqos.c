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
 * eqos: the Synopsys DesignWare Ethernet QoS controller (DWC EQoS, the "GMAC"
 * of 4.x and 5.x), on the ACPI platform bus: a PRP0001 device whose _DSD
 * compatible is "snps,dwmac-4.20a", as the RK3566's GMAC1 in the ODROID-M1S's
 * EDK2 firmware.
 *
 * The firmware does the SoC's part and we rely on it: clocks and resets, and
 * the RGMII mode and delays (GRF).  The transmit clock's rate follows the link
 * speed (125, 25, 2.5 MHz) and is set in the CRU, which only the firmware
 * knows: our EDK2 has a _DSM for it (eqos_dsm_uuid, function 1, the speed in
 * Mb/s), called when the link comes up.  Without it the clock stays at the
 * firmware's 125 MHz, so only a 1000 Mb/s link carries traffic; we say so when
 * the PHY comes up slower.
 *
 * One DMA channel, one queue each way.  The device is not cache coherent
 * (_CCA 0): the descriptor rings are in uncached memory, so the CPU and the
 * device never share a cache line of them, and the packet buffers are cached
 * and synced around each use.  Frames are copied to and from the buffers; the
 * controller addresses 32 bits only (no ADDR64 in HW feature 1).
 *
 * The PHY (an RTL8211F on the ODROID-M1S) is driven by mii(4D).  It answers on
 * MDIO address 0 too, its broadcast address; mii would take that for a second
 * PHY and isolate it, which isolates ours, so only one address is shown to it.
 *
 * Not yet: checksum offload, TSO, interrupt moderation, jumbo frames,
 * multicast hash filtering (multicast is passed whole once one is joined),
 * flow control.
 */

#include <sys/types.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/modctl.h>
#include <sys/cmn_err.h>
#include <sys/errno.h>
#include <sys/ksynch.h>
#include <sys/atomic.h>
#include <sys/stream.h>
#include <sys/strsun.h>
#include <sys/ethernet.h>
#include <sys/vlan.h>
#include <sys/random.h>
#include <sys/mac_provider.h>
#include <sys/mac_ether.h>
#include <sys/pattr.h>
#include <sys/dlpi.h>
#include <sys/mii.h>
#include <sys/miiregs.h>
#include <sys/acpi/acpi.h>
#include <sys/acpica.h>

/* MAC registers */
#define	EQOS_MAC_CONFIG		0x0000
#define	EQOS_MAC_CONFIG_IPC	(1U << 27)
#define	EQOS_MAC_CONFIG_PS	(1U << 15)	/* port select: 10/100 */
#define	EQOS_MAC_CONFIG_FES	(1U << 14)	/* 100 (with PS) */
#define	EQOS_MAC_CONFIG_DM	(1U << 13)	/* full duplex */
#define	EQOS_MAC_CONFIG_TE	(1U << 1)
#define	EQOS_MAC_CONFIG_RE	(1U << 0)
#define	EQOS_MAC_PKT_FILTER	0x0008
#define	EQOS_MAC_PKT_FILTER_PM	(1U << 4)	/* pass all multicast */
#define	EQOS_MAC_PKT_FILTER_PR	(1U << 0)	/* promiscuous */
#define	EQOS_MAC_RXQ_CTRL0	0x00a0
#define	EQOS_MAC_RXQ_CTRL0_RXQ0EN_DCB	2	/* queue 0 on, generic */
#define	EQOS_MAC_INTR_ENABLE	0x00b4
#define	EQOS_MAC_VERSION	0x0110
#define	EQOS_MAC_HW_FEATURE(n)	(0x011c + 4 * (n))
#define	EQOS_HWF1_TXFIFOSIZE(v)	(((v) >> 6) & 0x1f)
#define	EQOS_HWF1_RXFIFOSIZE(v)	((v) & 0x1f)
#define	EQOS_MAC_MDIO_ADDR	0x0200
#define	EQOS_MDIO_GB		(1U << 0)	/* busy */
#define	EQOS_MDIO_GOC_READ	(3U << 2)
#define	EQOS_MDIO_GOC_WRITE	(1U << 2)
#define	EQOS_MDIO_CR_SHIFT	8		/* CSR clock range */
#define	EQOS_MDIO_RDA_SHIFT	16		/* register */
#define	EQOS_MDIO_PA_SHIFT	21		/* PHY address */
#define	EQOS_MAC_MDIO_DATA	0x0204
#define	EQOS_MAC_ADDR_HIGH(n)	(0x0300 + 8 * (n))
#define	EQOS_MAC_ADDR_HIGH_AE	(1U << 31)	/* address enable */
#define	EQOS_MAC_ADDR_LOW(n)	(0x0304 + 8 * (n))

/* MMC (counters) */
#define	EQOS_MMC_CONTROL		0x0700
#define	EQOS_MMC_CONTROL_CNTFREEZ	(1U << 3)
#define	EQOS_MMC_RX_INTR_MASK		0x070c
#define	EQOS_MMC_TX_INTR_MASK		0x0710
#define	EQOS_MMC_IPC_RX_INTR_MASK	0x0800

/* MTL */
#define	EQOS_MTL_TXQ0_OPMODE		0x0d00
#define	EQOS_MTL_TXQ0_OPMODE_TQS_SHIFT	16	/* size, 256-byte units - 1 */
#define	EQOS_MTL_TXQ0_OPMODE_TXQEN	(2U << 2)
#define	EQOS_MTL_TXQ0_OPMODE_TSF	(1U << 1)	/* store and forward */
#define	EQOS_MTL_TXQ0_OPMODE_FTQ	(1U << 0)	/* flush */
#define	EQOS_MTL_Q0_INTR_CTRL		0x0d2c
#define	EQOS_MTL_RXQ0_OPMODE		0x0d30
#define	EQOS_MTL_RXQ0_OPMODE_RQS_SHIFT	20	/* size, 256-byte units - 1 */
#define	EQOS_MTL_RXQ0_OPMODE_RSF	(1U << 5)	/* store and forward */

/* DMA */
#define	EQOS_DMA_MODE		0x1000
#define	EQOS_DMA_MODE_SWR	(1U << 0)	/* software reset */
#define	EQOS_DMA_SYSBUS_MODE	0x1004
#define	EQOS_DMA_SYSBUS_WR_OSR_SHIFT	24
#define	EQOS_DMA_SYSBUS_WR_OSR_MASK	(3U << 24)
#define	EQOS_DMA_SYSBUS_RD_OSR_SHIFT	16
#define	EQOS_DMA_SYSBUS_RD_OSR_MASK	(7U << 16)
#define	EQOS_DMA_SYSBUS_MB	(1U << 14)	/* mixed burst */
#define	EQOS_DMA_SYSBUS_BLEN16	(1U << 3)
#define	EQOS_DMA_SYSBUS_BLEN8	(1U << 2)
#define	EQOS_DMA_SYSBUS_BLEN4	(1U << 1)
#define	EQOS_DMA_CH0_CONTROL	0x1100
#define	EQOS_DMA_CH0_CONTROL_DSL_MASK	(7U << 18)	/* descriptor skip */
#define	EQOS_DMA_CH0_CONTROL_PBLX8	(1U << 16)
#define	EQOS_DMA_CH0_TX_CONTROL	0x1104
#define	EQOS_DMA_CH0_PBL_SHIFT	16
#define	EQOS_DMA_CH0_PBL_MASK	(0x3fU << 16)
#define	EQOS_DMA_CH0_TX_CONTROL_OSP	(1U << 4)	/* operate on second */
#define	EQOS_DMA_CH0_TX_CONTROL_ST	(1U << 0)
#define	EQOS_DMA_CH0_RX_CONTROL	0x1108
#define	EQOS_DMA_CH0_RX_CONTROL_RBSZ_SHIFT	1
#define	EQOS_DMA_CH0_RX_CONTROL_RBSZ_MASK	(0x3fffU << 1)
#define	EQOS_DMA_CH0_RX_CONTROL_SR	(1U << 0)
#define	EQOS_DMA_CH0_TX_BASE_HI	0x1110
#define	EQOS_DMA_CH0_TX_BASE	0x1114
#define	EQOS_DMA_CH0_RX_BASE_HI	0x1118
#define	EQOS_DMA_CH0_RX_BASE	0x111c
#define	EQOS_DMA_CH0_TX_TAIL	0x1120
#define	EQOS_DMA_CH0_RX_TAIL	0x1128
#define	EQOS_DMA_CH0_TX_RING_LEN	0x112c
#define	EQOS_DMA_CH0_RX_RING_LEN	0x1130
#define	EQOS_DMA_CH0_INTR_ENABLE	0x1134
#define	EQOS_DMA_CH0_STATUS	0x1160
/* bits of both */
#define	EQOS_DMA_CH0_NIS	(1U << 15)	/* normal summary */
#define	EQOS_DMA_CH0_AIS	(1U << 14)	/* abnormal summary */
#define	EQOS_DMA_CH0_FBE	(1U << 12)	/* fatal bus error */
#define	EQOS_DMA_CH0_RBU	(1U << 7)	/* receive buffer unavailable */
#define	EQOS_DMA_CH0_RI		(1U << 6)
#define	EQOS_DMA_CH0_TI		(1U << 0)
#define	EQOS_DMA_CH0_INTRS	(EQOS_DMA_CH0_NIS | EQOS_DMA_CH0_AIS | \
	EQOS_DMA_CH0_FBE | EQOS_DMA_CH0_RBU | EQOS_DMA_CH0_RI | EQOS_DMA_CH0_TI)

/* Descriptors: the read format we give, the write-back format we get back */
typedef struct eqos_desc {
	volatile uint32_t	d_des0;
	volatile uint32_t	d_des1;
	volatile uint32_t	d_des2;
	volatile uint32_t	d_des3;
} eqos_desc_t;

#define	EQOS_TDES2_IOC		(1U << 31)	/* interrupt on completion */
#define	EQOS_TDES2_B1L_MASK	0x3fffU		/* buffer 1 length */
#define	EQOS_TDES3_OWN		(1U << 31)
#define	EQOS_TDES3_FD		(1U << 29)	/* first */
#define	EQOS_TDES3_LD		(1U << 28)	/* last */
#define	EQOS_TDES3_ES		(1U << 15)	/* error summary (write-back) */
#define	EQOS_TDES3_CIC_FULL	(3U << 16)	/* IP header and payload sums */
#define	EQOS_TDES3_FL_MASK	0x7fffU		/* frame length */

#define	EQOS_RDES3_OWN		(1U << 31)
#define	EQOS_RDES3_IOC		(1U << 30)	/* read format */
#define	EQOS_RDES3_BUF1V	(1U << 24)	/* read format */
#define	EQOS_RDES3_FD		(1U << 29)	/* write-back format */
#define	EQOS_RDES3_LD		(1U << 28)
#define	EQOS_RDES3_ES		(1U << 15)
#define	EQOS_RDES3_RS1V		(1U << 26)	/* RDES1 is valid */
#define	EQOS_RDES3_PL_MASK	0x7fffU		/* packet length, with FCS */
#define	EQOS_RDES1_IPCE		(1U << 7)	/* payload checksum error */
#define	EQOS_RDES1_IPCB		(1U << 6)	/* checksums bypassed */
#define	EQOS_RDES1_IPV4		(1U << 4)
#define	EQOS_RDES1_IPHE		(1U << 3)	/* IP header error */
#define	EQOS_RDES1_PT_MASK	7U		/* payload type */
#define	EQOS_RDES1_PT_UDP	1
#define	EQOS_RDES1_PT_TCP	2

#define	EQOS_NTXDESC		256
#define	EQOS_NRXDESC		256
#define	EQOS_BUFSZ		2048	/* one per descriptor */
#define	EQOS_NRXBUF		(2 * EQOS_NRXDESC)	/* half to loan */
#define	EQOS_RX_RBSZ		(EQOS_BUFSZ - 8)	/* room for the offset */
#define	EQOS_TX_RECLAIM		32	/* reclaim when fewer are free */
#define	EQOS_TX_IOC_EVERY	16	/* a transmit interrupt per so many */
#define	EQOS_MAX_FRAME		(ETHERMAX + VLAN_TAGSZ)

typedef struct eqos_dma {
	ddi_dma_handle_t	ed_dmah;
	ddi_acc_handle_t	ed_acch;
	caddr_t			ed_va;
	uint64_t		ed_pa;
	size_t			ed_len;
} eqos_dma_t;

typedef struct eqos_stats {
	uint64_t	es_ipackets;
	uint64_t	es_rbytes;
	uint64_t	es_multircv;
	uint64_t	es_brdcstrcv;
	uint64_t	es_ierrors;
	uint64_t	es_norcvbuf;
	uint64_t	es_toolong;
	uint64_t	es_opackets;
	uint64_t	es_obytes;
	uint64_t	es_multixmt;
	uint64_t	es_brdcstxmt;
	uint64_t	es_oerrors;
	uint64_t	es_noxmtbuf;
	uint64_t	es_rbu;
	uint64_t	es_fbe;
	uint64_t	es_rx_loaned;		/* frames passed up in place */
	uint64_t	es_rx_copied;
} eqos_stats_t;

struct eqos;

/* A receive buffer, and its free routine for when it is loaned up */
typedef struct eqos_rxbuf {
	struct eqos	*rb_ep;
	uint_t		rb_idx;
	frtn_t		rb_frtn;
} eqos_rxbuf_t;

typedef struct eqos {
	dev_info_t		*e_dip;
	ddi_acc_handle_t	e_regh;
	caddr_t			e_regs;

	kmutex_t		e_genlock;	/* MAC and DMA setup */
	kmutex_t		e_txlock;
	kmutex_t		e_rxlock;
	kmutex_t		e_mdiolock;

	ddi_intr_handle_t	e_intrh;
	uint_t			e_intr_pri;
	boolean_t		e_intr_added;

	mac_handle_t		e_mh;
	mii_handle_t		e_mii;
	uint8_t			e_phyaddr;
	link_state_t		e_link;
	boolean_t		e_speed_dsm;	/* firmware sets the clock */

	uint32_t		e_hwf[3];
	uint8_t			e_fw_mac[ETHERADDRL];	/* left by firmware */
	uint8_t			e_mac[ETHERADDRL];
	boolean_t		e_promisc;
	uint_t			e_nmcast;
	boolean_t		e_running;

	eqos_dma_t		e_txring;	/* uncached */
	eqos_dma_t		e_rxring;
	eqos_dma_t		e_txbufs;	/* cached */
	eqos_dma_t		e_rxbufs;
	eqos_desc_t		*e_txd;
	eqos_desc_t		*e_rxd;
	uint_t			e_tx_head;	/* next to fill */
	uint_t			e_tx_tail;	/* next to reclaim */
	uint_t			e_tx_free;
	boolean_t		e_tx_blocked;
	uint_t			e_rx_head;	/* next to look at */
	uint_t			e_rx_off;	/* where in a buffer a frame starts */
	uint16_t		e_rxd_buf[EQOS_NRXDESC];	/* each one's buffer */
	eqos_rxbuf_t		e_rxbuf[EQOS_NRXBUF];
	kmutex_t		e_rxfreelock;
	uint16_t		e_rx_free[EQOS_NRXBUF];	/* buffers not in use */
	uint_t			e_rx_nfree;
	volatile uint_t		e_rx_nloaned;

	eqos_stats_t		e_stats;
} eqos_t;

static void *eqos_state;

static const uint8_t eqos_brdcst[ETHERADDRL] = {
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff
};

/*
 * The MDIO clock is the CSR clock divided according to CR.  5 divides by
 * 124, which keeps MDC under its 2.5 MHz limit for any CSR clock up to
 * 300 MHz; slow, but right whatever the firmware set the clock to.
 */
uint_t eqos_mdio_cr = 5;
/* DMA programmable burst length, in beats, times 8 (PBLX8) */
uint_t eqos_pbl = 8;
/* Receive: see eqos_rx_frame() */
uint_t eqos_rx_loan_min = 256;
uint_t eqos_rx_off = 2;

static ddi_device_acc_attr_t eqos_regs_attr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V1,
	.devacc_attr_endian_flags = DDI_STRUCTURE_LE_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
	.devacc_attr_access = DDI_DEFAULT_ACC,
};

static ddi_device_acc_attr_t eqos_mem_attr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V0,
	.devacc_attr_endian_flags = DDI_NEVERSWAP_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
};

/* 32-bit addresses; one cookie; cache-line aligned */
static ddi_dma_attr_t eqos_dma_attr = {
	.dma_attr_version = DMA_ATTR_V0,
	.dma_attr_addr_lo = 0,
	.dma_attr_addr_hi = 0xffffffffULL,
	.dma_attr_count_max = 0xffffffffULL,
	.dma_attr_align = 64,
	.dma_attr_burstsizes = 0x7f,
	.dma_attr_minxfer = 1,
	.dma_attr_maxxfer = 0xffffffffULL,
	.dma_attr_seg = 0xffffffffULL,
	.dma_attr_sgllen = 1,
	.dma_attr_granular = 1,
	.dma_attr_flags = 0,
};

static uint32_t
eqos_get32(eqos_t *ep, uint_t off)
{
	return (ddi_get32(ep->e_regh, (uint32_t *)(ep->e_regs + off)));
}

static void
eqos_put32(eqos_t *ep, uint_t off, uint32_t val)
{
	ddi_put32(ep->e_regh, (uint32_t *)(ep->e_regs + off), val);
}

/*
 * MDIO
 */

/* Wait for the MDIO interface to be idle: at most 10 ms */
static int
eqos_mdio_wait(eqos_t *ep)
{
	for (uint_t i = 0; i < 1000; i++) {
		if ((eqos_get32(ep, EQOS_MAC_MDIO_ADDR) & EQOS_MDIO_GB) == 0)
			return (0);
		drv_usecwait(10);
	}
	return (ETIMEDOUT);
}

static int
eqos_mdio_read(eqos_t *ep, uint8_t phy, uint8_t reg, uint16_t *valp)
{
	int err;

	mutex_enter(&ep->e_mdiolock);
	if ((err = eqos_mdio_wait(ep)) == 0) {
		eqos_put32(ep, EQOS_MAC_MDIO_ADDR,
		    ((uint32_t)phy << EQOS_MDIO_PA_SHIFT) |
		    ((uint32_t)reg << EQOS_MDIO_RDA_SHIFT) |
		    (eqos_mdio_cr << EQOS_MDIO_CR_SHIFT) |
		    EQOS_MDIO_GOC_READ | EQOS_MDIO_GB);
		if ((err = eqos_mdio_wait(ep)) == 0)
			*valp = eqos_get32(ep, EQOS_MAC_MDIO_DATA) & 0xffff;
	}
	mutex_exit(&ep->e_mdiolock);
	return (err);
}

static int
eqos_mdio_write(eqos_t *ep, uint8_t phy, uint8_t reg, uint16_t val)
{
	int err;

	mutex_enter(&ep->e_mdiolock);
	if ((err = eqos_mdio_wait(ep)) == 0) {
		eqos_put32(ep, EQOS_MAC_MDIO_DATA, val);
		eqos_put32(ep, EQOS_MAC_MDIO_ADDR,
		    ((uint32_t)phy << EQOS_MDIO_PA_SHIFT) |
		    ((uint32_t)reg << EQOS_MDIO_RDA_SHIFT) |
		    (eqos_mdio_cr << EQOS_MDIO_CR_SHIFT) |
		    EQOS_MDIO_GOC_WRITE | EQOS_MDIO_GB);
		err = eqos_mdio_wait(ep);
	}
	mutex_exit(&ep->e_mdiolock);
	return (err);
}

/* mii(4D) sees our PHY only */
static uint16_t
eqos_mii_read(void *arg, uint8_t phy, uint8_t reg)
{
	eqos_t *ep = arg;
	uint16_t val;

	if (phy != ep->e_phyaddr || eqos_mdio_read(ep, phy, reg, &val) != 0)
		return (0xffff);
	return (val);
}

static void
eqos_mii_write(void *arg, uint8_t phy, uint8_t reg, uint16_t val)
{
	eqos_t *ep = arg;

	if (phy == ep->e_phyaddr)
		(void) eqos_mdio_write(ep, phy, reg, val);
}

/* Set the MAC's speed and duplex to the link's */
static void
eqos_mac_link(eqos_t *ep)
{
	int speed = mii_get_speed(ep->e_mii);	/* Mb/s */
	link_duplex_t duplex = mii_get_duplex(ep->e_mii);
	uint32_t cfg;

	mutex_enter(&ep->e_genlock);
	cfg = eqos_get32(ep, EQOS_MAC_CONFIG);
	cfg &= ~(EQOS_MAC_CONFIG_PS | EQOS_MAC_CONFIG_FES | EQOS_MAC_CONFIG_DM);
	if (speed == 100)
		cfg |= EQOS_MAC_CONFIG_PS | EQOS_MAC_CONFIG_FES;
	else if (speed == 10)
		cfg |= EQOS_MAC_CONFIG_PS;
	if (duplex == LINK_DUPLEX_FULL)
		cfg |= EQOS_MAC_CONFIG_DM;
	eqos_put32(ep, EQOS_MAC_CONFIG, cfg);
	mutex_exit(&ep->e_genlock);
}

/*
 * The firmware's transmit clock method: _DSM 7cc87364-ab34-45f2-83cf-
 * 292f9fa811bf; function 0 the functions it has (a bitmap), function 1 sets
 * the clock for a speed in Mb/s (10, 100, 1000) and returns it, 0 if none.
 */
static uint8_t eqos_dsm_uuid[16] = {
	0x64, 0x73, 0xc8, 0x7c, 0x34, 0xab, 0xf2, 0x45,
	0x83, 0xcf, 0x29, 0x2f, 0x9f, 0xa8, 0x11, 0xbf
};

static uint64_t
eqos_dsm(eqos_t *ep, uint64_t func, uint64_t arg)
{
	ACPI_HANDLE	hdl;
	ACPI_OBJECT	args[4], pkg, *ret;
	ACPI_OBJECT_LIST arglist;
	ACPI_BUFFER	rb = { ACPI_ALLOCATE_BUFFER, NULL };
	uint64_t	rv = 0;

	if (ACPI_FAILURE(acpica_get_handle(ep->e_dip, &hdl)))
		return (0);
	pkg.Type = ACPI_TYPE_INTEGER;
	pkg.Integer.Value = arg;
	args[0].Type = ACPI_TYPE_BUFFER;
	args[0].Buffer.Length = sizeof (eqos_dsm_uuid);
	args[0].Buffer.Pointer = eqos_dsm_uuid;
	args[1].Type = ACPI_TYPE_INTEGER;
	args[1].Integer.Value = 0;
	args[2].Type = ACPI_TYPE_INTEGER;
	args[2].Integer.Value = func;
	args[3].Type = ACPI_TYPE_PACKAGE;
	args[3].Package.Count = 1;
	args[3].Package.Elements = &pkg;
	arglist.Count = 4;
	arglist.Pointer = args;

	if (ACPI_SUCCESS(AcpiEvaluateObject(hdl, "_DSM", &arglist, &rb)) &&
	    rb.Pointer != NULL) {
		ret = rb.Pointer;
		if (ret->Type == ACPI_TYPE_INTEGER) {
			rv = ret->Integer.Value;
		} else if (ret->Type == ACPI_TYPE_BUFFER &&
		    ret->Buffer.Length > 0) {
			rv = ret->Buffer.Pointer[0];
		}
	}
	if (rb.Pointer != NULL)
		AcpiOsFree(rb.Pointer);
	return (rv);
}

static void
eqos_mii_notify(void *arg, link_state_t link)
{
	eqos_t *ep = arg;

	if (link == LINK_STATE_UP) {
		int speed = mii_get_speed(ep->e_mii);	/* Mb/s */

		eqos_mac_link(ep);
		if (ep->e_speed_dsm) {
			if (eqos_dsm(ep, 1, speed) != (uint64_t)speed) {
				dev_err(ep->e_dip, CE_WARN, "link at %d Mb/s: "
				    "the firmware didn't set the transmit "
				    "clock for it", speed);
			}
		} else if (speed != 1000) {
			dev_err(ep->e_dip, CE_WARN, "link at %d Mb/s: the "
			    "transmit clock is set for 1000 Mb/s only", speed);
		}
	}
	ep->e_link = link;
	mac_link_update(ep->e_mh, link);
}

static mii_ops_t eqos_mii_ops = {
	.mii_version = MII_OPS_VERSION,
	.mii_read = eqos_mii_read,
	.mii_write = eqos_mii_write,
	.mii_notify = eqos_mii_notify,
	.mii_reset = NULL,
};

/*
 * DMA memory
 */

static int
eqos_dma_alloc(eqos_t *ep, eqos_dma_t *dp, size_t len, uint_t memflags,
    uint_t bindflags)
{
	ddi_dma_cookie_t cookie;
	uint_t ncookies;
	size_t real;

	if (ddi_dma_alloc_handle(ep->e_dip, &eqos_dma_attr, DDI_DMA_SLEEP, NULL,
	    &dp->ed_dmah) != DDI_SUCCESS) {
		dp->ed_dmah = NULL;
		return (DDI_FAILURE);
	}
	if (ddi_dma_mem_alloc(dp->ed_dmah, len, &eqos_mem_attr, memflags,
	    DDI_DMA_SLEEP, NULL, &dp->ed_va, &real, &dp->ed_acch) !=
	    DDI_SUCCESS) {
		ddi_dma_free_handle(&dp->ed_dmah);
		dp->ed_dmah = NULL;
		return (DDI_FAILURE);
	}
	if (ddi_dma_addr_bind_handle(dp->ed_dmah, NULL, dp->ed_va, len,
	    bindflags, DDI_DMA_SLEEP, NULL, &cookie, &ncookies) !=
	    DDI_DMA_MAPPED) {
		ddi_dma_mem_free(&dp->ed_acch);
		ddi_dma_free_handle(&dp->ed_dmah);
		dp->ed_dmah = NULL;
		return (DDI_FAILURE);
	}
	ASSERT3U(ncookies, ==, 1);
	dp->ed_pa = cookie.dmac_laddress;
	dp->ed_len = len;
	bzero(dp->ed_va, len);
	(void) ddi_dma_sync(dp->ed_dmah, 0, len, DDI_DMA_SYNC_FORDEV);
	return (DDI_SUCCESS);
}

static void
eqos_dma_free(eqos_dma_t *dp)
{
	if (dp->ed_dmah == NULL)
		return;
	(void) ddi_dma_unbind_handle(dp->ed_dmah);
	ddi_dma_mem_free(&dp->ed_acch);
	ddi_dma_free_handle(&dp->ed_dmah);
	dp->ed_dmah = NULL;
}

static void
eqos_free_rings(eqos_t *ep)
{
	eqos_dma_free(&ep->e_txring);
	eqos_dma_free(&ep->e_rxring);
	eqos_dma_free(&ep->e_txbufs);
	eqos_dma_free(&ep->e_rxbufs);
}

static int
eqos_alloc_rings(eqos_t *ep)
{
	/* The rings uncached (as ehci and ohci off PCI) */
	const uint_t ringflags = DDI_DMA_CONSISTENT | IOMEM_DATA_UC_WR_COMBINE;

	if (eqos_dma_alloc(ep, &ep->e_txring,
	    EQOS_NTXDESC * sizeof (eqos_desc_t), ringflags,
	    DDI_DMA_RDWR | DDI_DMA_CONSISTENT) != DDI_SUCCESS ||
	    eqos_dma_alloc(ep, &ep->e_rxring,
	    EQOS_NRXDESC * sizeof (eqos_desc_t), ringflags,
	    DDI_DMA_RDWR | DDI_DMA_CONSISTENT) != DDI_SUCCESS ||
	    eqos_dma_alloc(ep, &ep->e_txbufs, EQOS_NTXDESC * EQOS_BUFSZ,
	    DDI_DMA_STREAMING, DDI_DMA_WRITE | DDI_DMA_STREAMING) !=
	    DDI_SUCCESS ||
	    eqos_dma_alloc(ep, &ep->e_rxbufs, EQOS_NRXBUF * EQOS_BUFSZ,
	    DDI_DMA_STREAMING, DDI_DMA_READ | DDI_DMA_STREAMING) !=
	    DDI_SUCCESS) {
		eqos_free_rings(ep);
		return (DDI_FAILURE);
	}
	ep->e_txd = (eqos_desc_t *)ep->e_txring.ed_va;
	ep->e_rxd = (eqos_desc_t *)ep->e_rxring.ed_va;
	return (DDI_SUCCESS);
}

static uint32_t
eqos_desc_pa(eqos_dma_t *ring, uint_t i)
{
	return ((uint32_t)(ring->ed_pa + i * sizeof (eqos_desc_t)));
}

static void
eqos_desc_sync(eqos_dma_t *ring, uint_t i, uint_t how)
{
	(void) ddi_dma_sync(ring->ed_dmah, i * sizeof (eqos_desc_t),
	    sizeof (eqos_desc_t), how);
}

/* Give receive descriptor i its buffer and the device */
static void
eqos_rx_arm(eqos_t *ep, uint_t i)
{
	eqos_desc_t *d = &ep->e_rxd[i];
	uint_t b = ep->e_rxd_buf[i];

	(void) ddi_dma_sync(ep->e_rxbufs.ed_dmah, b * EQOS_BUFSZ, EQOS_BUFSZ,
	    DDI_DMA_SYNC_FORDEV);
	d->d_des0 = (uint32_t)(ep->e_rxbufs.ed_pa + b * EQOS_BUFSZ +
	    ep->e_rx_off);
	d->d_des1 = 0;
	d->d_des2 = 0;
	membar_producer();
	d->d_des3 = EQOS_RDES3_OWN | EQOS_RDES3_IOC | EQOS_RDES3_BUF1V;
	eqos_desc_sync(&ep->e_rxring, i, DDI_DMA_SYNC_FORDEV);
}

/*
 * Start and stop
 */

static int
eqos_reset(eqos_t *ep)
{
	eqos_put32(ep, EQOS_DMA_MODE,
	    eqos_get32(ep, EQOS_DMA_MODE) | EQOS_DMA_MODE_SWR);
	for (uint_t i = 0; i < 100000; i++) {
		if ((eqos_get32(ep, EQOS_DMA_MODE) & EQOS_DMA_MODE_SWR) == 0)
			return (0);
		drv_usecwait(10);
	}
	return (ETIMEDOUT);
}

/* The receive filter: our address, promiscuous, multicast */
static void
eqos_set_filter(eqos_t *ep)
{
	const uint8_t *m = ep->e_mac;
	uint32_t filt = 0;

	ASSERT(MUTEX_HELD(&ep->e_genlock));
	eqos_put32(ep, EQOS_MAC_ADDR_HIGH(0), EQOS_MAC_ADDR_HIGH_AE |
	    ((uint32_t)m[5] << 8) | m[4]);
	eqos_put32(ep, EQOS_MAC_ADDR_LOW(0), ((uint32_t)m[3] << 24) |
	    ((uint32_t)m[2] << 16) | ((uint32_t)m[1] << 8) | m[0]);
	if (ep->e_promisc)
		filt |= EQOS_MAC_PKT_FILTER_PR;
	if (ep->e_nmcast > 0)
		filt |= EQOS_MAC_PKT_FILTER_PM;
	eqos_put32(ep, EQOS_MAC_PKT_FILTER, filt);
}

static int
eqos_hw_start(eqos_t *ep)
{
	uint32_t v, txq, rxq;

	ASSERT(MUTEX_HELD(&ep->e_genlock));
	if (eqos_reset(ep) != 0) {
		dev_err(ep->e_dip, CE_WARN, "DMA soft reset did not complete");
		return (EIO);
	}

	/* AXI: outstanding requests, bursts of 16, 8 and 4, mixed burst */
	v = eqos_get32(ep, EQOS_DMA_SYSBUS_MODE);
	v &= ~(EQOS_DMA_SYSBUS_WR_OSR_MASK | EQOS_DMA_SYSBUS_RD_OSR_MASK);
	v |= (3U << EQOS_DMA_SYSBUS_WR_OSR_SHIFT) |
	    (7U << EQOS_DMA_SYSBUS_RD_OSR_SHIFT) | EQOS_DMA_SYSBUS_MB |
	    EQOS_DMA_SYSBUS_BLEN16 | EQOS_DMA_SYSBUS_BLEN8 |
	    EQOS_DMA_SYSBUS_BLEN4;
	eqos_put32(ep, EQOS_DMA_SYSBUS_MODE, v);

	/* The rings */
	mutex_enter(&ep->e_rxlock);
	mutex_enter(&ep->e_txlock);
	bzero(ep->e_txd, EQOS_NTXDESC * sizeof (eqos_desc_t));
	(void) ddi_dma_sync(ep->e_txring.ed_dmah, 0, 0, DDI_DMA_SYNC_FORDEV);
	ep->e_tx_head = ep->e_tx_tail = 0;
	ep->e_tx_free = EQOS_NTXDESC;
	ep->e_tx_blocked = B_FALSE;
	ep->e_rx_off = eqos_rx_off & 7;
	for (uint_t i = 0; i < EQOS_NRXDESC; i++)
		eqos_rx_arm(ep, i);
	ep->e_rx_head = 0;

	eqos_put32(ep, EQOS_DMA_CH0_TX_BASE_HI, 0);
	eqos_put32(ep, EQOS_DMA_CH0_TX_BASE, eqos_desc_pa(&ep->e_txring, 0));
	eqos_put32(ep, EQOS_DMA_CH0_TX_RING_LEN, EQOS_NTXDESC - 1);
	eqos_put32(ep, EQOS_DMA_CH0_TX_TAIL, eqos_desc_pa(&ep->e_txring, 0));
	eqos_put32(ep, EQOS_DMA_CH0_RX_BASE_HI, 0);
	eqos_put32(ep, EQOS_DMA_CH0_RX_BASE, eqos_desc_pa(&ep->e_rxring, 0));
	eqos_put32(ep, EQOS_DMA_CH0_RX_RING_LEN, EQOS_NRXDESC - 1);
	/* Everything is the device's: the tail one past the last */
	eqos_put32(ep, EQOS_DMA_CH0_RX_TAIL,
	    eqos_desc_pa(&ep->e_rxring, EQOS_NRXDESC));
	mutex_exit(&ep->e_txlock);
	mutex_exit(&ep->e_rxlock);

	/* DMA channel: 16-byte descriptors, bursts */
	v = eqos_get32(ep, EQOS_DMA_CH0_CONTROL);
	v &= ~EQOS_DMA_CH0_CONTROL_DSL_MASK;
	v |= EQOS_DMA_CH0_CONTROL_PBLX8;
	eqos_put32(ep, EQOS_DMA_CH0_CONTROL, v);
	v = eqos_get32(ep, EQOS_DMA_CH0_TX_CONTROL);
	v &= ~EQOS_DMA_CH0_PBL_MASK;
	v |= (eqos_pbl << EQOS_DMA_CH0_PBL_SHIFT) | EQOS_DMA_CH0_TX_CONTROL_OSP;
	eqos_put32(ep, EQOS_DMA_CH0_TX_CONTROL, v);
	v = eqos_get32(ep, EQOS_DMA_CH0_RX_CONTROL);
	v &= ~(EQOS_DMA_CH0_PBL_MASK | EQOS_DMA_CH0_RX_CONTROL_RBSZ_MASK);
	v |= (eqos_pbl << EQOS_DMA_CH0_PBL_SHIFT) |
	    (EQOS_RX_RBSZ << EQOS_DMA_CH0_RX_CONTROL_RBSZ_SHIFT);
	eqos_put32(ep, EQOS_DMA_CH0_RX_CONTROL, v);

	/* No counter interrupts; counters frozen (we count ourselves) */
	eqos_put32(ep, EQOS_MMC_RX_INTR_MASK, 0xffffffff);
	eqos_put32(ep, EQOS_MMC_TX_INTR_MASK, 0xffffffff);
	eqos_put32(ep, EQOS_MMC_IPC_RX_INTR_MASK, 0xffffffff);
	eqos_put32(ep, EQOS_MMC_CONTROL, EQOS_MMC_CONTROL_CNTFREEZ);

	/* MTL: store and forward, the whole FIFO to queue 0 each way */
	txq = (128U << EQOS_HWF1_TXFIFOSIZE(ep->e_hwf[1])) / 256 - 1;
	rxq = (128U << EQOS_HWF1_RXFIFOSIZE(ep->e_hwf[1])) / 256 - 1;
	eqos_put32(ep, EQOS_MTL_TXQ0_OPMODE,
	    (txq << EQOS_MTL_TXQ0_OPMODE_TQS_SHIFT) |
	    EQOS_MTL_TXQ0_OPMODE_TXQEN | EQOS_MTL_TXQ0_OPMODE_TSF);
	eqos_put32(ep, EQOS_MTL_RXQ0_OPMODE,
	    (rxq << EQOS_MTL_RXQ0_OPMODE_RQS_SHIFT) | EQOS_MTL_RXQ0_OPMODE_RSF);
	eqos_put32(ep, EQOS_MTL_Q0_INTR_CTRL, 0);
	eqos_put32(ep, EQOS_MAC_RXQ_CTRL0, EQOS_MAC_RXQ_CTRL0_RXQ0EN_DCB);
	eqos_put32(ep, EQOS_MAC_INTR_ENABLE, 0);

	eqos_set_filter(ep);

	/* Start the DMA, then the MAC */
	eqos_put32(ep, EQOS_DMA_CH0_STATUS, 0xffffffff);
	eqos_put32(ep, EQOS_DMA_CH0_INTR_ENABLE, EQOS_DMA_CH0_INTRS);
	eqos_put32(ep, EQOS_DMA_CH0_TX_CONTROL,
	    eqos_get32(ep, EQOS_DMA_CH0_TX_CONTROL) | EQOS_DMA_CH0_TX_CONTROL_ST);
	eqos_put32(ep, EQOS_DMA_CH0_RX_CONTROL,
	    eqos_get32(ep, EQOS_DMA_CH0_RX_CONTROL) | EQOS_DMA_CH0_RX_CONTROL_SR);
	v = eqos_get32(ep, EQOS_MAC_CONFIG);
	v |= EQOS_MAC_CONFIG_IPC | EQOS_MAC_CONFIG_TE | EQOS_MAC_CONFIG_RE;
	eqos_put32(ep, EQOS_MAC_CONFIG, v);
	return (0);
}

static void
eqos_hw_stop(eqos_t *ep)
{
	uint32_t v;
	uint_t i;

	ASSERT(MUTEX_HELD(&ep->e_genlock));
	eqos_put32(ep, EQOS_MAC_CONFIG,
	    eqos_get32(ep, EQOS_MAC_CONFIG) & ~EQOS_MAC_CONFIG_RE);
	eqos_put32(ep, EQOS_DMA_CH0_RX_CONTROL,
	    eqos_get32(ep, EQOS_DMA_CH0_RX_CONTROL) &
	    ~EQOS_DMA_CH0_RX_CONTROL_SR);
	eqos_put32(ep, EQOS_DMA_CH0_TX_CONTROL,
	    eqos_get32(ep, EQOS_DMA_CH0_TX_CONTROL) &
	    ~EQOS_DMA_CH0_TX_CONTROL_ST);
	v = eqos_get32(ep, EQOS_MTL_TXQ0_OPMODE) | EQOS_MTL_TXQ0_OPMODE_FTQ;
	eqos_put32(ep, EQOS_MTL_TXQ0_OPMODE, v);
	for (i = 0; i < 10000; i++) {
		if ((eqos_get32(ep, EQOS_MTL_TXQ0_OPMODE) &
		    EQOS_MTL_TXQ0_OPMODE_FTQ) == 0)
			break;
		drv_usecwait(10);
	}
	if (i == 10000)
		dev_err(ep->e_dip, CE_WARN, "transmit queue flush timed out");
	eqos_put32(ep, EQOS_MAC_CONFIG,
	    eqos_get32(ep, EQOS_MAC_CONFIG) & ~EQOS_MAC_CONFIG_TE);
	eqos_put32(ep, EQOS_DMA_CH0_INTR_ENABLE, 0);
	eqos_put32(ep, EQOS_DMA_CH0_STATUS, 0xffffffff);
}

/*
 * Transmit
 */

/* Take back what the device has sent */
static void
eqos_tx_reclaim(eqos_t *ep)
{
	ASSERT(MUTEX_HELD(&ep->e_txlock));
	while (ep->e_tx_free < EQOS_NTXDESC) {
		uint_t i = ep->e_tx_tail;
		eqos_desc_t *d = &ep->e_txd[i];
		uint32_t des3;

		eqos_desc_sync(&ep->e_txring, i, DDI_DMA_SYNC_FORKERNEL);
		des3 = d->d_des3;
		if (des3 & EQOS_TDES3_OWN)
			break;
		if ((des3 & EQOS_TDES3_LD) && (des3 & EQOS_TDES3_ES))
			ep->e_stats.es_oerrors++;
		ep->e_tx_tail = (i + 1) % EQOS_NTXDESC;
		ep->e_tx_free++;
	}
}

static boolean_t
eqos_send(eqos_t *ep, mblk_t *mp)
{
	size_t len = msgsize(mp);
	uint_t i;
	uint32_t cksum, des2, des3;
	eqos_desc_t *d;
	caddr_t buf;

	ASSERT(MUTEX_HELD(&ep->e_txlock));
	if (len > EQOS_MAX_FRAME || MBLKL(mp) < ETHERADDRL) {
		ep->e_stats.es_oerrors++;
		freemsg(mp);
		return (B_TRUE);
	}
	if (ep->e_tx_free < EQOS_TX_RECLAIM)
		eqos_tx_reclaim(ep);
	if (ep->e_tx_free == 0) {
		ep->e_stats.es_noxmtbuf++;
		return (B_FALSE);
	}

	i = ep->e_tx_head;
	buf = ep->e_txbufs.ed_va + i * EQOS_BUFSZ;
	if (mp->b_rptr[0] & 1) {
		if (bcmp(mp->b_rptr, eqos_brdcst,
		    ETHERADDRL) == 0)
			ep->e_stats.es_brdcstxmt++;
		else
			ep->e_stats.es_multixmt++;
	}
	mac_hcksum_get(mp, NULL, NULL, NULL, NULL, &cksum);
	mcopymsg(mp, buf);
	(void) ddi_dma_sync(ep->e_txbufs.ed_dmah, i * EQOS_BUFSZ, len,
	    DDI_DMA_SYNC_FORDEV);

	d = &ep->e_txd[i];
	d->d_des0 = (uint32_t)(ep->e_txbufs.ed_pa + i * EQOS_BUFSZ);
	d->d_des1 = 0;
	/*
	 * An interrupt every EQOS_TX_IOC_EVERY frames, and on any frame while
	 * the ring is nearly full: frames are copied, so a descriptor left
	 * unreclaimed holds nothing, and m_tx reclaims as it goes.
	 */
	des2 = len & EQOS_TDES2_B1L_MASK;
	if ((i % EQOS_TX_IOC_EVERY) == EQOS_TX_IOC_EVERY - 1 ||
	    ep->e_tx_free <= EQOS_TX_RECLAIM)
		des2 |= EQOS_TDES2_IOC;
	des3 = EQOS_TDES3_OWN | EQOS_TDES3_FD | EQOS_TDES3_LD |
	    (len & EQOS_TDES3_FL_MASK);
	if (cksum & (HCK_FULLCKSUM | HCK_IPV4_HDRCKSUM))
		des3 |= EQOS_TDES3_CIC_FULL;
	d->d_des2 = des2;
	membar_producer();
	d->d_des3 = des3;
	eqos_desc_sync(&ep->e_txring, i, DDI_DMA_SYNC_FORDEV);

	ep->e_tx_head = (i + 1) % EQOS_NTXDESC;
	ep->e_tx_free--;
	ep->e_stats.es_opackets++;
	ep->e_stats.es_obytes += len;
	return (B_TRUE);
}

static mblk_t *
eqos_m_tx(void *arg, mblk_t *mp)
{
	eqos_t *ep = arg;
	boolean_t sent = B_FALSE;

	mutex_enter(&ep->e_txlock);
	if (!ep->e_running || ep->e_link != LINK_STATE_UP) {
		mutex_exit(&ep->e_txlock);
		while (mp != NULL) {
			mblk_t *next = mp->b_next;

			mp->b_next = NULL;
			freemsg(mp);
			mp = next;
		}
		return (NULL);
	}
	eqos_tx_reclaim(ep);
	while (mp != NULL) {
		mblk_t *next = mp->b_next;

		mp->b_next = NULL;
		if (!eqos_send(ep, mp)) {
			mp->b_next = next;
			ep->e_tx_blocked = B_TRUE;
			break;
		}
		sent = B_TRUE;
		mp = next;
	}
	/* The tail one past the last descriptor given */
	if (sent) {
		eqos_put32(ep, EQOS_DMA_CH0_TX_TAIL,
		    eqos_desc_pa(&ep->e_txring, ep->e_tx_head));
	}
	mutex_exit(&ep->e_txlock);
	return (mp);
}

/*
 * Receive
 */

/*
 * Receive buffers: twice as many as descriptors.  A frame of at least
 * eqos_rx_loan_min bytes goes up in its own buffer (desballoc) when a spare
 * buffer can take its descriptor's place; the buffer comes back through
 * eqos_rx_recycle() once the stack frees it.  Smaller frames, and any frame
 * when no buffer is spare, are copied.  eqos_rx_off is where in a buffer the
 * device writes a frame: 2 puts the IP header after an Ethernet header, with
 * or without a VLAN tag, on a 4-byte boundary, as IP wants it (else it copies).
 */

static void
eqos_rx_recycle(caddr_t arg)
{
	eqos_rxbuf_t *rb = (eqos_rxbuf_t *)arg;
	eqos_t *ep = rb->rb_ep;

	mutex_enter(&ep->e_rxfreelock);
	ep->e_rx_free[ep->e_rx_nfree++] = rb->rb_idx;
	mutex_exit(&ep->e_rxfreelock);
	atomic_dec_uint(&ep->e_rx_nloaned);
}

static mblk_t *
eqos_rx_frame(eqos_t *ep, uint_t i, size_t len)
{
	uint_t b = ep->e_rxd_buf[i];
	caddr_t buf = ep->e_rxbufs.ed_va + b * EQOS_BUFSZ + ep->e_rx_off;
	mblk_t *mp;

	(void) ddi_dma_sync(ep->e_rxbufs.ed_dmah, b * EQOS_BUFSZ,
	    ep->e_rx_off + len, DDI_DMA_SYNC_FORKERNEL);

	if (len >= eqos_rx_loan_min) {
		uint_t nb = EQOS_NRXBUF;

		mutex_enter(&ep->e_rxfreelock);
		if (ep->e_rx_nfree > 0)
			nb = ep->e_rx_free[--ep->e_rx_nfree];
		mutex_exit(&ep->e_rxfreelock);
		if (nb != EQOS_NRXBUF) {
			mp = desballoc((uchar_t *)buf, len, 0,
			    &ep->e_rxbuf[b].rb_frtn);
			if (mp != NULL) {
				atomic_inc_uint(&ep->e_rx_nloaned);
				ep->e_rxd_buf[i] = nb;
				mp->b_wptr = mp->b_rptr + len;
				ep->e_stats.es_rx_loaned++;
				return (mp);
			}
			mutex_enter(&ep->e_rxfreelock);
			ep->e_rx_free[ep->e_rx_nfree++] = nb;
			mutex_exit(&ep->e_rxfreelock);
		}
	}

	/* Copied, so that the IP header lands on a 4-byte boundary */
	if ((mp = allocb(len + 2, 0)) == NULL)
		return (NULL);
	mp->b_rptr += 2;
	bcopy(buf, mp->b_rptr, len);
	mp->b_wptr = mp->b_rptr + len;
	ep->e_stats.es_rx_copied++;
	return (mp);
}

/* What the MAC checked: RDES1 of the write-back descriptor */
static void
eqos_rx_cksum(mblk_t *mp, uint32_t des1)
{
	uint32_t flags = 0, pt = des1 & EQOS_RDES1_PT_MASK;

	if (des1 & EQOS_RDES1_IPCB)
		return;
	if ((des1 & EQOS_RDES1_IPV4) && !(des1 & EQOS_RDES1_IPHE))
		flags |= HCK_IPV4_HDRCKSUM_OK;
	if ((pt == EQOS_RDES1_PT_UDP || pt == EQOS_RDES1_PT_TCP) &&
	    !(des1 & (EQOS_RDES1_IPCE | EQOS_RDES1_IPHE)))
		flags |= HCK_FULLCKSUM_OK;
	if (flags != 0)
		mac_hcksum_set(mp, 0, 0, 0, 0, flags);
}

static mblk_t *
eqos_rx(eqos_t *ep)
{
	mblk_t *head = NULL, **tailp = &head;
	uint_t n = 0, last = EQOS_NRXDESC;

	mutex_enter(&ep->e_rxlock);
	while (ep->e_running && n < EQOS_NRXDESC) {
		uint_t i = ep->e_rx_head;
		eqos_desc_t *d = &ep->e_rxd[i];
		uint32_t des3;
		size_t len;
		mblk_t *mp;

		eqos_desc_sync(&ep->e_rxring, i, DDI_DMA_SYNC_FORKERNEL);
		des3 = d->d_des3;
		if (des3 & EQOS_RDES3_OWN)
			break;

		len = des3 & EQOS_RDES3_PL_MASK;
		if ((des3 & (EQOS_RDES3_FD | EQOS_RDES3_LD | EQOS_RDES3_ES)) !=
		    (EQOS_RDES3_FD | EQOS_RDES3_LD) || len < ETHERFCSL) {
			ep->e_stats.es_ierrors++;
		} else if ((len -= ETHERFCSL) > EQOS_MAX_FRAME) {
			ep->e_stats.es_toolong++;
		} else if ((mp = eqos_rx_frame(ep, i, len)) == NULL) {
			ep->e_stats.es_norcvbuf++;
		} else {
			if (mp->b_rptr[0] & 1) {
				if (bcmp(mp->b_rptr,
				    eqos_brdcst,
				    ETHERADDRL) == 0)
					ep->e_stats.es_brdcstrcv++;
				else
					ep->e_stats.es_multircv++;
			}
			if (des3 & EQOS_RDES3_RS1V)
				eqos_rx_cksum(mp, d->d_des1);
			ep->e_stats.es_ipackets++;
			ep->e_stats.es_rbytes += len;
			*tailp = mp;
			tailp = &mp->b_next;
		}
		eqos_rx_arm(ep, i);
		last = i;
		ep->e_rx_head = (i + 1) % EQOS_NRXDESC;
		n++;
	}
	if (last != EQOS_NRXDESC) {
		eqos_put32(ep, EQOS_DMA_CH0_RX_TAIL,
		    eqos_desc_pa(&ep->e_rxring, last + 1));
	}
	mutex_exit(&ep->e_rxlock);
	return (head);
}

static uint_t
eqos_intr(caddr_t arg1, caddr_t arg2 __unused)
{
	eqos_t *ep = (eqos_t *)arg1;
	uint32_t status;
	mblk_t *mp = NULL;
	boolean_t update = B_FALSE;

	mutex_enter(&ep->e_genlock);
	status = eqos_get32(ep, EQOS_DMA_CH0_STATUS) & EQOS_DMA_CH0_INTRS;
	if (status == 0) {
		mutex_exit(&ep->e_genlock);
		return (DDI_INTR_UNCLAIMED);
	}
	eqos_put32(ep, EQOS_DMA_CH0_STATUS, status);
	if (status & EQOS_DMA_CH0_RBU)
		ep->e_stats.es_rbu++;
	if (status & EQOS_DMA_CH0_FBE) {
		ep->e_stats.es_fbe++;
		dev_err(ep->e_dip, CE_WARN, "fatal bus error: DMA stopped");
	}
	mutex_exit(&ep->e_genlock);

	if (status & (EQOS_DMA_CH0_RI | EQOS_DMA_CH0_RBU))
		mp = eqos_rx(ep);

	if (status & EQOS_DMA_CH0_TI) {
		mutex_enter(&ep->e_txlock);
		eqos_tx_reclaim(ep);
		if (ep->e_tx_blocked && ep->e_tx_free >= EQOS_TX_RECLAIM) {
			ep->e_tx_blocked = B_FALSE;
			update = B_TRUE;
		}
		mutex_exit(&ep->e_txlock);
	}

	if (mp != NULL)
		mac_rx(ep->e_mh, NULL, mp);
	if (update)
		mac_tx_update(ep->e_mh);
	return (DDI_INTR_CLAIMED);
}

/*
 * MAC entry points
 */

static int
eqos_m_start(void *arg)
{
	eqos_t *ep = arg;
	int err;

	mutex_enter(&ep->e_genlock);
	if ((err = eqos_hw_start(ep)) == 0) {
		mutex_enter(&ep->e_rxlock);
		mutex_enter(&ep->e_txlock);
		ep->e_running = B_TRUE;
		mutex_exit(&ep->e_txlock);
		mutex_exit(&ep->e_rxlock);
	}
	mutex_exit(&ep->e_genlock);
	if (err == 0)
		mii_start(ep->e_mii);
	return (err);
}

static void
eqos_m_stop(void *arg)
{
	eqos_t *ep = arg;

	mii_stop(ep->e_mii);
	mutex_enter(&ep->e_genlock);
	mutex_enter(&ep->e_rxlock);
	mutex_enter(&ep->e_txlock);
	ep->e_running = B_FALSE;
	mutex_exit(&ep->e_txlock);
	mutex_exit(&ep->e_rxlock);
	eqos_hw_stop(ep);
	mutex_exit(&ep->e_genlock);
}

static int
eqos_m_setpromisc(void *arg, boolean_t on)
{
	eqos_t *ep = arg;

	mutex_enter(&ep->e_genlock);
	ep->e_promisc = on;
	if (ep->e_running)
		eqos_set_filter(ep);
	mutex_exit(&ep->e_genlock);
	return (0);
}

static int
eqos_m_multicst(void *arg, boolean_t add, const uint8_t *addr __unused)
{
	eqos_t *ep = arg;

	mutex_enter(&ep->e_genlock);
	if (add)
		ep->e_nmcast++;
	else if (ep->e_nmcast > 0)
		ep->e_nmcast--;
	if (ep->e_running)
		eqos_set_filter(ep);
	mutex_exit(&ep->e_genlock);
	return (0);
}

static int
eqos_m_unicst(void *arg, const uint8_t *addr)
{
	eqos_t *ep = arg;

	mutex_enter(&ep->e_genlock);
	bcopy(addr, ep->e_mac, ETHERADDRL);
	if (ep->e_running)
		eqos_set_filter(ep);
	mutex_exit(&ep->e_genlock);
	return (0);
}

static int
eqos_m_getstat(void *arg, uint_t stat, uint64_t *val)
{
	eqos_t *ep = arg;
	eqos_stats_t *s = &ep->e_stats;

	if (mii_m_getstat(ep->e_mii, stat, val) == 0)
		return (0);

	switch (stat) {
	case MAC_STAT_IPACKETS:
		*val = s->es_ipackets;
		break;
	case MAC_STAT_RBYTES:
		*val = s->es_rbytes;
		break;
	case MAC_STAT_MULTIRCV:
		*val = s->es_multircv;
		break;
	case MAC_STAT_BRDCSTRCV:
		*val = s->es_brdcstrcv;
		break;
	case MAC_STAT_IERRORS:
		*val = s->es_ierrors;
		break;
	case MAC_STAT_NORCVBUF:
		*val = s->es_norcvbuf;
		break;
	case ETHER_STAT_TOOLONG_ERRORS:
		*val = s->es_toolong;
		break;
	case MAC_STAT_OPACKETS:
		*val = s->es_opackets;
		break;
	case MAC_STAT_OBYTES:
		*val = s->es_obytes;
		break;
	case MAC_STAT_MULTIXMT:
		*val = s->es_multixmt;
		break;
	case MAC_STAT_BRDCSTXMT:
		*val = s->es_brdcstxmt;
		break;
	case MAC_STAT_OERRORS:
		*val = s->es_oerrors;
		break;
	case MAC_STAT_NOXMTBUF:
		*val = s->es_noxmtbuf;
		break;
	default:
		return (ENOTSUP);
	}
	return (0);
}

static void
eqos_m_ioctl(void *arg, queue_t *wq, mblk_t *mp)
{
	eqos_t *ep = arg;

	if (!mii_m_loop_ioctl(ep->e_mii, wq, mp))
		miocnak(wq, mp, 0, EINVAL);
}

/* uint_t eqos_hcksum: offload checksums (0: none) */
uint_t eqos_hcksum = 1;

static boolean_t
eqos_m_getcapab(void *arg __unused, mac_capab_t cap, void *data)
{
	switch (cap) {
	case MAC_CAPAB_HCKSUM:
		if (eqos_hcksum == 0)
			return (B_FALSE);
		*(uint32_t *)data = HCKSUM_INET_FULL_V4 | HCKSUM_INET_FULL_V6 |
		    HCKSUM_IPHDRCKSUM;
		return (B_TRUE);
	default:
		return (B_FALSE);
	}
}

static int
eqos_m_setprop(void *arg, const char *name, mac_prop_id_t num, uint_t sz,
    const void *val)
{
	eqos_t *ep = arg;

	return (mii_m_setprop(ep->e_mii, name, num, sz, val));
}

static int
eqos_m_getprop(void *arg, const char *name, mac_prop_id_t num, uint_t sz,
    void *val)
{
	eqos_t *ep = arg;

	return (mii_m_getprop(ep->e_mii, name, num, sz, val));
}

static void
eqos_m_propinfo(void *arg, const char *name, mac_prop_id_t num,
    mac_prop_info_handle_t prh)
{
	eqos_t *ep = arg;

	mii_m_propinfo(ep->e_mii, name, num, prh);
}

static mac_callbacks_t eqos_m_callbacks = {
	.mc_callbacks = MC_IOCTL | MC_GETCAPAB | MC_SETPROP | MC_GETPROP |
	    MC_PROPINFO,
	.mc_getstat = eqos_m_getstat,
	.mc_start = eqos_m_start,
	.mc_stop = eqos_m_stop,
	.mc_setpromisc = eqos_m_setpromisc,
	.mc_multicst = eqos_m_multicst,
	.mc_unicst = eqos_m_unicst,
	.mc_tx = eqos_m_tx,
	.mc_ioctl = eqos_m_ioctl,
	.mc_getcapab = eqos_m_getcapab,
	.mc_setprop = eqos_m_setprop,
	.mc_getprop = eqos_m_getprop,
	.mc_propinfo = eqos_m_propinfo,
};

/*
 * Attach and detach
 */

static void
eqos_read_mac(eqos_t *ep, uint8_t *mac)
{
	uint32_t hi = eqos_get32(ep, EQOS_MAC_ADDR_HIGH(0));
	uint32_t lo = eqos_get32(ep, EQOS_MAC_ADDR_LOW(0));

	mac[0] = lo & 0xff;
	mac[1] = (lo >> 8) & 0xff;
	mac[2] = (lo >> 16) & 0xff;
	mac[3] = (lo >> 24) & 0xff;
	mac[4] = hi & 0xff;
	mac[5] = (hi >> 8) & 0xff;
}

/* Neither all ones (the reset value), nor zero, nor multicast */
static boolean_t
eqos_mac_usable(const uint8_t *mac)
{
	boolean_t ones = B_TRUE, zero = B_TRUE;

	for (uint_t i = 0; i < ETHERADDRL; i++) {
		if (mac[i] != 0xff)
			ones = B_FALSE;
		if (mac[i] != 0)
			zero = B_FALSE;
	}
	return (!ones && !zero && (mac[0] & 1) == 0);
}

/* The first PHY on the bus, at a non-zero address first (0 may be broadcast) */
static int
eqos_find_phy(eqos_t *ep)
{
	for (uint_t n = 1; n <= 32; n++) {
		uint8_t phy = n % 32;
		uint16_t id1, id2;

		if (eqos_mdio_read(ep, phy, MII_PHYIDH, &id1) != 0)
			return (ETIMEDOUT);
		if (id1 == 0xffff || id1 == 0)
			continue;
		if (eqos_mdio_read(ep, phy, MII_PHYIDL, &id2) != 0)
			return (ETIMEDOUT);
		ep->e_phyaddr = phy;
		dev_err(ep->e_dip, CE_CONT, "?PHY at MDIO address %u: "
		    "ID 0x%04x 0x%04x\n", phy, id1, id2);
		return (0);
	}
	return (ENODEV);
}

static void
eqos_teardown(eqos_t *ep)
{
	int inst = ddi_get_instance(ep->e_dip);

	if (ep->e_mii != NULL)
		mii_free(ep->e_mii);
	if (ep->e_intr_added) {
		(void) ddi_intr_disable(ep->e_intrh);
		(void) ddi_intr_remove_handler(ep->e_intrh);
	}
	if (ep->e_intrh != NULL) {
		(void) ddi_intr_free(ep->e_intrh);
		mutex_destroy(&ep->e_genlock);
		mutex_destroy(&ep->e_txlock);
		mutex_destroy(&ep->e_rxlock);
		mutex_destroy(&ep->e_rxfreelock);
	}
	eqos_free_rings(ep);
	mutex_destroy(&ep->e_mdiolock);
	if (ep->e_regh != NULL)
		ddi_regs_map_free(&ep->e_regh);
	ddi_soft_state_free(eqos_state, inst);
}

static int
eqos_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	eqos_t *ep;
	int inst = ddi_get_instance(dip);
	int nintr, actual;
	uint32_t ver;
	uint8_t *m;
	mac_register_t *mr;

	if (cmd != DDI_ATTACH)
		return (DDI_FAILURE);

	if (ddi_soft_state_zalloc(eqos_state, inst) != DDI_SUCCESS)
		return (DDI_FAILURE);
	ep = ddi_get_soft_state(eqos_state, inst);
	ep->e_dip = dip;
	ep->e_link = LINK_STATE_UNKNOWN;
	mutex_init(&ep->e_mdiolock, NULL, MUTEX_DRIVER, NULL);

	if (ddi_regs_map_setup(dip, 0, &ep->e_regs, 0, 0, &eqos_regs_attr,
	    &ep->e_regh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot map registers");
		ep->e_regh = NULL;
		goto fail;
	}

	ver = eqos_get32(ep, EQOS_MAC_VERSION);
	for (uint_t i = 0; i < 3; i++)
		ep->e_hwf[i] = eqos_get32(ep, EQOS_MAC_HW_FEATURE(i));
	dev_err(dip, CE_CONT, "?version 0x%04x, features 0x%08x 0x%08x "
	    "0x%08x\n", ver & 0xffff, ep->e_hwf[0], ep->e_hwf[1], ep->e_hwf[2]);

	/* The address the firmware left: a reset clears it */
	eqos_read_mac(ep, ep->e_fw_mac);
	if (eqos_mac_usable(ep->e_fw_mac)) {
		bcopy(ep->e_fw_mac, ep->e_mac, ETHERADDRL);
	} else {
		(void) random_get_pseudo_bytes(ep->e_mac, ETHERADDRL);
		ep->e_mac[0] = (ep->e_mac[0] & ~1) | 2;	/* local, unicast */
		dev_err(dip, CE_NOTE, "no MAC address from the firmware; "
		    "using a random one");
	}

	if (eqos_reset(ep) != 0) {
		dev_err(dip, CE_WARN, "DMA soft reset did not complete: "
		    "a clock is not running");
		goto fail;
	}
	if (eqos_find_phy(ep) != 0) {
		dev_err(dip, CE_WARN, "no PHY on the MDIO bus");
		goto fail;
	}

	if (eqos_alloc_rings(ep) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot allocate DMA memory");
		goto fail;
	}
	for (uint_t b = 0; b < EQOS_NRXBUF; b++) {
		ep->e_rxbuf[b].rb_ep = ep;
		ep->e_rxbuf[b].rb_idx = b;
		ep->e_rxbuf[b].rb_frtn.free_func = eqos_rx_recycle;
		ep->e_rxbuf[b].rb_frtn.free_arg = (caddr_t)&ep->e_rxbuf[b];
		if (b < EQOS_NRXDESC)
			ep->e_rxd_buf[b] = b;
		else
			ep->e_rx_free[ep->e_rx_nfree++] = b;
	}

	/* The first interrupt is the MAC's (macirq) */
	if (ddi_intr_get_nintrs(dip, DDI_INTR_TYPE_FIXED, &nintr) !=
	    DDI_SUCCESS || nintr < 1 ||
	    ddi_intr_alloc(dip, &ep->e_intrh, DDI_INTR_TYPE_FIXED, 0, 1,
	    &actual, DDI_INTR_ALLOC_STRICT) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot allocate the interrupt");
		ep->e_intrh = NULL;
		goto fail;
	}
	if (ddi_intr_get_pri(ep->e_intrh, &ep->e_intr_pri) != DDI_SUCCESS) {
		(void) ddi_intr_free(ep->e_intrh);
		ep->e_intrh = NULL;
		goto fail;
	}
	mutex_init(&ep->e_genlock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(ep->e_intr_pri));
	mutex_init(&ep->e_txlock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(ep->e_intr_pri));
	mutex_init(&ep->e_rxlock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(ep->e_intr_pri));
	mutex_init(&ep->e_rxfreelock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(ep->e_intr_pri));
	if (ddi_intr_add_handler(ep->e_intrh, eqos_intr, ep, NULL) !=
	    DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot add the interrupt handler");
		goto fail;
	}
	ep->e_intr_added = B_TRUE;

	ep->e_speed_dsm = (eqos_dsm(ep, 0, 0) & 0x3) == 0x3;
	if ((ep->e_mii = mii_alloc(ep, dip, &eqos_mii_ops)) == NULL) {
		dev_err(dip, CE_WARN, "mii_alloc failed");
		goto fail;
	}
	mii_set_pauseable(ep->e_mii, B_FALSE, B_FALSE);

	if ((mr = mac_alloc(MAC_VERSION)) == NULL)
		goto fail;
	mr->m_type_ident = MAC_PLUGIN_IDENT_ETHER;
	mr->m_driver = ep;
	mr->m_dip = dip;
	mr->m_src_addr = ep->e_mac;
	mr->m_callbacks = &eqos_m_callbacks;
	mr->m_min_sdu = 0;
	mr->m_max_sdu = ETHERMTU;
	mr->m_margin = VLAN_TAGSZ;
	if (mac_register(mr, &ep->e_mh) != 0) {
		mac_free(mr);
		dev_err(dip, CE_WARN, "mac_register failed");
		goto fail;
	}
	mac_free(mr);

	if (ddi_intr_enable(ep->e_intrh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot enable the interrupt");
		(void) mac_unregister(ep->e_mh);
		goto fail;
	}

	m = ep->e_mac;
	dev_err(dip, CE_CONT, "?MAC address %02x:%02x:%02x:%02x:%02x:%02x%s\n",
	    m[0], m[1], m[2], m[3], m[4], m[5],
	    eqos_mac_usable(ep->e_fw_mac) ? " (from the firmware)" : "");
	ddi_report_dev(dip);
	return (DDI_SUCCESS);

fail:
	eqos_teardown(ep);
	return (DDI_FAILURE);
}

static int
eqos_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
	int inst = ddi_get_instance(dip);
	eqos_t *ep = ddi_get_soft_state(eqos_state, inst);

	if (cmd != DDI_DETACH || ep == NULL)
		return (DDI_FAILURE);
	/* Not while the stack holds a buffer of ours */
	if (ep->e_rx_nloaned != 0)
		return (DDI_FAILURE);
	if (mac_unregister(ep->e_mh) != 0)
		return (DDI_FAILURE);
	eqos_teardown(ep);
	return (DDI_SUCCESS);
}

/* For fast reboot: stop the DMA */
static int
eqos_quiesce(dev_info_t *dip)
{
	eqos_t *ep = ddi_get_soft_state(eqos_state, ddi_get_instance(dip));

	if (ep == NULL)
		return (DDI_FAILURE);
	eqos_put32(ep, EQOS_DMA_CH0_INTR_ENABLE, 0);
	(void) eqos_reset(ep);
	return (DDI_SUCCESS);
}

/*
 * The MAC framework fills in cb_str (mac_init_ops), so a GLDv3 driver must
 * have a cb_ops of its own even with no character device entry points.
 */
static struct cb_ops eqos_cb_ops = {
	.cb_open = nulldev,
	.cb_close = nulldev,
	.cb_strategy = nodev,
	.cb_print = nodev,
	.cb_dump = nodev,
	.cb_read = nodev,
	.cb_write = nodev,
	.cb_ioctl = nodev,
	.cb_devmap = nodev,
	.cb_mmap = nodev,
	.cb_segmap = nodev,
	.cb_chpoll = nochpoll,
	.cb_prop_op = ddi_prop_op,
	.cb_str = NULL,
	.cb_flag = D_MP,
	.cb_rev = CB_REV,
	.cb_aread = nodev,
	.cb_awrite = nodev,
};

static struct dev_ops eqos_dev_ops = {
	.devo_rev = DEVO_REV,
	.devo_refcnt = 0,
	.devo_getinfo = NULL,
	.devo_identify = nulldev,
	.devo_probe = nulldev,
	.devo_attach = eqos_attach,
	.devo_detach = eqos_detach,
	.devo_reset = nodev,
	.devo_cb_ops = &eqos_cb_ops,
	.devo_bus_ops = NULL,
	.devo_power = NULL,
	.devo_quiesce = eqos_quiesce,
};

static struct modldrv eqos_modldrv = {
	.drv_modops = &mod_driverops,
	.drv_linkinfo = "DWC Ethernet QoS",
	.drv_dev_ops = &eqos_dev_ops,
};

static struct modlinkage eqos_modlinkage = {
	.ml_rev = MODREV_1,
	.ml_linkage = { &eqos_modldrv, NULL },
};

int
_init(void)
{
	int err;

	if ((err = ddi_soft_state_init(&eqos_state, sizeof (eqos_t), 1)) != 0)
		return (err);
	mac_init_ops(&eqos_dev_ops, "eqos");
	if ((err = mod_install(&eqos_modlinkage)) != 0) {
		mac_fini_ops(&eqos_dev_ops);
		ddi_soft_state_fini(&eqos_state);
	}
	return (err);
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&eqos_modlinkage, modinfop));
}

int
_fini(void)
{
	int err;

	if ((err = mod_remove(&eqos_modlinkage)) == 0) {
		mac_fini_ops(&eqos_dev_ops);
		ddi_soft_state_fini(&eqos_state);
	}
	return (err);
}
