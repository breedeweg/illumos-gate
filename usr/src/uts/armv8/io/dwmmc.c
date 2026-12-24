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
 * Synopsys DesignWare Mobile Storage Host Controller (DW MSHC, "dw_mmc"), an
 * sda(4D) host: the SD card slot of the Rockchip RK356x (sdmmc0), described
 * by the EDK2 port's DSDT as a PRP0001 device with the compatible
 * "rockchip,rk3288-dw-mshc" (acpidev makes the node).
 *
 * One slot.  Commands are issued and their completion polled in the raw
 * interrupt status (RINTSTS), as sdhost does; the data phase runs on the
 * internal DMA controller (IDMAC, 32-bit descriptors, chained, 4 KB each)
 * over a bounce buffer, and completes in the interrupt handler (DATA_OVER or
 * a data error), which calls sda_host_transfer().  Card detect comes from
 * CDETECT and its interrupt.
 *
 * Clock: the controller's clock generator halves the CRU's clk_sdmmc0
 * (RK3288_CLKGEN_DIV in Linux), and the card clock is that, or that divided by
 * 2 * CLKDIV.  This driver doesn't program the CRU: it keeps what the firmware
 * set (EDK2's MshcDxe: 100 MHz, so 50 MHz here, dwmmc_bus_hz) and divides.
 * High speed (50 MHz, the divider bypassed) is offered when the firmware's
 * _DSD says "cap-sd-highspeed" (and dwmmc_hispeed is set): the drive and
 * sample phases (CRU) stay as the firmware set them, as for an ACPI OS they
 * must.  The card clock never goes above the _DSD's "max-frequency".  4 bits.
 *
 * Read only by default (dwmmc_readonly): the card reports write protected, and
 * only the commands an SD card's initialization and reads need are let
 * through; anything else is refused and logged.
 */

#include <sys/types.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/modctl.h>
#include <sys/cmn_err.h>
#include <sys/sysmacros.h>
#include <sys/sdcard/sda.h>

/* Registers */
#define	DW_CTRL		0x000
#define	  CTRL_RESET		(1U << 0)
#define	  CTRL_FIFO_RESET	(1U << 1)
#define	  CTRL_DMA_RESET	(1U << 2)
#define	  CTRL_INT_ENABLE	(1U << 4)
#define	  CTRL_USE_IDMAC	(1U << 25)
#define	  CTRL_ALL_RESET	(CTRL_RESET | CTRL_FIFO_RESET | CTRL_DMA_RESET)
#define	DW_PWREN	0x004
#define	DW_CLKDIV	0x008
#define	DW_CLKSRC	0x00c
#define	DW_CLKENA	0x010
#define	  CLKENA_ENABLE		(1U << 0)
#define	DW_TMOUT	0x014
#define	DW_CTYPE	0x018
#define	  CTYPE_4BIT		(1U << 0)
#define	DW_BLKSIZ	0x01c
#define	DW_BYTCNT	0x020
#define	DW_INTMASK	0x024
#define	DW_CMDARG	0x028
#define	DW_CMD		0x02c
#define	  CMD_INDX(n)		((n) & 0x3f)
#define	  CMD_RESP_EXP		(1U << 6)
#define	  CMD_RESP_LONG		(1U << 7)
#define	  CMD_RESP_CRC		(1U << 8)
#define	  CMD_DAT_EXP		(1U << 9)
#define	  CMD_DAT_WR		(1U << 10)
#define	  CMD_SEND_STOP		(1U << 12)
#define	  CMD_PRV_DAT_WAIT	(1U << 13)
#define	  CMD_STOP		(1U << 14)
#define	  CMD_INIT		(1U << 15)
#define	  CMD_UPD_CLK		(1U << 21)
#define	  CMD_USE_HOLD_REG	(1U << 29)
#define	  CMD_START		(1U << 31)
#define	DW_RESP0	0x030
#define	DW_RESP1	0x034
#define	DW_RESP2	0x038
#define	DW_RESP3	0x03c
#define	DW_MINTSTS	0x040
#define	DW_RINTSTS	0x044
#define	  INT_CD		(1U << 0)
#define	  INT_RESP_ERR		(1U << 1)
#define	  INT_CMD_DONE		(1U << 2)
#define	  INT_DATA_OVER		(1U << 3)
#define	  INT_TXDR		(1U << 4)
#define	  INT_RXDR		(1U << 5)
#define	  INT_RCRC		(1U << 6)
#define	  INT_DCRC		(1U << 7)
#define	  INT_RTO		(1U << 8)
#define	  INT_DRTO		(1U << 9)
#define	  INT_HTO		(1U << 10)
#define	  INT_FRUN		(1U << 11)
#define	  INT_HLE		(1U << 12)
#define	  INT_SBE		(1U << 13)
#define	  INT_ACD		(1U << 14)
#define	  INT_EBE		(1U << 15)
#define	  INT_CMD_ERRS		(INT_RTO | INT_RCRC | INT_RESP_ERR | INT_HLE)
#define	  INT_DATA_ERRS		(INT_DRTO | INT_DCRC | INT_HTO | INT_SBE | \
				    INT_EBE | INT_HLE | INT_FRUN)
#define	DW_STATUS	0x048
#define	  STATUS_BUSY		(1U << 9)
#define	DW_FIFOTH	0x04c
#define	  FIFOTH(m, r, t)	(((m) & 0x7) << 28 | ((r) & 0xfff) << 16 | \
				    ((t) & 0xfff))
#define	DW_CDETECT	0x050
#define	DW_WRTPRT	0x054
#define	DW_TCBCNT	0x05c
#define	DW_VERID	0x06c
#define	DW_HCON		0x070
#define	  HCON_TRANS_MODE(x)	(((x) >> 16) & 0x3)
#define	  HCON_ADDR_64(x)	(((x) >> 27) & 0x1)
#define	DW_BMOD		0x080
#define	  BMOD_SWRESET		(1U << 0)
#define	  BMOD_FB		(1U << 1)
#define	  BMOD_ENABLE		(1U << 7)
#define	DW_PLDMND	0x084
#define	DW_DBADDR	0x088
#define	DW_IDSTS	0x08c
#define	  IDSTS_TI		(1U << 0)
#define	  IDSTS_RI		(1U << 1)
#define	  IDSTS_FBE		(1U << 2)
#define	  IDSTS_DU		(1U << 4)
#define	  IDSTS_CES		(1U << 5)
#define	  IDSTS_NI		(1U << 8)
#define	  IDSTS_AI		(1U << 9)
#define	  IDSTS_ALL		0x3ff
#define	DW_IDINTEN	0x090

/* IDMAC descriptor (32-bit addressing) */
typedef struct dwmmc_desc {
	uint32_t	d_des0;
	uint32_t	d_des1;		/* buffer 1 size */
	uint32_t	d_des2;		/* buffer 1 address */
	uint32_t	d_des3;		/* next descriptor (chained) */
} dwmmc_desc_t;
#define	DES0_DIC	(1U << 1)
#define	DES0_LD		(1U << 2)
#define	DES0_FD		(1U << 3)
#define	DES0_CH		(1U << 4)
#define	DES0_ER		(1U << 5)
#define	DES0_OWN	(1U << 31)

#define	DWMMC_DESC_LEN		4096
#define	DWMMC_BOUNCESZ		(512 * 1024)
#define	DWMMC_NDESC		(DWMMC_BOUNCESZ / DWMMC_DESC_LEN)

/*
 * Tunables.
 */
int		dwmmc_readonly = 1;
int		dwmmc_debug = 0;
uint32_t	dwmmc_bus_hz = 50000000;	/* the CRU's clk_sdmmc0 / 2 */
int		dwmmc_hispeed = 1;		/* high speed, if _DSD has it */

typedef struct dwmmc {
	dev_info_t		*dw_dip;
	ddi_acc_handle_t	dw_regh;
	caddr_t			dw_regs;
	ddi_intr_handle_t	dw_ih;
	uint_t			dw_ipri;
	kmutex_t		dw_lock;
	sda_host_t		*dw_host;

	uint32_t		dw_verid;
	uint32_t		dw_fifo_depth;
	uint32_t		dw_clock;	/* card clock, Hz */
	uint32_t		dw_ctype;
	boolean_t		dw_need_init;	/* CMD_INIT on the next one */
	boolean_t		dw_readonly;
	boolean_t		dw_hispeed;	/* high speed offered */
	uint32_t		dw_max_hz;	/* "max-frequency" */

	timeout_id_t		dw_busy_tid;	/* R1b done, to report */

	/* the transfer in flight */
	sda_cmd_t		*dw_cmd;
	boolean_t		dw_xfer_read;
	size_t			dw_xfer_len;
	sda_err_t		dw_xfer_err;

	ddi_dma_handle_t	dw_bufdmah;
	ddi_acc_handle_t	dw_bufacch;
	caddr_t			dw_buf;
	uint32_t		dw_bufpa;

	ddi_dma_handle_t	dw_descdmah;
	ddi_acc_handle_t	dw_descacch;
	dwmmc_desc_t		*dw_desc;
	uint32_t		dw_descpa;

	/* counters, for kstat-less debugging with mdb */
	uint64_t		dw_ncmd;
	uint64_t		dw_nxfer;
	uint64_t		dw_nbytes;
	uint64_t		dw_nerr;
	uint64_t		dw_nrefused;
} dwmmc_t;

static ddi_device_acc_attr_t dwmmc_regattr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V0,
	.devacc_attr_endian_flags = DDI_STRUCTURE_LE_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
	.devacc_attr_access = DDI_DEFAULT_ACC
};

static ddi_device_acc_attr_t dwmmc_bufattr = {
	.devacc_attr_version = DDI_DEVICE_ATTR_V0,
	.devacc_attr_endian_flags = DDI_NEVERSWAP_ACC,
	.devacc_attr_dataorder = DDI_STRICTORDER_ACC,
	.devacc_attr_access = DDI_DEFAULT_ACC
};

/* 32-bit IDMAC: everything below 4 GB, one cookie */
static ddi_dma_attr_t dwmmc_dmaattr = {
	.dma_attr_version = DMA_ATTR_V0,
	.dma_attr_addr_lo = 0,
	.dma_attr_addr_hi = 0xffffffffU,
	.dma_attr_count_max = 0xffffffffU,
	.dma_attr_align = 4096,
	.dma_attr_burstsizes = 0xfc,
	.dma_attr_minxfer = 4,
	.dma_attr_maxxfer = DWMMC_BOUNCESZ,
	.dma_attr_seg = 0xffffffffU,
	.dma_attr_sgllen = 1,
	.dma_attr_granular = 1,
	.dma_attr_flags = 0
};

#define	GET32(dw, r)	ddi_get32((dw)->dw_regh, \
	(uint32_t *)(void *)((dw)->dw_regs + (r)))
#define	PUT32(dw, r, v)	ddi_put32((dw)->dw_regh, \
	(uint32_t *)(void *)((dw)->dw_regs + (r)), (v))

static boolean_t
dwmmc_wait_clear(dwmmc_t *dw, uint_t reg, uint32_t bits, uint_t usec)
{
	for (uint_t i = 0; i < usec; i += 10) {
		if ((GET32(dw, reg) & bits) == 0) {
			return (B_TRUE);
		}
		drv_usecwait(10);
	}
	return ((GET32(dw, reg) & bits) == 0);
}

static boolean_t
dwmmc_ctrl_reset(dwmmc_t *dw, uint32_t bits)
{
	PUT32(dw, DW_CTRL, GET32(dw, DW_CTRL) | bits);
	if (!dwmmc_wait_clear(dw, DW_CTRL, bits, 500000)) {
		dev_err(dw->dw_dip, CE_WARN, "reset 0x%x didn't complete",
		    bits);
		return (B_FALSE);
	}
	return (B_TRUE);
}

/*
 * A command the CIU takes without the card: clock updates.
 */
static boolean_t
dwmmc_ciu_cmd(dwmmc_t *dw, uint32_t cmd)
{
	PUT32(dw, DW_CMDARG, 0);
	PUT32(dw, DW_CMD, CMD_START | cmd);
	if (!dwmmc_wait_clear(dw, DW_CMD, CMD_START, 500000)) {
		dev_err(dw->dw_dip, CE_WARN, "the CIU didn't take command "
		    "0x%x", cmd);
		return (B_FALSE);
	}
	return (B_TRUE);
}

static sda_err_t
dwmmc_set_clock(dwmmc_t *dw, uint32_t hz)
{
	uint32_t div, actual;
	uint32_t bits = CMD_UPD_CLK | CMD_PRV_DAT_WAIT;

	PUT32(dw, DW_CLKENA, 0);
	PUT32(dw, DW_CLKSRC, 0);
	if (!dwmmc_ciu_cmd(dw, bits)) {
		return (SDA_ETIME);
	}
	if (hz == 0) {
		dw->dw_clock = 0;
		return (SDA_EOK);
	}
	hz = MIN(hz, dw->dw_max_hz);
	if (hz >= dwmmc_bus_hz) {
		div = 0;
		actual = dwmmc_bus_hz;
	} else {
		/* card clock = bus / (2 * div), never above the request */
		div = (dwmmc_bus_hz + 2 * hz - 1) / (2 * hz);
		div = MIN(div, 0xff);
		actual = dwmmc_bus_hz / (2 * div);
	}
	PUT32(dw, DW_CLKDIV, div);
	if (!dwmmc_ciu_cmd(dw, bits)) {
		return (SDA_ETIME);
	}
	/* no low power clock gating: simpler, and SDIO would want it off */
	PUT32(dw, DW_CLKENA, CLKENA_ENABLE);
	if (!dwmmc_ciu_cmd(dw, bits)) {
		return (SDA_ETIME);
	}
	dw->dw_clock = actual;
	return (SDA_EOK);
}

static void
dwmmc_idmac_init(dwmmc_t *dw)
{
	for (uint_t i = 0; i < DWMMC_NDESC; i++) {
		dwmmc_desc_t *d = &dw->dw_desc[i];

		d->d_des0 = 0;
		d->d_des1 = 0;
		d->d_des2 = 0;
		d->d_des3 = dw->dw_descpa +
		    (uint32_t)(((i + 1) % DWMMC_NDESC) * sizeof (*d));
	}
	dw->dw_desc[DWMMC_NDESC - 1].d_des0 = DES0_ER;
	(void) ddi_dma_sync(dw->dw_descdmah, 0, 0, DDI_DMA_SYNC_FORDEV);

	PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) | BMOD_SWRESET);
	PUT32(dw, DW_IDSTS, IDSTS_ALL);
	/* completion is DATA_OVER; the IDMAC interrupts only for errors */
	PUT32(dw, DW_IDINTEN, IDSTS_AI | IDSTS_FBE | IDSTS_DU | IDSTS_CES);
	PUT32(dw, DW_DBADDR, dw->dw_descpa);
}

static boolean_t
dwmmc_init(dwmmc_t *dw)
{
	if (!dwmmc_ctrl_reset(dw, CTRL_ALL_RESET)) {
		return (B_FALSE);
	}
	PUT32(dw, DW_RINTSTS, 0xffffffffU);
	PUT32(dw, DW_INTMASK, 0);
	PUT32(dw, DW_TMOUT, 0xffffffffU);
	PUT32(dw, DW_FIFOTH, FIFOTH(2, dw->dw_fifo_depth / 2 - 1,
	    dw->dw_fifo_depth / 2));
	PUT32(dw, DW_CTYPE, 0);
	dw->dw_ctype = 0;
	dwmmc_idmac_init(dw);

	/*
	 * Interrupts for the data phase and card detect only; command
	 * completion is polled in RINTSTS, which shows it masked or not.
	 */
	PUT32(dw, DW_INTMASK, INT_DATA_OVER | INT_DATA_ERRS | INT_CD);
	PUT32(dw, DW_CTRL, GET32(dw, DW_CTRL) | CTRL_INT_ENABLE |
	    CTRL_USE_IDMAC);
	PUT32(dw, DW_PWREN, 1);
	dw->dw_need_init = B_TRUE;
	return (dwmmc_set_clock(dw, 400000) == SDA_EOK);
}

/*
 * The commands an SD card's initialization and reads need.  Writes (24, 25),
 * erases (32, 33, 38), CSD programming (27), write protection (28, 29), lock
 * (CMD42, which writes a data block) and everything else are refused while
 * read only.  CMD6 is SWITCH_FUNC (and ACMD6, SET_BUS_WIDTH, after CMD55), and
 * 42 without data is ACMD42, SET_CLR_CARD_DETECT (the DAT3 pull-up): none of
 * them touches the media.
 */
static boolean_t
dwmmc_cmd_allowed(sda_cmd_t *cmdp)
{
	if (cmdp->sc_flags & SDA_CMDF_WRITE) {
		return (B_FALSE);
	}
	switch (cmdp->sc_index) {
	case 0:		/* GO_IDLE */
	case 2:		/* ALL_SEND_CID */
	case 3:		/* SEND_RELATIVE_ADDR */
	case 6:		/* SWITCH_FUNC, ACMD6 SET_BUS_WIDTH */
	case 7:		/* SELECT_CARD */
	case 8:		/* SEND_IF_COND */
	case 9:		/* SEND_CSD */
	case 10:	/* SEND_CID */
	case 12:	/* STOP_TRANSMISSION */
	case 13:	/* SEND_STATUS, ACMD13 SD_STATUS */
	case 16:	/* SET_BLOCKLEN */
	case 17:	/* READ_SINGLE_BLOCK */
	case 18:	/* READ_MULTIPLE_BLOCK */
	case 41:	/* ACMD41 SD_SEND_OP_COND */
		return (B_TRUE);
	case 42:	/* ACMD42 SET_CLR_CARD_DETECT; not CMD42 LOCK_UNLOCK */
		return (cmdp->sc_nblks == 0);
	case 51:	/* ACMD51 SEND_SCR */
	case 55:	/* APP_CMD */
		return (B_TRUE);
	default:
		return (B_FALSE);
	}
}

static void
dwmmc_fifoth_for(dwmmc_t *dw, uint32_t blksz)
{
	static const uint32_t mszs[] = { 1, 4, 8, 16, 32, 64, 128, 256 };
	uint32_t depth = blksz / 4;
	uint32_t tx = dw->dw_fifo_depth / 2;
	uint32_t txinv = dw->dw_fifo_depth - tx;
	uint32_t msize = 0, rx = 1;

	if ((blksz % 4) == 0) {
		for (int i = ARRAY_SIZE(mszs) - 1; i > 0; i--) {
			if ((depth % mszs[i]) == 0 && (txinv % mszs[i]) == 0) {
				msize = i;
				rx = mszs[i] - 1;
				break;
			}
		}
	}
	PUT32(dw, DW_FIFOTH, FIFOTH(msize, rx, tx));
}

static void
dwmmc_start_dma(dwmmc_t *dw, size_t len)
{
	uint_t n = (len + DWMMC_DESC_LEN - 1) / DWMMC_DESC_LEN;

	for (uint_t i = 0; i < n; i++) {
		dwmmc_desc_t *d = &dw->dw_desc[i];
		size_t sz = MIN(DWMMC_DESC_LEN, len - i * DWMMC_DESC_LEN);
		uint32_t des0 = DES0_OWN | DES0_CH | DES0_DIC;

		if (i == 0) {
			des0 |= DES0_FD;
		}
		if (i == n - 1) {
			des0 |= DES0_LD;
			des0 &= ~DES0_DIC;
		}
		if (i == DWMMC_NDESC - 1) {
			des0 |= DES0_ER;
		}
		d->d_des1 = (uint32_t)sz;
		d->d_des2 = dw->dw_bufpa + i * DWMMC_DESC_LEN;
		d->d_des0 = des0;
	}
	(void) ddi_dma_sync(dw->dw_descdmah, 0, 0, DDI_DMA_SYNC_FORDEV);

	(void) dwmmc_ctrl_reset(dw, CTRL_DMA_RESET | CTRL_FIFO_RESET);
	PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) | BMOD_SWRESET);
	PUT32(dw, DW_IDSTS, IDSTS_ALL);
	PUT32(dw, DW_DBADDR, dw->dw_descpa);
	PUT32(dw, DW_CTRL, GET32(dw, DW_CTRL) | CTRL_USE_IDMAC);
	PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) | BMOD_ENABLE | BMOD_FB);
	PUT32(dw, DW_PLDMND, 1);
}

static void
dwmmc_stop_dma(dwmmc_t *dw)
{
	PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) & ~BMOD_ENABLE);
	(void) dwmmc_ctrl_reset(dw, CTRL_DMA_RESET | CTRL_FIFO_RESET);
	PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) | BMOD_SWRESET);
	PUT32(dw, DW_IDSTS, IDSTS_ALL);
}

static void
dwmmc_busy_done(void *arg)
{
	dwmmc_t *dw = arg;

	mutex_enter(&dw->dw_lock);
	dw->dw_busy_tid = 0;
	mutex_exit(&dw->dw_lock);
	sda_host_transfer(dw->dw_host, 0, SDA_EOK);
}

static sda_err_t
dwmmc_cmd(void *arg, sda_cmd_t *cmdp)
{
	dwmmc_t *dw = arg;
	uint32_t cmd, st = 0;
	boolean_t data = (cmdp->sc_nblks != 0);
	boolean_t busy = B_FALSE;
	sda_err_t rv;
	uint_t i;

	if (dw->dw_readonly && !dwmmc_cmd_allowed(cmdp)) {
		dw->dw_nrefused++;
		sda_host_log(dw->dw_host, 0, "read only: refused CMD%d "
		    "(argument 0x%x, %u blocks)", cmdp->sc_index,
		    cmdp->sc_argument, cmdp->sc_nblks);
		return (SDA_EWPROTECT);
	}

	cmd = CMD_START | CMD_USE_HOLD_REG | CMD_INDX(cmdp->sc_index);
	switch (cmdp->sc_rtype) {
	case R0:
		break;
	case R1b:
	case R5b:
		busy = B_TRUE;
		/* FALLTHROUGH */
	case R1:
	case R5:
	case R6:
	case R7:
		cmd |= CMD_RESP_EXP | CMD_RESP_CRC;
		break;
	case R2:
		cmd |= CMD_RESP_EXP | CMD_RESP_LONG | CMD_RESP_CRC;
		break;
	case R3:
	case R4:
		cmd |= CMD_RESP_EXP;
		break;
	default:
		return (SDA_EINVAL);
	}
	if (cmdp->sc_index == 0 || cmdp->sc_index == 12) {
		cmd |= CMD_STOP;
	} else if (cmdp->sc_index != 13) {
		cmd |= CMD_PRV_DAT_WAIT;
	}

	mutex_enter(&dw->dw_lock);
	if (dw->dw_cmd != NULL) {
		mutex_exit(&dw->dw_lock);
		return (SDA_EINVAL);
	}
	if (dw->dw_need_init) {
		cmd |= CMD_INIT;
		dw->dw_need_init = B_FALSE;
	}

	/* a card still busy from an R1b command, or programming */
	if ((cmd & CMD_STOP) == 0 && cmdp->sc_index != 13 &&
	    !dwmmc_wait_clear(dw, DW_STATUS, STATUS_BUSY, 500000)) {
		sda_host_log(dw->dw_host, 0, "CMD%d: card busy before it "
		    "(STATUS 0x%x)", cmdp->sc_index, GET32(dw, DW_STATUS));
		mutex_exit(&dw->dw_lock);
		return (SDA_ETIME);
	}

	if (data) {
		size_t len = (size_t)cmdp->sc_blksz * cmdp->sc_nblks;

		if (len == 0 || len > DWMMC_BOUNCESZ || (len % 4) != 0) {
			mutex_exit(&dw->dw_lock);
			return (SDA_EINVAL);
		}
		cmd |= CMD_DAT_EXP;
		dw->dw_xfer_read = (cmdp->sc_flags & SDA_CMDF_READ) != 0;
		if (!dw->dw_xfer_read) {
			cmd |= CMD_DAT_WR;
			bcopy(cmdp->sc_kvaddr, dw->dw_buf, len);
			(void) ddi_dma_sync(dw->dw_bufdmah, 0, len,
			    DDI_DMA_SYNC_FORDEV);
		}
		if (cmdp->sc_nblks > 1 &&
		    (cmdp->sc_flags & SDA_CMDF_AUTO_CMD12) != 0) {
			cmd |= CMD_SEND_STOP;
		}
		dw->dw_cmd = cmdp;
		dw->dw_xfer_len = len;
		dw->dw_xfer_err = SDA_EOK;
		dw->dw_nxfer++;
		dw->dw_nbytes += len;
		PUT32(dw, DW_TMOUT, 0xffffffffU);
		PUT32(dw, DW_BLKSIZ, cmdp->sc_blksz);
		PUT32(dw, DW_BYTCNT, (uint32_t)len);
		dwmmc_fifoth_for(dw, cmdp->sc_blksz);
		dwmmc_start_dma(dw, len);
	}

	PUT32(dw, DW_RINTSTS, INT_CMD_DONE | INT_CMD_ERRS);
	PUT32(dw, DW_CMDARG, cmdp->sc_argument);
	PUT32(dw, DW_CMD, cmd);
	dw->dw_ncmd++;

	/* the command phase: up to 100 ms (a 64-clock timeout at 400 kHz) */
	for (i = 0; i < 100000; i += 5) {
		st = GET32(dw, DW_RINTSTS);
		if (st & (INT_CMD_DONE | INT_CMD_ERRS)) {
			break;
		}
		drv_usecwait(5);
	}
	PUT32(dw, DW_RINTSTS, st & (INT_CMD_DONE | INT_CMD_ERRS));

	if ((st & INT_CMD_ERRS) != 0 || (st & INT_CMD_DONE) == 0) {
		if ((st & INT_CMD_DONE) == 0 || (st & INT_RTO) != 0) {
			rv = SDA_ETIME;
		} else if (st & INT_RCRC) {
			rv = SDA_ECRC7;
		} else {
			rv = SDA_EPROTO;
		}
		if (data) {
			dwmmc_stop_dma(dw);
			dw->dw_cmd = NULL;
		}
		dw->dw_nerr++;
		if (dwmmc_debug || (cmdp->sc_flags & SDA_CMDF_INIT) == 0 ||
		    (st & INT_RTO) == 0) {
			sda_host_log(dw->dw_host, 0, "CMD%d (argument 0x%x): "
			    "RINTSTS 0x%x STATUS 0x%x", cmdp->sc_index,
			    cmdp->sc_argument, st, GET32(dw, DW_STATUS));
		}
		mutex_exit(&dw->dw_lock);
		return (rv);
	}

	if (cmd & CMD_RESP_LONG) {
		/* the framework wants the words least significant first */
		cmdp->sc_response[0] = GET32(dw, DW_RESP0);
		cmdp->sc_response[1] = GET32(dw, DW_RESP1);
		cmdp->sc_response[2] = GET32(dw, DW_RESP2);
		cmdp->sc_response[3] = GET32(dw, DW_RESP3);
	} else if (cmd & CMD_RESP_EXP) {
		cmdp->sc_response[0] = GET32(dw, DW_RESP0);
	}

	if (busy && !data &&
	    !dwmmc_wait_clear(dw, DW_STATUS, STATUS_BUSY, 1000000)) {
		sda_host_log(dw->dw_host, 0, "CMD%d: card still busy after it "
		    "(STATUS 0x%x, response 0x%x)", cmdp->sc_index,
		    GET32(dw, DW_STATUS), cmdp->sc_response[0]);
		mutex_exit(&dw->dw_lock);
		return (SDA_ETIME);
	}
	if (busy && !data) {
		/*
		 * sda treats a busy (R1b) command as one with a data phase
		 * and waits for sda_host_transfer(), as sdhost's controller
		 * raises transfer complete when busy ends.  Busy has ended;
		 * report it, outside this context (sda holds the slot lock).
		 */
		dw->dw_busy_tid = timeout(dwmmc_busy_done, dw, 0);
	}
	mutex_exit(&dw->dw_lock);
	return (SDA_EOK);
}

/*
 * The data phase ends: DATA_OVER, a data error, or an IDMAC error.
 * Called with dw_lock held; returns the command to complete, if any.
 */
static sda_cmd_t *
dwmmc_data_intr(dwmmc_t *dw, uint32_t st, uint32_t idst, sda_err_t *errp)
{
	sda_cmd_t *cmdp = dw->dw_cmd;
	sda_err_t err = SDA_EOK;

	if (cmdp == NULL) {
		return (NULL);
	}
	if (st & INT_DRTO) {
		err = SDA_ETIME;
	} else if (st & INT_DCRC) {
		err = SDA_ECRC7;
	} else if ((st & INT_DATA_ERRS) != 0 ||
	    (idst & (IDSTS_AI | IDSTS_FBE | IDSTS_DU | IDSTS_CES)) != 0) {
		err = SDA_EIO;
	} else if ((st & INT_DATA_OVER) == 0) {
		return (NULL);
	}

	if (err != SDA_EOK) {
		dw->dw_nerr++;
		dwmmc_stop_dma(dw);
	} else {
		PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) & ~BMOD_ENABLE);
		if (dw->dw_xfer_read) {
			(void) ddi_dma_sync(dw->dw_bufdmah, 0, dw->dw_xfer_len,
			    DDI_DMA_SYNC_FORKERNEL);
			bcopy(dw->dw_buf, cmdp->sc_kvaddr, dw->dw_xfer_len);
		}
		cmdp->sc_resid = 0;
	}
	dw->dw_cmd = NULL;
	*errp = err;
	return (cmdp);
}

static uint_t
dwmmc_intr(caddr_t arg1, caddr_t arg2 __unused)
{
	dwmmc_t *dw = (void *)arg1;
	uint32_t st, idst;
	sda_cmd_t *done;
	sda_err_t err = SDA_EOK;
	boolean_t detect = B_FALSE;

	mutex_enter(&dw->dw_lock);
	st = GET32(dw, DW_MINTSTS);
	idst = GET32(dw, DW_IDSTS);
	if (st == 0 && (idst & (IDSTS_AI | IDSTS_FBE | IDSTS_DU |
	    IDSTS_CES)) == 0) {
		mutex_exit(&dw->dw_lock);
		return (DDI_INTR_UNCLAIMED);
	}
	PUT32(dw, DW_RINTSTS, st & (INT_DATA_OVER | INT_DATA_ERRS | INT_CD));
	PUT32(dw, DW_IDSTS, idst);
	if (st & INT_CD) {
		detect = B_TRUE;
	}
	done = dwmmc_data_intr(dw, st, idst, &err);
	mutex_exit(&dw->dw_lock);

	if (done != NULL) {
		sda_host_transfer(dw->dw_host, 0, err);
	}
	if (detect) {
		sda_host_detect(dw->dw_host, 0);
	}
	return (DDI_INTR_CLAIMED);
}

static sda_err_t
dwmmc_getprop(void *arg, sda_prop_t prop, uint32_t *val)
{
	dwmmc_t *dw = arg;

	switch (prop) {
	case SDA_PROP_INSERTED:
		mutex_enter(&dw->dw_lock);
		*val = (GET32(dw, DW_CDETECT) & 1) == 0;	/* active low */
		mutex_exit(&dw->dw_lock);
		break;
	case SDA_PROP_WPROTECT:
		/* the slot has no write protect switch ("disable-wp") */
		*val = dw->dw_readonly;
		break;
	case SDA_PROP_CLOCK:
		*val = dw->dw_clock;
		break;
	case SDA_PROP_OCR:
		*val = OCR_32_33V | OCR_33_34V;
		break;
	case SDA_PROP_CAP_4BITS:
		*val = B_TRUE;
		break;
	case SDA_PROP_CAP_HISPEED:
		*val = dw->dw_hispeed;
		break;
	case SDA_PROP_CAP_8BITS:
	case SDA_PROP_CAP_INTR:
	case SDA_PROP_CAP_NOPIO:
		*val = B_FALSE;
		break;
	case SDA_PROP_MAXXFER:
		*val = DWMMC_BOUNCESZ;
		break;
	default:
		return (SDA_ENOTSUP);
	}
	return (SDA_EOK);
}

static sda_err_t
dwmmc_setprop(void *arg, sda_prop_t prop, uint32_t val)
{
	dwmmc_t *dw = arg;
	sda_err_t rv = SDA_EOK;

	mutex_enter(&dw->dw_lock);
	switch (prop) {
	case SDA_PROP_LED:
		break;
	case SDA_PROP_CLOCK:
		rv = dwmmc_set_clock(dw, val);
		break;
	case SDA_PROP_BUSWIDTH:
		if (val == 1) {
			dw->dw_ctype = 0;
		} else if (val == 4) {
			dw->dw_ctype = CTYPE_4BIT;
		} else {
			rv = SDA_EINVAL;
			break;
		}
		PUT32(dw, DW_CTYPE, dw->dw_ctype);
		break;
	case SDA_PROP_OCR:
		/* 3.3 V only, from the board's regulator */
		if ((val & ~(OCR_32_33V | OCR_33_34V)) != 0 ||
		    (val & (OCR_32_33V | OCR_33_34V)) == 0) {
			rv = SDA_ENOTSUP;
		}
		break;
	case SDA_PROP_HISPEED:
		/*
		 * Nothing to program for 3.3 V high speed: the card's timing
		 * changed with its CMD6 switch, and sda sets the clock next.
		 */
		rv = (val == 0 || dw->dw_hispeed) ? SDA_EOK : SDA_ENOTSUP;
		break;
	default:
		rv = SDA_ENOTSUP;
		break;
	}
	mutex_exit(&dw->dw_lock);
	return (rv);
}

static sda_err_t
dwmmc_poll(void *arg)
{
	(void) dwmmc_intr(arg, NULL);
	return (SDA_EOK);
}

static sda_err_t
dwmmc_reset(void *arg)
{
	dwmmc_t *dw = arg;
	sda_err_t rv;

	mutex_enter(&dw->dw_lock);
	dw->dw_cmd = NULL;
	rv = dwmmc_init(dw) ? SDA_EOK : SDA_ERESET;
	mutex_exit(&dw->dw_lock);
	return (rv);
}

static sda_err_t
dwmmc_halt(void *arg)
{
	dwmmc_t *dw = arg;

	mutex_enter(&dw->dw_lock);
	PUT32(dw, DW_INTMASK, 0);
	(void) dwmmc_set_clock(dw, 0);
	mutex_exit(&dw->dw_lock);
	return (SDA_EOK);
}

static sda_ops_t dwmmc_ops = {
	SDA_OPS_VERSION,
	dwmmc_cmd,
	dwmmc_getprop,
	dwmmc_setprop,
	dwmmc_poll,
	dwmmc_reset,
	dwmmc_halt
};

static boolean_t
dwmmc_dma_alloc(dwmmc_t *dw, size_t len, ddi_dma_handle_t *dmah,
    ddi_acc_handle_t *acch, caddr_t *kvap, uint32_t *pap)
{
	ddi_dma_cookie_t c;
	uint_t nc;
	size_t rlen;

	if (ddi_dma_alloc_handle(dw->dw_dip, &dwmmc_dmaattr, DDI_DMA_SLEEP,
	    NULL, dmah) != DDI_SUCCESS) {
		return (B_FALSE);
	}
	if (ddi_dma_mem_alloc(*dmah, len, &dwmmc_bufattr, DDI_DMA_CONSISTENT,
	    DDI_DMA_SLEEP, NULL, kvap, &rlen, acch) != DDI_SUCCESS) {
		ddi_dma_free_handle(dmah);
		return (B_FALSE);
	}
	if (ddi_dma_addr_bind_handle(*dmah, NULL, *kvap, len,
	    DDI_DMA_RDWR | DDI_DMA_CONSISTENT, DDI_DMA_SLEEP, NULL, &c,
	    &nc) != DDI_DMA_MAPPED || nc != 1) {
		ddi_dma_mem_free(acch);
		ddi_dma_free_handle(dmah);
		return (B_FALSE);
	}
	*pap = (uint32_t)c.dmac_laddress;
	bzero(*kvap, len);
	return (B_TRUE);
}

static void
dwmmc_dma_free(ddi_dma_handle_t *dmah, ddi_acc_handle_t *acch)
{
	if (*dmah != NULL) {
		(void) ddi_dma_unbind_handle(*dmah);
		ddi_dma_mem_free(acch);
		ddi_dma_free_handle(dmah);
		*dmah = NULL;
	}
}

static void
dwmmc_teardown(dwmmc_t *dw)
{
	if (dw->dw_host != NULL) {
		sda_host_free(dw->dw_host);
	}
	if (dw->dw_ih != NULL) {
		(void) ddi_intr_disable(dw->dw_ih);
		(void) ddi_intr_remove_handler(dw->dw_ih);
		(void) ddi_intr_free(dw->dw_ih);
		mutex_destroy(&dw->dw_lock);
	}
	dwmmc_dma_free(&dw->dw_descdmah, &dw->dw_descacch);
	dwmmc_dma_free(&dw->dw_bufdmah, &dw->dw_bufacch);
	if (dw->dw_regh != NULL) {
		ddi_regs_map_free(&dw->dw_regh);
	}
	kmem_free(dw, sizeof (*dw));
}

static int
dwmmc_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	dwmmc_t *dw;
	uint32_t hcon;
	int n;

	if (cmd != DDI_ATTACH) {
		return (DDI_FAILURE);
	}

	dw = kmem_zalloc(sizeof (*dw), KM_SLEEP);
	dw->dw_dip = dip;
	dw->dw_readonly = (dwmmc_readonly != 0);
	ddi_set_driver_private(dip, dw);

	if (ddi_regs_map_setup(dip, 0, &dw->dw_regs, 0, 0, &dwmmc_regattr,
	    &dw->dw_regh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot map the registers");
		goto fail;
	}
	dw->dw_verid = GET32(dw, DW_VERID) & 0xffff;
	hcon = GET32(dw, DW_HCON);
	if (dw->dw_verid < 0x240a || HCON_TRANS_MODE(hcon) != 0 ||
	    HCON_ADDR_64(hcon) != 0) {
		/* data at 0x100, no IDMAC, or 64-bit descriptors: not here */
		dev_err(dip, CE_WARN, "version 0x%x, HCON 0x%x: not supported",
		    dw->dw_verid, hcon);
		goto fail;
	}
	dw->dw_fifo_depth = (uint32_t)ddi_prop_get_int64(DDI_DEV_T_ANY, dip,
	    DDI_PROP_DONTPASS, "fifo-depth", 0);
	if (dw->dw_fifo_depth == 0) {
		dw->dw_fifo_depth = (uint32_t)ddi_prop_get_int(DDI_DEV_T_ANY,
		    dip, DDI_PROP_DONTPASS, "fifo-depth", 0);
	}
	dw->dw_max_hz = (uint32_t)ddi_prop_get_int64(DDI_DEV_T_ANY, dip,
	    DDI_PROP_DONTPASS, "max-frequency", 0);
	if (dw->dw_max_hz == 0) {
		dw->dw_max_hz = (uint32_t)ddi_prop_get_int(DDI_DEV_T_ANY, dip,
		    DDI_PROP_DONTPASS, "max-frequency", 0);
	}
	if (dw->dw_max_hz == 0)
		dw->dw_max_hz = dwmmc_bus_hz;
	dw->dw_hispeed = (dwmmc_hispeed != 0 && dw->dw_max_hz >= 50000000 &&
	    ddi_prop_exists(DDI_DEV_T_ANY, dip, DDI_PROP_DONTPASS,
	    "cap-sd-highspeed"));
	if (dw->dw_fifo_depth == 0) {
		/* the reset value of RX_WMark is depth - 1 */
		dw->dw_fifo_depth = ((GET32(dw, DW_FIFOTH) >> 16) & 0xfff) + 1;
	}

	if (!dwmmc_dma_alloc(dw, DWMMC_BOUNCESZ, &dw->dw_bufdmah,
	    &dw->dw_bufacch, &dw->dw_buf, &dw->dw_bufpa) ||
	    !dwmmc_dma_alloc(dw, DWMMC_NDESC * sizeof (dwmmc_desc_t),
	    &dw->dw_descdmah, &dw->dw_descacch, (caddr_t *)&dw->dw_desc,
	    &dw->dw_descpa)) {
		dev_err(dip, CE_WARN, "cannot allocate DMA memory");
		goto fail;
	}

	if (ddi_intr_alloc(dip, &dw->dw_ih, DDI_INTR_TYPE_FIXED, 0, 1, &n,
	    DDI_INTR_ALLOC_STRICT) != DDI_SUCCESS || n != 1) {
		dev_err(dip, CE_WARN, "cannot allocate the interrupt");
		dw->dw_ih = NULL;
		goto fail;
	}
	if (ddi_intr_get_pri(dw->dw_ih, &dw->dw_ipri) != DDI_SUCCESS ||
	    ddi_intr_add_handler(dw->dw_ih, dwmmc_intr, dw, NULL) !=
	    DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot add the interrupt handler");
		(void) ddi_intr_free(dw->dw_ih);
		dw->dw_ih = NULL;
		goto fail;
	}
	mutex_init(&dw->dw_lock, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(dw->dw_ipri));

	mutex_enter(&dw->dw_lock);
	if (!dwmmc_init(dw)) {
		mutex_exit(&dw->dw_lock);
		dev_err(dip, CE_WARN, "cannot initialize the controller");
		goto fail;
	}
	mutex_exit(&dw->dw_lock);

	dw->dw_host = sda_host_alloc(dip, 1, &dwmmc_ops, NULL);
	if (dw->dw_host == NULL) {
		goto fail;
	}
	sda_host_set_private(dw->dw_host, 0, dw);

	if (ddi_intr_enable(dw->dw_ih) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot enable the interrupt");
		goto fail;
	}
	if (sda_host_attach(dw->dw_host) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "sda_host_attach failed");
		goto fail;
	}

	dev_err(dip, CE_CONT, "?DW MSHC version %x, FIFO %u words, "
	    "up to %u Hz%s, %s\n", dw->dw_verid, dw->dw_fifo_depth,
	    dw->dw_max_hz,
	    dw->dw_hispeed ? " (high speed)" : "",
	    dw->dw_readonly ? "read only" : "read-write");
	ddi_report_dev(dip);
	return (DDI_SUCCESS);

fail:
	ddi_set_driver_private(dip, NULL);
	dwmmc_teardown(dw);
	return (DDI_FAILURE);
}

static int
dwmmc_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
	dwmmc_t *dw = ddi_get_driver_private(dip);

	if (cmd != DDI_DETACH || dw == NULL) {
		return (DDI_FAILURE);
	}
	sda_host_detach(dw->dw_host);
	(void) dwmmc_halt(dw);
	if (dw->dw_busy_tid != 0) {
		(void) untimeout(dw->dw_busy_tid);
	}
	ddi_set_driver_private(dip, NULL);
	dwmmc_teardown(dw);
	return (DDI_SUCCESS);
}

static int
dwmmc_quiesce(dev_info_t *dip)
{
	dwmmc_t *dw = ddi_get_driver_private(dip);

	if (dw != NULL) {
		PUT32(dw, DW_INTMASK, 0);
		PUT32(dw, DW_BMOD, GET32(dw, DW_BMOD) & ~BMOD_ENABLE);
	}
	return (DDI_SUCCESS);
}

static struct dev_ops dwmmc_dev_ops = {
	.devo_rev = DEVO_REV,
	.devo_refcnt = 0,
	.devo_getinfo = ddi_no_info,
	.devo_identify = nulldev,
	.devo_probe = nulldev,
	.devo_attach = dwmmc_attach,
	.devo_detach = dwmmc_detach,
	.devo_reset = nodev,
	.devo_quiesce = dwmmc_quiesce
};

static struct modldrv dwmmc_modldrv = {
	.drv_modops = &mod_driverops,
	.drv_linkinfo = "DesignWare MSHC SD host",
	.drv_dev_ops = &dwmmc_dev_ops
};

static struct modlinkage dwmmc_modlinkage = {
	.ml_rev = MODREV_1,
	.ml_linkage = { &dwmmc_modldrv, NULL }
};

int
_init(void)
{
	int rv;

	sda_host_init_ops(&dwmmc_dev_ops);
	if ((rv = mod_install(&dwmmc_modlinkage)) != 0) {
		sda_host_fini_ops(&dwmmc_dev_ops);
	}
	return (rv);
}

int
_fini(void)
{
	int rv;

	if ((rv = mod_remove(&dwmmc_modlinkage)) == 0) {
		sda_host_fini_ops(&dwmmc_dev_ops);
	}
	return (rv);
}

int
_info(struct modinfo *modinfop)
{
	return (mod_info(&dwmmc_modlinkage, modinfop));
}
