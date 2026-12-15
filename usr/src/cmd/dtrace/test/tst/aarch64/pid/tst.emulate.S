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
 * Every instruction type that fasttrap emulates on aarch64, each checking
 * its own result: tst.emulate.d puts a probe on every instruction, and a
 * wrongly emulated one ends up in bad().
 */

#include <sys/asm_linkage.h>

	ENTRY(waiting)
	ldrb	w0, [x0]
	ret
	SET_SIZE(waiting)

	ENTRY(main)
	stp	x29, x30, [sp, #-32]!
	mov	x29, sp
	strb	wzr, [sp, #16]
1:	add	x0, sp, #16
	bl	waiting
	cbz	w0, 1b
	bl	emulate
	mov	w0, #0
	ldp	x29, x30, [sp], #32
	ret
	SET_SIZE(main)

	ENTRY(emulate)
	stp	x29, x30, [sp, #-16]!
	mov	x29, sp

	/* ldr (literal): 32-bit, 64-bit, ldrsw, prfm */
	ldr	w1, lit32
	mov	w3, #0xcdef
	movk	w3, #0x89ab, lsl #16
	cmp	w1, w3
	b.ne	bad
	ldr	x1, lit64
	mov	x3, #0xcdef
	movk	x3, #0x89ab, lsl #16
	movk	x3, #0x4567, lsl #32
	movk	x3, #0x0123, lsl #48
	cmp	x1, x3
	b.ne	bad
	ldrsw	x1, litneg
	cmn	x1, #16
	b.ne	bad
	prfm	pldl1keep, lit64

	/* adr, adrp */
	adr	x1, lit32
	adrp	x2, lit32
	add	x2, x2, :lo12:lit32
	cmp	x1, x2
	b.ne	bad
	adrp	x2, emudata
	add	x2, x2, :lo12:emudata
	ldr	x4, [x2]
	mov	x3, #0x7788
	movk	x3, #0x5566, lsl #16
	movk	x3, #0x3344, lsl #32
	movk	x3, #0x1122, lsl #48
	cmp	x4, x3
	b.ne	bad

	/* b.cond, each condition taken and not taken */
	mov	x5, #0
	cmp	x5, #0			/* Z C */
	b.eq	2f
	b	bad
2:	b.ne	bad
	b.hs	3f
	b	bad
3:	b.lo	bad
	b.hi	bad
	b.ls	4f
	b	bad
4:	cmp	x5, #1			/* N */
	b.mi	5f
	b	bad
5:	b.pl	bad
	b.ge	bad
	b.lt	6f
	b	bad
6:	b.gt	bad
	b.le	7f
	b	bad
7:	mov	x6, #-1
	lsr	x6, x6, #1
	adds	x6, x6, #1		/* N V */
	b.vs	8f
	b	bad
8:	b.vc	bad
	b.lt	bad
	b.ge	9f
	b	bad
9:	cmp	x6, #0			/* C, not Z */
	b.hi	10f
	b	bad
10:	b.al	11f
	b	bad

	/* cbz, cbnz: a value that is zero only in its low 32 bits */
11:	mov	x8, #0x100000000
	cbz	w8, 12f
	b	bad
12:	cbnz	w8, bad
	cbz	x8, bad
	cbnz	x8, 13f
	b	bad

	/*
	 * tbz, tbnz: bit 32, bit 3, bit 0.  These go to bad() through .Lbad:
	 * the link-editor does not support R_AARCH64_TSTBR14 yet.
	 */
13:	tbz	x8, #32, .Lbad
	tbnz	x8, #32, 14f
	b	bad
14:	tbnz	x8, #3, .Lbad
	tbz	x8, #3, 15f
	b	bad
15:	tbnz	w8, #0, .Lbad

	/* bl, blr, br, ret */
	mov	x0, #5
	bl	leaf
	cmp	x0, #15
	b.ne	bad
	adr	x9, leaf
	blr	x9
	cmp	x0, #45
	b.ne	bad
	adr	x10, 16f
	br	x10
	b	bad
16:	ldp	x29, x30, [sp], #16
	ret
.Lbad:	b	bad
	SET_SIZE(emulate)

	ENTRY(leaf)
	add	x1, x0, x0
	add	x0, x0, x1
	ret
	SET_SIZE(leaf)

	ENTRY(bad)
	udf	#0
	SET_SIZE(bad)

	/* Outside any function, so that no probe overwrites them. */
	.p2align 3
lit64:	.quad	0x0123456789abcdef
lit32:	.word	0x89abcdef
litneg:	.word	0xfffffff0

	.data
	.p2align 3
emudata:
	.quad	0x1122334455667788
