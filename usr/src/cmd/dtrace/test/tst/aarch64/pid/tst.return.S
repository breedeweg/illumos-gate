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
 * The ways out of a function that libdtrace makes return probes for: ret,
 * a tail call with b, and br.  The b inside complex() is not one of them.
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
	mov	x0, #0
	bl	complex
	mov	x0, #1
	bl	complex
	mov	x0, #2
	bl	complex
	mov	w0, #0
	ldp	x29, x30, [sp], #32
	ret
	SET_SIZE(main)

	/* complex(0) returns with ret, (1) with b, (2) with br */
	ENTRY(complex)
	cmp	x0, #1
	b.eq	1f
	b.hi	2f
	b	3f
3:	ret
1:	b	other
2:	adr	x1, other
	br	x1
	SET_SIZE(complex)

	ENTRY(other)
	ret
	SET_SIZE(other)
