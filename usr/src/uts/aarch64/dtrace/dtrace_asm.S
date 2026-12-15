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
 * DTrace routines that have to be written in assembly language.
 *
 * Loads from addresses DTrace was given run with CPU_DTRACE_NOFAULT set.  If
 * such a load faults, trap() sets CPU_DTRACE_BADADDR and resumes at the next
 * instruction, leaving the destination register as it was, so every load
 * below has its result register cleared first: a faulting load reads as 0.
 *
 * User memory is read and written with the unprivileged ldtr and sttr forms,
 * as copyin() and copyout() do, so a kernel address given as a user one
 * faults instead of being read.
 */

#include <sys/asm_linkage.h>

/* CPU_DTRACE_BADADDR from <sys/cpuvar.h>; dtrace_isa.c checks the value. */
#define	DTRACE_ASM_BADADDR_BIT	2

	/*
	 * greg_t dtrace_getfp(void)
	 *
	 * The frame pointer of the caller.
	 */
	ENTRY_NP(dtrace_getfp)
	mov	x0, x29
	ret
	SET_SIZE(dtrace_getfp)

	/*
	 * uint32_t dtrace_cas32(uint32_t *target, uint32_t cmp, uint32_t new)
	 * void *dtrace_casptr(void *target, void *cmp, void *new)
	 *
	 * Compare and swap; return the old value.
	 */
	ENTRY(dtrace_cas32)
1:	ldaxr	w3, [x0]
	cmp	w3, w1
	b.ne	2f
	stlxr	w4, w2, [x0]
	cbnz	w4, 1b
	mov	w0, w3
	ret
2:	clrex
	mov	w0, w3
	ret
	SET_SIZE(dtrace_cas32)

	ENTRY(dtrace_casptr)
1:	ldaxr	x3, [x0]
	cmp	x3, x1
	b.ne	2f
	stlxr	w4, x2, [x0]
	cbnz	w4, 1b
	mov	x0, x3
	ret
2:	clrex
	mov	x0, x3
	ret
	SET_SIZE(dtrace_casptr)

	/*
	 * uintptr_t dtrace_caller(int aframes)
	 *
	 * The caller is not known here: -1 makes the framework walk the stack.
	 */
	ENTRY(dtrace_caller)
	mov	x0, #-1
	ret
	SET_SIZE(dtrace_caller)

	/*
	 * void dtrace_copyin_bytes(uintptr_t uaddr, uintptr_t kaddr, size_t size,
	 *     volatile uint16_t *flags)
	 * void dtrace_copyout_bytes(uintptr_t kaddr, uintptr_t uaddr,
	 *     size_t size, volatile uint16_t *flags)
	 * void dtrace_copyinstr_bytes(uintptr_t uaddr, uintptr_t kaddr,
	 *     size_t size, volatile uint16_t *flags)
	 * void dtrace_copyoutstr_bytes(uintptr_t kaddr, uintptr_t uaddr,
	 *     size_t size, volatile uint16_t *flags)
	 *
	 * Byte copies between user and kernel memory for dtrace_copyin(),
	 * dtrace_copyout(), dtrace_copyinstr() and dtrace_copyoutstr(); the
	 * addresses have passed dtrace_copycheck().  The string versions stop
	 * after the terminating NUL, and all of them stop at the first fault,
	 * so cpuc_dtrace_illval keeps the first bad address.
	 */
	ENTRY(dtrace_copyin_bytes)
	cbz	x2, 2f
1:	mov	w4, #0
	ldtrb	w4, [x0]
	ldrh	w5, [x3]
	tbnz	w5, #DTRACE_ASM_BADADDR_BIT, 2f
	strb	w4, [x1]
	add	x0, x0, #1
	add	x1, x1, #1
	subs	x2, x2, #1
	b.ne	1b
2:	ret
	SET_SIZE(dtrace_copyin_bytes)

	ENTRY(dtrace_copyout_bytes)
	cbz	x2, 2f
1:	ldrb	w4, [x0]
	sttrb	w4, [x1]
	ldrh	w5, [x3]
	tbnz	w5, #DTRACE_ASM_BADADDR_BIT, 2f
	add	x0, x0, #1
	add	x1, x1, #1
	subs	x2, x2, #1
	b.ne	1b
2:	ret
	SET_SIZE(dtrace_copyout_bytes)

	ENTRY(dtrace_copyinstr_bytes)
	cbz	x2, 2f
1:	mov	w4, #0
	ldtrb	w4, [x0]
	ldrh	w5, [x3]
	tbnz	w5, #DTRACE_ASM_BADADDR_BIT, 2f
	strb	w4, [x1]
	cbz	w4, 2f
	add	x0, x0, #1
	add	x1, x1, #1
	subs	x2, x2, #1
	b.ne	1b
2:	ret
	SET_SIZE(dtrace_copyinstr_bytes)

	ENTRY(dtrace_copyoutstr_bytes)
	cbz	x2, 2f
1:	ldrb	w4, [x0]
	sttrb	w4, [x1]
	ldrh	w5, [x3]
	tbnz	w5, #DTRACE_ASM_BADADDR_BIT, 2f
	cbz	w4, 2f
	add	x0, x0, #1
	add	x1, x1, #1
	subs	x2, x2, #1
	b.ne	1b
2:	ret
	SET_SIZE(dtrace_copyoutstr_bytes)

	/*
	 * uintptr_t dtrace_fulword(void *uaddr)
	 * uint8_t dtrace_fuword8_nocheck(void *uaddr)
	 * uint16_t dtrace_fuword16_nocheck(void *uaddr)
	 * uint32_t dtrace_fuword32_nocheck(void *uaddr)
	 * uint64_t dtrace_fuword64_nocheck(void *uaddr)
	 */
	ENTRY(dtrace_fulword)
	mov	x1, x0
	mov	x0, #0
	ldtr	x0, [x1]
	ret
	SET_SIZE(dtrace_fulword)

	ENTRY(dtrace_fuword8_nocheck)
	mov	x1, x0
	mov	x0, #0
	ldtrb	w0, [x1]
	ret
	SET_SIZE(dtrace_fuword8_nocheck)

	ENTRY(dtrace_fuword16_nocheck)
	mov	x1, x0
	mov	x0, #0
	ldtrh	w0, [x1]
	ret
	SET_SIZE(dtrace_fuword16_nocheck)

	ENTRY(dtrace_fuword32_nocheck)
	mov	x1, x0
	mov	x0, #0
	ldtr	w0, [x1]
	ret
	SET_SIZE(dtrace_fuword32_nocheck)

	ENTRY(dtrace_fuword64_nocheck)
	mov	x1, x0
	mov	x0, #0
	ldtr	x0, [x1]
	ret
	SET_SIZE(dtrace_fuword64_nocheck)

	/*
	 * void dtrace_probe_error(dtrace_state_t *state, dtrace_epid_t epid,
	 *     int which, int fault, int fltoffs, uintptr_t illval)
	 *
	 * Fire dtrace:::ERROR with these six values as arg0 to arg5.
	 * dtrace_probe() takes only five arguments, so arg5 is left in the
	 * word just above this function's frame record, where dtrace_getarg()
	 * looks for it.
	 */
	ENTRY(dtrace_probe_error)
	stp	x29, x30, [sp, #-32]!
	mov	x29, sp
	str	x5, [sp, #16]
	mov	x5, x4
	mov	x4, x3
	mov	x3, x2
	mov	x2, x1
	mov	x1, x0
	ldr	x0, =dtrace_probeid_error
	ldr	w0, [x0]
	bl	dtrace_probe
	ldp	x29, x30, [sp], #32
	ret
	SET_SIZE(dtrace_probe_error)

	/*
	 * void dtrace_systrace_probe(dtrace_id_t id, uintptr_t arg0, ...,
	 *     uintptr_t arg5)
	 *
	 * The syscall provider's probe function.  It fires with six arguments,
	 * but dtrace_probe() takes five, and here all seven arguments travel in
	 * registers (on x86 the last one is on the stack, where dtrace_getarg()
	 * finds it).  So arg5 is left above the frame record as in
	 * dtrace_probe_error().
	 */
	ENTRY(dtrace_systrace_probe)
	stp	x29, x30, [sp, #-32]!
	mov	x29, sp
	str	x6, [sp, #16]
	bl	dtrace_probe
	ldp	x29, x30, [sp], #32
	ret
	SET_SIZE(dtrace_systrace_probe)
