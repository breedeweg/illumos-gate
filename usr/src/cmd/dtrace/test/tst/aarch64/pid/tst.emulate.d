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
 * A probe on every instruction of the emulation test, which checks the
 * effect of each emulated instruction and goes to bad() if one is wrong.
 */

#pragma D option destructive

pid$1:a.out:waiting:entry
{
	this->a = (char *)alloca(1);
	*this->a = 1;
	copyout(this->a, arg0, 1);
}

pid$1:a.out:main:,
pid$1:a.out:emulate:,
pid$1:a.out:leaf:
{
}

pid$1:a.out:bad:entry
{
	exit(1);
}

syscall::rexit:entry
/pid == $1/
{
	exit(0);
}

BEGIN
{
	/*
	 * Let's just do this for 5 seconds.
	 */
	timeout = timestamp + 5000000000;
}

profile:::tick-4
/timestamp > timeout/
{
	trace("test timed out");
	exit(1);
}
