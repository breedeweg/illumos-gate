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
 * Each return of complex() fires its return probe once, with the offset
 * of the instruction it left by: ret, b (a tail call) and br.
 */

#pragma D option destructive
#pragma D option quiet

pid$1:a.out:waiting:entry
{
	this->a = (char *)alloca(1);
	*this->a = 1;
	copyout(this->a, arg0, 1);
}

pid$1:a.out:complex:return
{
	printf("%s:%s %x\n", probefunc, probename, arg0);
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
