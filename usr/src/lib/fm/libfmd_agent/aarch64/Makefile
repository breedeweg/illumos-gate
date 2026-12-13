#
# This file and its contents are supplied under the terms of the
# Common Development and Distribution License ("CDDL"), version 1.0.
# You may only use this file in accordance with the terms of version
# 1.0 of the CDDL.
#
# A full copy of the text of the CDDL should have accompanied this
# source.  A copy of the CDDL is also available via the Internet at
# http://www.illumos.org/license/CDDL.
#

include ../Makefile.com
include ../../../Makefile.lib.64

# The CPU operations (fmd_agent_i386.c) use devfm ioctls that only x86 has;
# the mapfile exports them only on _x86.
LIBSRCS =	fmd_agent.c
SRCS =		../common/fmd_agent.c

install: all $(ROOTLIBS) $(ROOTLINKS)
