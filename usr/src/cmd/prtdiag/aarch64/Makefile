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

#
# prtdiag on aarch64 reports the same SMBIOS data as on x86 (the firmware,
# e.g. EDK2/AAVMF, provides SMBIOS tables), so it builds the x86 sources.
#

SRCDIR		= ..

include $(SRCDIR)/Makefile.com

OBJS		+= smbios.o

LDLIBS		+= -lsmbios -lnvpair -lpcidb -L$(ROOT)/usr/lib/fm -ltopo
LDFLAGS		+= -R/usr/lib/fm

.KEEP_STATE:

all:	$(PROG)

%.o: $(SRCDIR)/i386/%.c
	$(COMPILE.c) -o $@ $<
	$(POST_PROCESS_O)

%.po: $(SRCDIR)/i386/%.c
	$(COMPILE.cpp) $<  > $<.i
	$(BUILD.po)

include $(SRCDIR)/i386/Makefile.targ
