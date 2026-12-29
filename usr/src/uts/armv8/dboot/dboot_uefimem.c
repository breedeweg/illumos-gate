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
 * Copyright 2025 Michael van der Westhuizen
 */

#include <sys/types.h>
#include <sys/bootinfo.h>
#include <sys/null.h>

#include "dboot.h"

struct efi_map_header *efi_map_header = NULL;

caddr_t _BootScratch;
caddr_t _BootScratchEnd;

struct memlist *pfreelistp = NULL; /* memory available to the dboot allocator */
struct memlist *pscratchlistp = NULL; /* loader scratch code/mem */
struct memlist *pinstalledp = NULL; /* all memory installed */
struct memlist *pmappablep = NULL;  /* usable memory */
struct memlist *pallocp = NULL;	    /* memory used by dboot */
struct memlist *piolistp = NULL;    /* I/O space */
struct memlist *pldriolistp = NULL; /* Loader I/O space */
struct memlist *pfwcodelistp = NULL; /* Runtime Services code */
struct memlist *pfwdatalistp = NULL; /* Runtime Services data */
struct memlist *prsvdlistp = NULL;   /* Reserved memory */

extern void init_memlists(void);
extern void init_memory(void);

/*
 * Clean and invalidate the data cache by address, to the point of coherency.
 *
 * dboot runs with the MMU and data cache off, so its loads and stores go
 * straight to memory.  A dirty line for memory it writes, left in a cache
 * by the firmware or the loader, can be written back later and overwrite
 * what dboot stored.  The set/way maintenance at entry only reaches the
 * CPU caches, not a system cache such as the Armada 7040's AP806
 * last-level cache, so clean and invalidate by address each area before
 * dboot first writes to it.  Cleaning first keeps any data that does
 * belong there.
 */
void
dboot_dcache_clean_inval(uintptr_t addr, size_t len)
{
	uint64_t ctr;
	uintptr_t line, end;

	__asm__ __volatile__("mrs %0, ctr_el0" : "=r" (ctr));
	line = 4ul << ((ctr >> 16) & 0xf);	/* DminLine, in words */

	end = addr + len;
	for (addr &= ~(line - 1); addr < end; addr += line)
		__asm__ __volatile__("dc civac, %0" : : "r" (addr) : "memory");
	__asm__ __volatile__("dsb sy" : : : "memory");
}

int
dboot_uefi_init_mem(caddr_t memmap, caddr_t scratch_addr, uint64_t scratch_size)
{
	/*
	 * The memlists and the heap live in the loader's scratch area: make
	 * sure no stale cache line can be written back over them.
	 */
	dboot_dcache_clean_inval((uintptr_t)scratch_addr, scratch_size);

	efi_map_header = (struct efi_map_header *)memmap;
	_BootScratch = scratch_addr;
	_BootScratchEnd = scratch_addr + scratch_size;

	init_memlists();
	init_memory();

	/* set the pointers */

	return (0);
}
