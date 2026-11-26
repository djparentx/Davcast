/*
	This file is part of DavCast, based on Flycast.

    DavCast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    DavCast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with DavCast.  If not, see <https://www.gnu.org/licenses/>.
*/
#pragma once
#include "types.h"

// TEMPORARY diagnostics, remove after optimization.
// MMU translation counters. Written by the emulation thread only (plain increments,
// no atomics), read racily by the render thread once per second for davcast_diag.log.
#ifndef LIBRETRO
struct MmuStats
{
	u64 bmv;		// bm_GetCodeByVAddr calls with the MMU on (one per block dispatch)
	u64 itr;		// instruction translations that reached mmu_full_lookup
	u64 dtr;		// data translations that reached mmu_full_lookup
	u64 sq;			// store queue translations
	u64 lruHit;		// mmu_full_lookup answered by the single LRU entry
	u64 lruMiss;	// mmu_full_lookup LRU entry missed
	u64 hashCalls;	// find_entry_by_page_size calls
	u64 chain;		// hash bucket chain nodes visited
	u64 h4k;		// hash hits, 4K pages
	u64 h64k;		// hash hits, 64K pages
	u64 h1m;		// hash hits, 1M pages
	u64 wince;		// resolved by the WinCE hack
	u64 miss;		// TLB misses
};
extern MmuStats mmuStats;
#define MMU_STAT(field) (++mmuStats.field)
#else
#define MMU_STAT(field) ((void)0)
#endif
