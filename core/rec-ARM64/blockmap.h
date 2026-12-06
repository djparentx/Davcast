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

struct RuntimeBlockInfo;

// TEMPORARY diagnostics, remove after optimization.
// DAVCAST_DIAG_BLOCKMAP=1 writes one line per compiled SH4 block to /opt/davcast/davcast_blocks.map
// DAVCAST_DIAG_BLOCKDUMP=1 also writes each block's SHIL ops and host code to /opt/davcast/davcast_blocks.dump
namespace blockmap
{
// Totals over every block compiled so far (emulation thread). slowBytes: host bytes at and after mmuSlowStart
struct CodeStats
{
	u64 blocks = 0;
	u64 hostBytes = 0;
	u64 guestOps = 0;
	u64 slowBytes = 0;
};
const CodeStats& codeStats();

#ifndef LIBRETRO
// Called after the main loop has been (re)generated: everything compiled before is gone
void onMainloop(const void *start, const void *end);
// Called after a block has been compiled. slowMemOps: memory accesses compiled to the C++ path
void onBlock(const RuntimeBlockInfo *block, const void *rxCode, u32 slowMemOps);
// Called while the main loop is generated: start of a named group of stubs (it ends where the next one starts)
void onStubRegion(const char *name, const void *start);
// On-chip RAM access site: addr is the full sh4 address (kind "imm") or the 29-bit address of the first fault (kind "fault")
void onOcrSite(const char *kind, u32 addr, u32 size, bool write);
// Code cache reset by compilePC(): pc being compiled, free space left, reason ("space" or "pc")
void onCacheReset(u32 pc, u32 freeKb, const char *reason);
// On-chip RAM page not mapped into the fast memory area (29-bit address of the fault, reason)
void onOcrNoMap(u32 addr29, const char *reason);
// CCN_CCR written (value as written by the guest)
void onCcrWrite(u32 value);
// Called about once per second: the map is written to disk then (not after every line)
void periodicFlush();
#else
inline void onMainloop(const void *, const void *) {}
inline void onBlock(const RuntimeBlockInfo *, const void *, u32) {}
inline void onStubRegion(const char *, const void *) {}
inline void onOcrSite(const char *, u32, u32, bool) {}
inline void onCacheReset(u32, u32, const char *) {}
inline void onOcrNoMap(u32, const char *) {}
inline void onCcrWrite(u32) {}
inline void periodicFlush() {}
#endif
}
