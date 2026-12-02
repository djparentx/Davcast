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

// DavCast: TEMPORARY diagnostics. Calls into slow C++ paths counted by caller (the return address, i.e. the
// generated code calling them). Enabled by DAVCAST_DIAG_CALLERS=1. Written to /opt/davcast/davcast_callers.log
// every 10 seconds.
namespace callerstats
{
enum Func {
	Read8SX32, Read16SX32, Read32, Read64, Write8, Write16, Write32, Write64,
	MmuDirectWrite8, MmuDirectWrite16, MmuDirectWrite32, MmuDirectWrite64,
	SqWriteMmuFast, SqwMmuNoEx, GetCodeByVAddr, MmuDynarecLookup, InterpreterFallback,
	GetBlockByCode,	// bm_GetBlock(void *): last_addr is 0
	CheckFail,		// rdv_BlockCheckFail: caller and last_addr are the guest pc of the block
	FuncCount
};

extern bool enabled;
// address: guest address of the access (0 when there is none)
void recordSlow(Func func, void *returnAddress, u32 address);
// Called by the diagnostics log writer about once per second
void periodicDump();

inline void record(Func func, void *returnAddress, u32 address)
{
	if (__builtin_expect(enabled, 0))
		recordSlow(func, returnAddress, address);
}
}

#define CALLER_STAT(func, address) callerstats::record(callerstats::func, __builtin_return_address(0), (address))
