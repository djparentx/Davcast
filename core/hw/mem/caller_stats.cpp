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
#include "caller_stats.h"
#include "hw/sh4/sh4_if.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <string>
#include <cstring>
#include <dlfcn.h>

namespace callerstats
{
static bool readEnabled()
{
	const char *env = getenv("DAVCAST_DIAG_CALLERS");
	return env != nullptr && env[0] == '1';
}
bool enabled = readEnabled();

static const char * const funcNames[FuncCount] = {
	"read8SX32", "read16SX32", "read32", "read64", "write8", "write16", "write32", "write64",
	"mmuDirectWrite8", "mmuDirectWrite16", "mmuDirectWrite32", "mmuDirectWrite64",
	"sqWriteMmuFast", "do_sqw_mmu_no_ex", "bm_GetCodeByVAddr", "mmuDynarecLookup", "interpreter_fallback",
	"bm_GetBlock(code)", "block_check_fail",
};

// "file+0xoffset" for a caller inside a loaded binary (C++ code), "-" for generated code
static std::string whereIs(uintptr_t addr, Func func)
{
	if (func == CheckFail)
		return "guest_pc";
	Dl_info info;
	if (dladdr((void *)addr, &info) == 0 || info.dli_fname == nullptr)
		return "-";
	const char *name = strrchr(info.dli_fname, '/');
	char buf[256];
	snprintf(buf, sizeof(buf), "%s+0x%llx", name != nullptr ? name + 1 : info.dli_fname,
			(unsigned long long)(addr - (uintptr_t)info.dli_fbase));
	return buf;
}

struct Entry
{
	uintptr_t caller;	// return address
	u32 func;
	u32 used;
	u32 lastAddr;		// guest address of the last access
	u64 count;
	u64 prev;
};
static constexpr u32 TableSize = 32768;	// power of 2
static Entry table[TableSize];
static u64 overflow;

void recordSlow(Func func, void *returnAddress, u32 address)
{
	const uintptr_t ra = (uintptr_t)returnAddress;
	u32 h = (u32)(((ra >> 2) * 0x9E3779B1u) ^ (u32)func * 0x85EBCA6Bu) & (TableSize - 1);
	for (u32 probe = 0; probe < 32; probe++, h = (h + 1) & (TableSize - 1))
	{
		Entry& e = table[h];
		if (e.used == 0)
		{
			e.caller = ra;
			e.func = func;
			e.used = 1;
			e.count = 1;
			e.lastAddr = address;
			return;
		}
		if (e.caller == ra && e.func == (u32)func)
		{
			e.count++;
			e.lastAddr = address;
			return;
		}
	}
	overflow++;
}

void periodicDump()
{
	if (!enabled)
		return;
	using Clock = std::chrono::steady_clock;
	static Clock::time_point last = Clock::now();
	const Clock::time_point now = Clock::now();
	const double sec = std::chrono::duration<double>(now - last).count();
	if (sec < 10.0)
		return;
	last = now;
	struct Line { const Entry *e; u64 delta; };
	std::vector<Line> lines;
	for (Entry& e : table)
	{
		if (e.used == 0)
			continue;
		const u64 count = e.count;
		if (count > e.prev)
			lines.push_back({ &e, count - e.prev });
		e.prev = count;
	}
	std::sort(lines.begin(), lines.end(), [](const Line& a, const Line& b) { return a.delta > b.delta; });
	FILE *f = fopen("/opt/davcast/davcast_callers.log", "w");
	if (f == nullptr)
		return;
	fprintf(f, "# calls per second over the last %.1f s, top 400. last_addr: guest address of the last access from\n"
			"# that caller (bm_GetCodeByVAddr: pc, interpreter_fallback: opcode). where: binary+offset of a C++ caller,\n"
			"# - for generated code. block_check_fail: caller is the guest pc of the block\n", sec);
	fprintf(f, "%-22s %18s %9s %10s %12s  %s\n", "function", "caller", "last_addr", "calls/s", "total", "where");
	const size_t n = std::min<size_t>(lines.size(), 400);
	for (size_t i = 0; i < n; i++)
	{
		const Entry& e = *lines[i].e;
		fprintf(f, "%-22s %018llx  %08x %10.0f %12llu  %s\n", funcNames[e.func], (unsigned long long)e.caller,
				e.lastAddr, lines[i].delta / sec, (unsigned long long)e.count, whereIs(e.caller, (Func)e.func).c_str());
	}
	fprintf(f, "# table overflow: %llu calls not counted\n", (unsigned long long)overflow);
	fclose(f);
}
}
