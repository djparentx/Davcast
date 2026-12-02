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
};

struct Entry
{
	uintptr_t caller;	// return address
	uintptr_t stubLr;	// lr saved by a stub calling C code (Sh4RCB padding below the context), see StubLrOffset
	u32 func;
	u32 used;
	u64 count;
	u64 prev;
};
static constexpr u32 TableSize = 8192;	// power of 2
static Entry table[TableSize];
static u64 overflow;

void recordSlow(Func func, void *returnAddress)
{
	const uintptr_t ra = (uintptr_t)returnAddress;
	const uintptr_t stubLr = p_sh4rcb != nullptr ? *(const uintptr_t *)((const u8 *)&p_sh4rcb->cntx - 8) : 0;
	u32 h = (u32)((ra >> 2) ^ (stubLr >> 2) * 0x9E3779B1u ^ (u32)func * 0x85EBCA6Bu) & (TableSize - 1);
	for (u32 probe = 0; probe < 16; probe++, h = (h + 1) & (TableSize - 1))
	{
		Entry& e = table[h];
		if (e.used == 0)
		{
			e.caller = ra;
			e.stubLr = stubLr;
			e.func = func;
			e.used = 1;
			e.count = 1;
			return;
		}
		if (e.caller == ra && e.stubLr == stubLr && e.func == (u32)func)
		{
			e.count++;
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
	fprintf(f, "# calls per second over the last %.1f s, top 200. stub_lr: lr saved by a stub calling C code (meaningful\n"
			"# when caller is inside a stub region of the block map)\n", sec);
	fprintf(f, "%-22s %18s %18s %10s %12s\n", "function", "caller", "stub_lr", "calls/s", "total");
	const size_t n = std::min<size_t>(lines.size(), 200);
	for (size_t i = 0; i < n; i++)
	{
		const Entry& e = *lines[i].e;
		fprintf(f, "%-22s %018llx %018llx %10.0f %12llu\n", funcNames[e.func], (unsigned long long)e.caller,
				(unsigned long long)e.stubLr, lines[i].delta / sec, (unsigned long long)e.count);
	}
	fprintf(f, "# table overflow: %llu calls not counted\n", (unsigned long long)overflow);
	fclose(f);
}
}
