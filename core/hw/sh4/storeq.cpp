/*
	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
*/
#include "sh4_if.h"
#include "sh4_mem.h"
#include "modules/mmu.h"
#include "hw/mem/caller_stats.h"
#include "ui/perf_counters.h"
#include <cstdlib>
#include "hw/pvr/pvr_mem.h"
#include "hw/pvr/ta.h"

static u32 CCN_QACR_TR[2];

template<bool mmu_on>
static void DYNACALL sqWrite(u32 dest, Sh4Context *ctx)
{
	u32 address;
	//Translate the SQ addresses as needed
	if (mmu_on)
	{
		mmu_TranslateSQW(dest, &address);
	}
	else
	{
		//sanity/optimisation check
		//verify(CCN_QACR_TR[0]==CCN_QACR_TR[1]);

		u32 QACR = CCN_QACR_TR[0];
		//QACR has already 0xE000_0000
		address = QACR + (dest & ~0x1f);
	}

	if (((address >> 26) & 7) != 4)//Area 4
	{
		const SQBuffer *sq = &ctx->sq_buffer[(dest >> 5) & 1];
		WriteMemBlock_nommu_sq(address, sq);
	}
	else
	{
		TAWriteSQ(address, ctx->sq_buffer);	// TODO pass the correct SQBuffer instead of letting TAWriteSQ deal with it
	}
}

// DavCast: sqWrite<true> without the C++ translation chain: the 4K pages of the last translations are memoized
// (pages of 4K or more only). A translation error writes nothing and returns false: the generated code then writes
// back its registers and calls do_sqw_mmu_no_ex, which translates again and raises the guest exception.
// DAVCAST_SQMEMO=0: only the first memo entry is used (one page)
static u32 sqMemoMask()
{
	static const u32 mask = [] {
		const char *env = getenv("DAVCAST_SQMEMO");
		return env != nullptr && env[0] == '0' ? 0u : MMU_SQ_MEMO_SIZE - 1;
	}();
	return mask;
}

bool DYNACALL sqWriteMmuFast(u32 dest, Sh4Context *ctx)
{
	CALLER_STAT(SqWriteMmuFast, dest);	// DavCast: TEMPORARY diagnostics
#ifdef FAST_MMU
	if (!mmu_enabled())
	{
		ctx->doSqWrite(dest, ctx);
		return true;
	}
	u32 address;
	const u32 vpn = dest >> 12;
	MmuSqMemo& memo = mmuSqMemo[vpn & sqMemoMask()];
	if (vpn == memo.vpn && CCN_PTEH.ASID == memo.asid)
	{
		address = memo.base | (dest & 0xFE0);
	}
	else
	{
		perf::onSqMemoMiss();	// DavCast: TEMPORARY diagnostics
		const TLB_Entry *entry;
		u32 paddr;
		if (mmu_full_lookup(dest, &entry, paddr) != MmuError::NONE)
			return false;
		address = paddr & ~31;
		if ((entry->Data.SZ1 | entry->Data.SZ0) != 0)
		{
			memo.vpn = vpn;
			memo.asid = CCN_PTEH.ASID;
			memo.base = address & ~0xFFFu;
		}
	}
	if (((address >> 26) & 7) != 4)
		WriteMemBlock_nommu_sq(address, &ctx->sq_buffer[(dest >> 5) & 1]);
	else
		TAWriteSQ(address, ctx->sq_buffer);
	return true;
#else
	ctx->doSqWrite(dest, ctx);
	return true;
#endif
}

//yes, this micro optimization makes a difference
static void DYNACALL sqWrite_nommu_area_3(u32 dest, Sh4Context *ctx)
{
	SQBuffer *pmem = (SQBuffer *)((u8 *)ctx + sizeof(Sh4Context) + 0x0C000000);
	pmem += (dest & (RAM_SIZE_MAX - 1)) >> 5;
	*pmem = ctx->sq_buffer[(dest >> 5) & 1];
}

static void DYNACALL sqWrite_nommu_area_3_nonvmem(u32 dest, Sh4Context *ctx)
{
	u8* pmem = &mem_b[0];

	memcpy((SQBuffer *)&pmem[dest & (RAM_MASK - 0x1F)], &ctx->sq_buffer[(dest >> 5) & 1], sizeof(SQBuffer));
}

void setSqwHandler()
{
	Sh4Context& ctx = p_sh4rcb->cntx;
	if (CCN_MMUCR.AT == 1)
	{
		ctx.doSqWrite = &sqWrite<true>;
	}
	else
	{
		u32 area = CCN_QACR0.Area;

		CCN_QACR_TR[0] = (area << 26) - 0xE0000000; //-0xE0000000 because 0xE0000000 is added on the translation again ...

		switch (area)
		{
		case 3:
			if (addrspace::virtmemEnabled())
				ctx.doSqWrite = &sqWrite_nommu_area_3;
			else
				ctx.doSqWrite = &sqWrite_nommu_area_3_nonvmem;
			break;

		case 4:
			ctx.doSqWrite = &ta_sqWrite;
			break;

		default:
			ctx.doSqWrite = &sqWrite<false>;
			break;
		}
	}
}
