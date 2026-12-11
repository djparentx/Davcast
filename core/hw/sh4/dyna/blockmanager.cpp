/*
	Tiny cute block manager. Doesn't keep block graphs or anything fancy ...
	Its based on a simple hashed-lists idea
*/

#include <algorithm>
#include <set>
#include <map>
#include <unordered_map>
#include <cstdlib>
#include <cstring>
#include "blockmanager.h"
#include "hw/sh4/modules/mmuwin.h"
#include "ngen.h"
#include "hw/mem/caller_stats.h"

#include "hw/sh4/sh4_core.h"
#include "hw/sh4/sh4_mmr.h"
#include "hw/sh4/sh4_interrupts.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_opcode_list.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/modules/mmu.h"
#include "hw/sh4/modules/mmu_stats.h"
#include "oslib/virtmem.h"

#if defined(__unix__) && defined(DYNA_OPROF)
#include <opagent.h>
op_agent_t          oprofHandle;
#endif

#if FEAT_SHREC != DYNAREC_NONE


typedef std::vector<RuntimeBlockInfoPtr> bm_List;
typedef std::set<RuntimeBlockInfoPtr> bm_Set;
typedef std::map<void*, RuntimeBlockInfoPtr> bm_Map;

static bm_Set all_temp_blocks;
static bm_List del_blocks;

static u32 pageCount;
bool *unprotected_pages;
static std::set<RuntimeBlockInfo*> *blocks_per_page;

static bm_Map blkmap;

// DavCast: switches, on unless set to 0
static bool envOn(const char *name)
{
	const char *env = getenv(name);
	return env == nullptr || env[0] != '0';
}

bool bm_BlockCacheEnabled()
{
	static const bool value = envOn("DAVCAST_BLOCKCACHE");
	return value;
}

// DavCast: recent bm_GetBlock(guest address) results, so repeated lookups don't search blkmap. An entry is used only
// if its block hasn't been discarded and is still the block the FPCB points to.
constexpr u32 ADDR_CACHE_SIZE = 8192;
static RuntimeBlockInfoPtr addrCache[ADDR_CACHE_SIZE];

// DavCast: re-protection of code pages. A write to a protected page unprotects it for good (until a cache reset),
// and every block compiled there afterwards compares its guest code on each entry. Pages written to are protected
// again after a delay: their checked blocks are discarded and compile as write protected. A page that is written
// again waits twice as long, up to REPROTECT_MAX_DELAY. Pages with self-modifying (temp) blocks are left alone.
// DAVCAST_REPROTECT=0: off
struct PageRetry
{
	u32 due;		// pageSeconds value to try at
	u8 delay;		// seconds, 0: never written
	bool retried;	// has been protected again
};
static std::vector<PageRetry> pageRetry;
static u32 pageSeconds;
constexpr u32 REPROTECT_FIRST_DELAY = 4;
constexpr u32 REPROTECT_MAX_DELAY = 64;
constexpr u32 REPROTECT_MAX_PAGES = 8;	// per second, limits the recompiling

static bool reprotectEnabled()
{
	static const bool value = envOn("DAVCAST_REPROTECT");
	return value;
}
// Stats
u32 protected_blocks;
u32 unprotected_blocks;

#define FPCA(x) ((DynarecCodeEntryPtr&)p_sh4rcb->fpcb[(x>>1)&FPCB_MASK])

// addr must be a physical address
// This returns an executable address
static DynarecCodeEntryPtr DYNACALL bm_GetCode(u32 addr)
{
	DynarecCodeEntryPtr rv = FPCA(addr);

	return rv;
}

// addr must be a virtual address
// This returns an executable address
#ifndef LIBRETRO
MmuStats mmuStats;	// TEMPORARY diagnostics
#endif

DynarecCodeEntryPtr DYNACALL bm_GetCodeByVAddr(u32 addr)
{
	CALLER_STAT(GetCodeByVAddr, addr);	// DavCast: TEMPORARY diagnostics
	if (!mmu_enabled())
		return bm_GetCode(addr);
	MMU_STAT(bmv);

	if (addr & 1)
	{
		switch (addr)
		{
#ifdef USE_WINCE_HACK
		case 0xfffffde7: // GetTickCount
			// This should make this syscall faster
			Sh4cntx.r[0] = sh4_sched_now64() * 1000 / SH4_MAIN_CLOCK;
			Sh4cntx.pc = Sh4cntx.pr;
			Sh4cntx.cycle_counter -= 100;
			break;

		case 0xfffffd05: // QueryPerformanceCounter(u64 *)
			{
				bool isRam;
				u64 *ptr;
				u32 paddr;
				if (rdv_writeMemImmediate(Sh4cntx.r[4], sizeof(u64), (void*&)ptr, isRam, paddr) && isRam)
				{
					*ptr = sh4_sched_now64() >> 4;
					Sh4cntx.r[0] = 1;
					Sh4cntx.pc = Sh4cntx.pr;
					Sh4cntx.cycle_counter -= 100;
				}
				else
				{
					Do_Exception(addr, Sh4Ex_AddressErrorRead);
				}
			}
			break;
		case 0xfffffded: // GetProcAddressW
			{
				// Intercept the dricas authentication function and replace it with a stub (Hundred Swords, Rune Jade)
				static constexpr u16 Function[] = { 'U', 'A', '_', 'Q', 'u', 'e', 'r', 'y', 'D', '\0' };
				bool success = false;
				u32 vaddr = Sh4cntx.r[5];
				if ((vaddr & 0xffff0000) != 0) // not an ordinal
				{
					u32 pa = 0;
					for (unsigned i = 0; ; i++)
					{
						if (pa == 0 && mmu_full_lookup(vaddr, nullptr, pa) != MmuError::NONE)
							break;
						u16 c = ReadMem16_nommu(pa);
						if (c != Function[i])
							break;
						if (c == 0) {
							success = true;
							break;
						}
						vaddr += 2;
						if ((vaddr & 0xfff) == 0)
							pa = 0;
						else
							pa += 2;
					}
				}
				if (success)
				{
					INFO_LOG(DYNAREC, "GetProcAddressW('UA_QueryD') intercepted");
					Sh4cntx.r[0] = 0xffff0001;
					Sh4cntx.pc = Sh4cntx.pr;
				}
				else {
					Do_Exception(addr, Sh4Ex_AddressErrorRead);
				}
			}
			break;
		case 0xffff0001:	// UA_QueryD stub
			DEBUG_LOG(DYNAREC, "UA_QueryD called");
			Sh4cntx.r[0] = 0;
			Sh4cntx.pc = Sh4cntx.pr;
			break;
#endif

		default:
			Do_Exception(addr, Sh4Ex_AddressErrorRead);
			break;
		}
		addr = Sh4cntx.pc;
	}

	u32 paddr;
	MmuError rv = mmu_instruction_translation(addr, paddr);
	if (rv != MmuError::NONE)
	{
		DoMMUException(addr, rv, MMU_TT_IREAD);
		mmu_instruction_translation(Sh4cntx.pc, paddr);
	}

	return bm_GetCode(paddr);
}

// addr must be a physical address
// This returns an executable address
RuntimeBlockInfoPtr DYNACALL bm_GetBlock(u32 addr)
{
	DynarecCodeEntryPtr cde = bm_GetCode(addr);  // Returns RX ptr

	if (cde == ngen_FailedToFindBlock)
		return NULL;
	if (!bm_BlockCacheEnabled())
		return bm_GetBlock((void*)cde);  // Returns RX pointer

	RuntimeBlockInfoPtr& cached = addrCache[(addr >> 1) & (ADDR_CACHE_SIZE - 1)];
	if (cached != nullptr && !cached->discarded && (void *)CC_RW2RX((void *)cached->code) == (void *)cde)
		return cached;
	RuntimeBlockInfoPtr block = bm_GetBlock((void*)cde);
	if (block != nullptr)
		cached = block;
	return block;
}

// This takes a RX address and returns the info block ptr (RW space)
RuntimeBlockInfoPtr bm_GetBlock(void* dynarec_code)
{
	CALLER_STAT(GetBlockByCode, 0);	// DavCast: TEMPORARY diagnostics
	if (blkmap.empty())
		return NULL;

	void *dynarecrw = CC_RX2RW(dynarec_code);
	// Returns a block who's code addr is bigger than dynarec_code (or end)
	auto iter = blkmap.upper_bound(dynarecrw);
	if (iter == blkmap.begin())
		return NULL;
	iter--;  // Need to go back to find the potential candidate

	// However it might be out of bounds, check for that
	if (!iter->second->containsCode(dynarecrw))
		return NULL;

	return iter->second;
}

static void bm_CleanupDeletedBlocks()
{
	del_blocks.clear();
}

// Takes RX pointer and returns a RW pointer
RuntimeBlockInfoPtr bm_GetStaleBlock(void* dynarec_code)
{
	void *dynarecrw = CC_RX2RW(dynarec_code);
	if (del_blocks.empty())
		return NULL;
	// Start from the end to get the youngest one
	auto it = del_blocks.end();
	do
	{
		--it;
		if ((*it)->containsCode(dynarecrw))
			return *it;
	} while (it != del_blocks.begin());

	return NULL;
}

void bm_AddBlock(RuntimeBlockInfo* blk)
{
	RuntimeBlockInfoPtr block(blk);
	if (block->temp_block)
		all_temp_blocks.insert(block);
	auto iter = blkmap.find((void*)blk->code);
	if (iter != blkmap.end()) {
		ERROR_LOG(DYNAREC, "DUP: %08X %p %08X %p", iter->second->addr, iter->second->code, block->addr, block->code);
		die("Duplicated block");
	}
	blkmap[(void*)block->code] = block;

	verify((void*)bm_GetCode(block->addr) == (void*)ngen_FailedToFindBlock);
	FPCA(block->addr) = (DynarecCodeEntryPtr)CC_RW2RX(block->code);

	// DavCast TEMPORARY diagnostics: DAVCAST_JITMAP=1 logs every compiled block (host rx address, size, sh4 addresses)
	// to /opt/davcast/davcast_jitmap.log, to map perf samples in the code cache back to sh4 blocks
	static FILE *jitMap = [] {
		const char *env = getenv("DAVCAST_JITMAP");
		FILE *f = env != nullptr && env[0] == '1' ? fopen("/opt/davcast/davcast_jitmap.log", "w") : nullptr;
		if (f != nullptr)
			fprintf(f, "%-16s %6s %8s %8s\n", "rx", "size", "addr", "vaddr");
		return f;
	}();
	if (jitMap != nullptr)
	{
		fprintf(jitMap, "%016lx %6u %08X %08X\n", (unsigned long)(uintptr_t)CC_RW2RX(block->code), block->host_code_size, block->addr, block->vaddr);
		fflush(jitMap);
	}

#ifdef DYNA_OPROF
	if (oprofHandle)
	{
		char fname[512];

		snprintf(fname, sizeof(fname), "sh4:%08X,c:%d,s:%d,h:%d", block->addr, block->guest_cycles, block->guest_opcodes, block->host_opcodes);

		if (op_write_native_code(oprofHandle, fname, (uint64_t)block->code, (void*)block->code, block->host_code_size) != 0)
		{
			INFO_LOG(DYNAREC, "op_write_native_code error");
		}
	}
#endif

}

void bm_DiscardBlock(RuntimeBlockInfo* block)
{
	// Remove from block map
	auto it = blkmap.find((void*)block->code);
	verify(it != blkmap.end());
	RuntimeBlockInfoPtr block_ptr = it->second;

	blkmap.erase(it);

	block_ptr->pNextBlock = NULL;
	block_ptr->pBranchBlock = NULL;
	block_ptr->Relink();

	// Remove from jump table
	verify((void*)bm_GetCode(block_ptr->addr) == CC_RW2RX((void*)block_ptr->code));
	FPCA(block_ptr->addr) = ngen_FailedToFindBlock;

	if (block_ptr->temp_block)
		all_temp_blocks.erase(block_ptr);

	del_blocks.push_back(block_ptr);
	block_ptr->Discard();
}

// DavCast: blocks that were linked with the MMU on
static std::vector<RuntimeBlockInfoPtr> mmu_linked_blocks;

// DAVCAST_LIVEFAST=0: search blkmap. Every path that takes a block out of blkmap sets discarded.
static bool bm_IsLive(const RuntimeBlockInfoPtr& block)
{
	static const bool fast = envOn("DAVCAST_LIVEFAST");
	if (fast)
		return !block->discarded;
	auto it = blkmap.find((void *)block->code);
	return it != blkmap.end() && it->second == block;
}

// Blocks stay in the list while linked (links survive TLB changes): removed or unlinked blocks are dropped
// when the list has doubled since it was last compacted
static size_t mmuLinkedCompactAt = 4096;

void bm_MmuLinked(const RuntimeBlockInfoPtr& block)
{
	if (block->mmuInLinkedList)
		return;
	if (mmu_linked_blocks.size() >= mmuLinkedCompactAt)
	{
		mmu_linked_blocks.erase(std::remove_if(mmu_linked_blocks.begin(), mmu_linked_blocks.end(), [](const RuntimeBlockInfoPtr& b) {
			if (bm_IsLive(b) && (b->pBranchBlock != nullptr || b->pNextBlock != nullptr))
				return false;
			b->mmuInLinkedList = false;
			return true;
		}), mmu_linked_blocks.end());
		mmuLinkedCompactAt = std::max<size_t>(4096, mmu_linked_blocks.size() * 2);
	}
	block->mmuInLinkedList = true;
	mmu_linked_blocks.push_back(block);
}

void bm_MmuUnlinkBlock(const RuntimeBlockInfoPtr& block)
{
	if (block->pBranchBlock == nullptr && block->pNextBlock == nullptr)
		return;
	if (block->pBranchBlock != nullptr)
		block->pBranchBlock->RemRef(block);
	if (block->pNextBlock != nullptr && block->pNextBlock != block->pBranchBlock)
		block->pNextBlock->RemRef(block);
	block->pBranchBlock = nullptr;
	block->pNextBlock = nullptr;
	block->relink_data = 0;
	block->Relink();
}

void bm_MmuUnlinkAll()
{
	if (mmu_linked_blocks.empty())
		return;
	std::vector<RuntimeBlockInfoPtr> blocks;
	blocks.swap(mmu_linked_blocks);
	mmuLinkedCompactAt = 4096;
	for (const RuntimeBlockInfoPtr& block : blocks)
	{
		block->mmuInLinkedList = false;
		if (!bm_IsLive(block) || (block->pBranchBlock == nullptr && block->pNextBlock == nullptr))
			continue;
		if (block->pBranchBlock != nullptr)
			block->pBranchBlock->RemRef(block);
		if (block->pNextBlock != nullptr && block->pNextBlock != block->pBranchBlock)
			block->pNextBlock->RemRef(block);
		block->pBranchBlock = nullptr;
		block->pNextBlock = nullptr;
		block->relink_data = 0;
		block->Relink();
	}
}

u32 dynCounters[DcCount];

// DavCast: MMU link tag. The epoch uses 24 bits: when it wraps every link is dropped so old tags can't match again
u32 mmuLinkTag;
static u32 mmuLinkEpoch;

void mmuLinkTagUpdate()
{
	mmuLinkTag = (CCN_PTEH.ASID & 0xff) | (mmuLinkEpoch << 8);
}

void mmuLinkTlbChanged()
{
	dynCounters[DcEpoch]++;	// DavCast: TEMPORARY diagnostics
	mmuLinkEpoch = (mmuLinkEpoch + 1) & 0xffffff;
	if (mmuLinkEpoch == 0)
		bm_MmuUnlinkAll();
	mmuLinkTagUpdate();
}

// DavCast: self-modifying code cache (MMU only). Keeps the compiled variants of temp blocks that failed
// their code check, so code that switches back to an earlier version is not compiled again.
// A variant is reused only if the guest code at its address is byte for byte the same as when it was
// compiled, at the same vaddr and FPU mode. Temp blocks keep their own code check, so a stale variant
// would still fail safely. Variants live in the temp code buffer: the cache is emptied with it.
namespace smccache
{
constexpr size_t MaxVariants = 8;		// per physical address
constexpr size_t MaxAddresses = 4096;

struct Variant
{
	RuntimeBlockInfoPtr block;
	std::vector<u8> code;	// guest code bytes the block was compiled from
};
static std::unordered_map<u32, std::vector<Variant>> variants;	// key: block physical address
static size_t variantCount;
static void clear()
{
	variants.clear();
	variantCount = 0;
}

static bool sameFpuMode(const fpscr_t& a, const fpscr_t& b)
{
	return a.PR == b.PR && a.SZ == b.SZ && (a.RM == 1) == (b.RM == 1);
}
}	// namespace smccache

void bm_SmcCacheAdd(RuntimeBlockInfo *blk)
{
	using namespace smccache;
	if (!blk->temp_block || blk->read_only || blk->sh4_code_size == 0)
		return;
	const u8 *ptr = GetMemPtr(blk->addr, blk->sh4_code_size);
	if (ptr == nullptr)
		return;
	auto it = blkmap.find((void *)blk->code);
	if (it == blkmap.end())
		return;
	if (variants.size() >= MaxAddresses && variants.find(blk->addr) == variants.end())
		clear();
	std::vector<Variant>& list = variants[blk->addr];
	if (list.size() >= MaxVariants)
	{
		list.pop_back();	// least recently used
		variantCount--;
	}
	list.insert(list.begin(), Variant{ it->second, std::vector<u8>(ptr, ptr + blk->sh4_code_size) });
	variantCount++;
}

// Looks for a cached variant of the code at paddr / vaddr and puts it back in the block map.
// Returns its RX entry point, or nullptr.
DynarecCodeEntryPtr bm_SmcCacheInstall(u32 paddr, u32 vaddr, fpscr_t fpscr)
{
	using namespace smccache;
	auto it = variants.find(paddr);
	if (it == variants.end())
		return nullptr;
	if (bm_GetCode(paddr) != ngen_FailedToFindBlock)
		return nullptr;
	std::vector<Variant>& list = it->second;
	for (size_t i = 0; i < list.size(); i++)
	{
		Variant& v = list[i];
		const RuntimeBlockInfoPtr& block = v.block;
		if (block->vaddr != vaddr || !sameFpuMode(block->fpu_cfg, fpscr))
			continue;
		const u8 *ptr = GetMemPtr(paddr, (u32)v.code.size());
		if (ptr == nullptr || memcmp(ptr, v.code.data(), v.code.size()) != 0)
			continue;
		if (blkmap.find((void *)block->code) != blkmap.end())
			return nullptr;
		blkmap[(void *)block->code] = block;
		block->discarded = false;
		all_temp_blocks.insert(block);
		FPCA(paddr) = (DynarecCodeEntryPtr)CC_RW2RX(block->code);
		if (i != 0)
			std::rotate(list.begin(), list.begin() + i, list.begin() + i + 1);	// most recently used first
		return (DynarecCodeEntryPtr)CC_RW2RX(list[0].block->code);
	}
	return nullptr;
}

static u32 pageIndex(u32 addr) {
	return (addr & RAM_MASK) / PAGE_SIZE;
}

// blocks that SetProtectedFlags could protect, if none of their pages had been written to
static bool isCheckedRamBlock(const RuntimeBlockInfo& block)
{
	return !block.read_only && block.sh4_code_size != 0 && IsOnRam(block.addr) && (block.addr & 0x1FFF0000) != 0x0c000000;
}

template<typename F>
static void forEachPage(const RuntimeBlockInfo& block, F f)
{
	for (u32 addr = block.addr & ~PAGE_MASK; addr < block.addr + block.sh4_code_size; addr += PAGE_SIZE)
		f(pageIndex(addr));
}

// Runs between blocks on the emulation thread. A discarded block that is still running stays in memory (del_blocks)
// and finishes, as when a write fault discards it.
static void bm_ReprotectPages()
{
	pageSeconds++;
	if (!reprotectEnabled() || pageRetry.empty())
		return;
	enum : u8 { NotDue, Due, HasChecked, SelfModifying, Chosen };
	static std::vector<u8> state;
	state.assign(pageCount, NotDue);
	bool any = false;
	for (u32 page = 0; page < pageCount; page++)
		if (unprotected_pages[page] && pageRetry[page].delay != 0 && pageSeconds >= pageRetry[page].due)
		{
			state[page] = Due;
			any = true;
		}
	if (!any)
		return;
	for (const auto& [_, block] : blkmap)
	{
		if (!block->temp_block && !isCheckedRamBlock(*block))
			continue;
		const bool temp = block->temp_block;
		forEachPage(*block, [temp](u32 page) {
			if (temp && state[page] != NotDue)
				state[page] = SelfModifying;
			else if (!temp && state[page] == Due)
				state[page] = HasChecked;
		});
	}
	u32 chosen = 0;
	for (u32 page = 0; page < pageCount; page++)
	{
		if (state[page] == SelfModifying)
			pageRetry[page].due = pageSeconds + REPROTECT_MAX_DELAY;
		else if (state[page] == Due || (state[page] == HasChecked && chosen < REPROTECT_MAX_PAGES))
		{
			if (state[page] == HasChecked)
			{
				state[page] = Chosen;
				chosen++;
				dynCounters[DcReprot]++;	// DavCast: TEMPORARY diagnostics
			}
			// the first block compiled on the page locks it again (SetProtectedFlags)
			unprotected_pages[page] = false;
			pageRetry[page].retried = true;
		}
	}
	if (chosen == 0)
		return;
	std::vector<RuntimeBlockInfoPtr> discard;
	for (const auto& [_, block] : blkmap)
	{
		if (block->temp_block || !isCheckedRamBlock(*block))
			continue;
		bool onChosen = false;
		forEachPage(*block, [&onChosen](u32 page) { onChosen |= state[page] == Chosen; });
		if (onChosen)
			discard.push_back(block);
	}
	for (const RuntimeBlockInfoPtr& block : discard)
		bm_DiscardBlock(block.get());
	dynCounters[DcReprotBlk] += (u32)discard.size();	// DavCast: TEMPORARY diagnostics
}

void bm_Periodical_1s()
{
	bm_CleanupDeletedBlocks();
	// DavCast: after the cleanup, so the blocks discarded here stay in del_blocks for a second
	bm_ReprotectPages();
	// DavCast: drop entries for blocks that no longer exist
	mmu_linked_blocks.erase(std::remove_if(mmu_linked_blocks.begin(), mmu_linked_blocks.end(),
			[](const RuntimeBlockInfoPtr& b) { return !bm_IsLive(b); }), mmu_linked_blocks.end());
}

void bm_vmem_pagefill(void** ptr, u32 size_bytes)
{
	for (size_t i = 0; i < size_bytes / sizeof(ptr[0]); i++)
	{
		ptr[i]=(void*)ngen_FailedToFindBlock;
	}
}

void bm_Reset()
{
	bm_CleanupDeletedBlocks();
	protected_blocks = 0;
	unprotected_blocks = 0;

#ifndef __SWITCH__
	if (addrspace::virtmemEnabled())
	{
		// Windows cannot lock/unlock a region spanning more than one VirtualAlloc or MapViewOfFile
		// so we have to unlock each region individually
		if (settings.platform.ram_size == 16_MB)
		{
			virtmem::region_unlock(addrspace::ram_base + 0x0C000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0D000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0E000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0F000000, RAM_SIZE);
		}
		else
		{
			virtmem::region_unlock(addrspace::ram_base + 0x0C000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0E000000, RAM_SIZE);
		}
	}
	else
#endif
	{
		virtmem::region_unlock(&mem_b[0], RAM_SIZE);
	}
}

void bm_LockPage(u32 addr, u32 size)
{
	addr = addr & (RAM_MASK - PAGE_MASK);
	if (addrspace::virtmemEnabled())
		virtmem::region_lock(addrspace::ram_base + 0x0C000000 + addr, size);
	else
		virtmem::region_lock(&mem_b[addr], size);
	// DavCast: direct MMU windows map the same pages
	mmuwin::onRamLock(addr, size);
}

// DavCast: main RAM page (offset) holds protected (read_only) blocks
bool bm_PageHasProtectedBlocks(u32 addr)
{
	return !blocks_per_page[(addr & RAM_MASK) / PAGE_SIZE].empty();
}

void bm_UnlockPage(u32 addr, u32 size)
{
	addr = addr & (RAM_MASK - PAGE_MASK);
	if (addrspace::virtmemEnabled())
		virtmem::region_unlock(addrspace::ram_base + 0x0C000000 + addr, size);
	else
		virtmem::region_unlock(&mem_b[addr], size);
}

void bm_ResetCache()
{
	smccache::clear();
	// DavCast: with the CPU stopped (savestate load) reset() rebuilds the main loop at the start of the code
	// buffer right away, over the old blocks. Relinking them after that wrote their exits into the new main
	// loop when it's longer than the old one (MMU on after a BIOS boot). Only relink when the old code can still
	// be running: then reset() only stops the CPU and the main loop is rebuilt later.
	const bool cpuRunning = Sh4cntx.CpuRunning != 0;
	sh4Dynarec->reset();
	addrspace::bm_reset();

	for (const auto& it : blkmap)
	{
		RuntimeBlockInfoPtr block = it.second;
		block->relink_data = 0;
		block->pNextBlock = NULL;
		block->pBranchBlock = NULL;
		// needed for the transition to full mmu. Could perhaps limit it to the current block.
		if (cpuRunning)
			block->Relink();
		// Avoid circular references
		block->Discard();
		del_blocks.push_back(block);
	}

	blkmap.clear();
	for (RuntimeBlockInfoPtr& cached : addrCache)
		cached.reset();
	// blkmap includes temp blocks as well
	for (const RuntimeBlockInfoPtr& block : mmu_linked_blocks)
		block->mmuInLinkedList = false;
	mmu_linked_blocks.clear();
	mmuLinkedCompactAt = 4096;
	mmuLinkTagUpdate();
	all_temp_blocks.clear();

	for (size_t i = 0; i < pageCount; i++)
		blocks_per_page[i].clear();

	memset(unprotected_pages, 0, pageCount);

#ifdef DYNA_OPROF
	if (oprofHandle)
	{
		for (int i=0;i<del_blocks.size();i++)
		{
			if (op_unload_native_code(oprofHandle, (uint64_t)del_blocks[i]->code) != 0)
			{
				INFO_LOG(DYNAREC, "op_unload_native_code error");
			}
		}
	}
#endif
}

void bm_ResetTempCache(bool full)
{
	smccache::clear();
	if (!full)
	{
		for (const auto& block : all_temp_blocks)
		{
			block->discarded = true;
			FPCA(block->addr) = ngen_FailedToFindBlock;
			blkmap.erase((void*)block->code);
		}
	}
	del_blocks.insert(del_blocks.begin(),all_temp_blocks.begin(),all_temp_blocks.end());
	all_temp_blocks.clear();
}

void bm_Init()
{
	pageCount = RAM_SIZE_MAX / PAGE_SIZE;
	unprotected_pages = new bool[pageCount];
	memset(unprotected_pages, 0, pageCount);
	pageRetry.assign(pageCount, {});
	blocks_per_page = new std::set<RuntimeBlockInfo*>[pageCount];

#ifdef DYNA_OPROF
	oprofHandle=op_open_agent();
	if (oprofHandle==0)
		INFO_LOG(DYNAREC, "bm: Failed to open oprofile");
	else
		INFO_LOG(DYNAREC, "bm: Oprofile integration enabled !");
#endif
}

void bm_Term()
{
#ifdef DYNA_OPROF
	if (oprofHandle) op_close_agent(oprofHandle);
	
	oprofHandle=0;
#endif
	bm_Reset();
	delete[] unprotected_pages;
	delete[] blocks_per_page;
}

void bm_WriteBlockMap(const std::string& file)
{
	FILE* f=fopen(file.c_str(),"wb");
	if (f)
	{
		INFO_LOG(DYNAREC, "Writing block map !");
		for (const auto& [_, block] : blkmap)
		{
			fprintf(f, "block: %d:%08X:%p:%d:%d:%d\n", block->BlockType, block->addr, block->code, block->host_code_size, block->guest_cycles, block->guest_opcodes);
			for(size_t j = 0; j < block->oplist.size(); j++)
				fprintf(f,"\top: %zd:%d:%s\n", j, block->oplist[j].guest_offs, block->oplist[j].dissasm().c_str());
		}
		fclose(f);
		INFO_LOG(DYNAREC, "Finished writing block map");
	}
}

void sh4_jitsym(FILE* out)
{
	for (const auto& [_, block] : blkmap)
	{
		fprintf(out, "%p %d %08X\n", block->code, block->host_code_size, block->addr);
	}
}

RuntimeBlockInfo::~RuntimeBlockInfo()
{
	if (sh4_code_size != 0)
	{
		if (read_only)
			protected_blocks--;
		else
			unprotected_blocks--;
	}
}

void RuntimeBlockInfo::AddRef(const RuntimeBlockInfoPtr& other)
{ 
	pre_refs.push_back(other); 
}

void RuntimeBlockInfo::RemRef(const RuntimeBlockInfoPtr& other)
{
	auto it = std::find(pre_refs.begin(), pre_refs.end(), other);
	if (it != pre_refs.end())
		pre_refs.erase(it);
}

void RuntimeBlockInfo::Discard()
{
	discarded = true;
	// Update references
	for (RuntimeBlockInfoPtr& ref : pre_refs)
	{
		if (ref->pNextBlock == this)
			ref->pNextBlock = nullptr;
		if (ref->pBranchBlock == this)
			ref->pBranchBlock = nullptr;
		ref->relink_data = 0;
		ref->Relink();
	}
	pre_refs.clear();

	if (read_only)
	{
		// Remove this block from the per-page block lists
		for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + this->sh4_code_size; addr += PAGE_SIZE)
		{
			auto& block_list = blocks_per_page[(addr & RAM_MASK) / PAGE_SIZE];
			block_list.erase(this);
		}
	}
}

void RuntimeBlockInfo::SetProtectedFlags()
{
	// Don't write protect rom and BIOS/IP.BIN (Grandia II)
	if (!IsOnRam(addr) || (addr & 0x1FFF0000) == 0x0c000000)
	{
		this->read_only = false;
		unprotected_blocks++;
		return;
	}
	for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + sh4_code_size; addr += PAGE_SIZE)
	{
		if (unprotected_pages[(addr & RAM_MASK) / PAGE_SIZE])
		{
			this->read_only = false;
			unprotected_blocks++;
			return;
		}
	}
	this->read_only = true;
	protected_blocks++;
	for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + sh4_code_size; addr += PAGE_SIZE)
	{
		auto& block_list = blocks_per_page[(addr & RAM_MASK) / PAGE_SIZE];
		if (block_list.empty())
			bm_LockPage(addr);
		block_list.insert(this);
	}
}

void bm_RamWriteAccess(u32 addr)
{
	addr &= RAM_MASK;
	if (unprotected_pages[addr / PAGE_SIZE])
		return;

	unprotected_pages[addr / PAGE_SIZE] = true;
	bm_UnlockPage(addr);
	if (addr / PAGE_SIZE < pageRetry.size())
	{
		PageRetry& retry = pageRetry[addr / PAGE_SIZE];
		dynCounters[DcPageWrite]++;	// DavCast: TEMPORARY diagnostics
		if (retry.retried)
			dynCounters[DcRewrite]++;	// DavCast: TEMPORARY diagnostics
		retry.delay = retry.delay == 0 ? REPROTECT_FIRST_DELAY : std::min<u32>(retry.delay * 2, REPROTECT_MAX_DELAY);
		retry.retried = false;
		retry.due = pageSeconds + retry.delay;
	}
	std::set<RuntimeBlockInfo*>& block_list = blocks_per_page[addr / PAGE_SIZE];
	if (!block_list.empty())
	{
		std::vector<RuntimeBlockInfo*> list_copy;
		list_copy.insert(list_copy.begin(), block_list.begin(), block_list.end());
		if (!list_copy.empty())
			DEBUG_LOG(DYNAREC, "bm_RamWriteAccess write access to %08x pc %08x", addr, Sh4cntx.pc);
		for (auto& block : list_copy)
			bm_DiscardBlock(block);
		verify(block_list.empty());
	}
}

u32 bm_getRamOffset(void *p)
{
#ifndef __SWITCH__
	if (addrspace::virtmemEnabled())
	{
		if ((u8 *)p < addrspace::ram_base || (u8 *)p >= addrspace::ram_base + 0x20000000)
			return -1;
		u32 addr = (u8*)p - addrspace::ram_base;
		if (!IsOnRam(addr))
			return -1;
		return addr & RAM_MASK;
	}
	else
#endif
	{
		if ((u8 *)p < &mem_b[0] || (u8 *)p >= &mem_b[RAM_SIZE])
			return -1;
		return (u32)((u8 *)p - &mem_b[0]);
	}
}

bool bm_RamWriteAccess(void *p)
{
	u32 offset = bm_getRamOffset(p);
	if (offset == (u32)-1)
		return false;
	bm_RamWriteAccess(offset);
	return true;
}

bool print_stats = true;

void fprint_hex(FILE* d,const char* init,u8* ptr, u32& ofs, u32 limit)
{
	int base=ofs;
	int cnt=0;
	while(ofs<limit)
	{
		if (cnt==32)
		{
			fputs("\n",d);
			cnt=0;
		}

		if (cnt==0)
			fprintf(d,"%s:%d:",init,ofs-base);

		fprintf(d," %02X",ptr[ofs++]);
		cnt++;
	}
	fputs("\n",d);
}



void print_blocks()
{
	FILE* f=0;

	if (print_stats)
	{
		f=fopen(get_writable_data_path("blkmap.lst").c_str(),"w");
		print_stats=false;

		INFO_LOG(DYNAREC, "Writing blocks to %p", f);
	}

	for (const auto& [_, blk] : blkmap)
	{
		if (f)
		{
			fprintf(f,"block: %p\n",blk.get());
			fprintf(f,"vaddr: %08X\n",blk->vaddr);
			fprintf(f,"paddr: %08X\n",blk->addr);
			fprintf(f,"code: %p\n",blk->code);
			fprintf(f,"BlockType: %d\n",blk->BlockType);
			fprintf(f,"NextBlock: %08X\n",blk->NextBlock);
			fprintf(f,"BranchBlock: %08X\n",blk->BranchBlock);
			fprintf(f,"pNextBlock: %p\n",blk->pNextBlock);
			fprintf(f,"pBranchBlock: %p\n",blk->pBranchBlock);
			fprintf(f,"guest_cycles: %d\n",blk->guest_cycles);
			fprintf(f,"guest_opcodes: %d\n",blk->guest_opcodes);
			fprintf(f,"host_opcodes: %d\n",blk->host_opcodes);
			fprintf(f,"il_opcodes: %zd\n",blk->oplist.size());

			s32 gcode=-1;

			size_t j=0;
			
			fprintf(f,"{\n");
			for (;j<blk->oplist.size();j++)
			{
				shil_opcode* op = &blk->oplist[j];
				//fprint_hex(f,"//h:",pucode,hcode,op->host_offs);

				if (gcode!=op->guest_offs)
				{
					gcode=op->guest_offs;
					u32 rpc=blk->vaddr+gcode;
					try {
						u16 op=IReadMem16(rpc);

						char temp[128];
						OpDesc[op]->Disassemble(temp,rpc,op);

						fprintf(f,"//g: %04X %s\n", op, temp);
					} catch (const SH4ThrownException& ex) {
						fprintf(f,"//g: ???? (page fault)\n");
					}
				}

				std::string s = op->dissasm();
				fprintf(f,"//il:%d:%d: %s\n",op->guest_offs,op->host_offs,s.c_str());
			}
			
			//fprint_hex(f,"//h:",pucode,hcode,blk->host_code_size);

			fprintf(f,"}\n");
		}
	}

	if (f) fclose(f);
}
#endif

