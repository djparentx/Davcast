#include "types.h"
#include <unordered_set>

#include "hw/sh4/sh4_interpreter.h"
#include "hw/sh4/sh4_core.h"
#include "hw/sh4/sh4_interrupts.h"

#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/modules/mmu.h"

#include "blockmanager.h"
#include "ngen.h"
#include "decoder.h"
#include "ui/perf_counters.h"
#include "hw/mem/caller_stats.h"
#include "oslib/virtmem.h"
#if HOST_CPU == CPU_ARM64
#include "rec-ARM64/blockmap.h"
#endif

#if FEAT_SHREC != DYNAREC_NONE

constexpr u32 CODE_SIZE = 10_MB;
constexpr u32 TEMP_CODE_SIZE = 1_MB;
constexpr u32 FULL_SIZE = CODE_SIZE + TEMP_CODE_SIZE;
DECLARE_CODE_CACHE(SH4_TCB, FULL_SIZE)

static u8* CodeCache;
static u8* TempCodeCache;
ptrdiff_t cc_rx_offset;

static std::unordered_set<u32> smc_hotspots;

static Sh4CodeBuffer codeBuffer;
Sh4Dynarec *sh4Dynarec;
Sh4Recompiler *Sh4Recompiler::Instance;

void *Sh4CodeBuffer::get()
{
	return tempBuffer ? &TempCodeCache[tempLastAddr] : &CodeCache[lastAddr];
}

void Sh4CodeBuffer::advance(u32 size)
{
	if (tempBuffer)
		tempLastAddr += size;
	else
		lastAddr += size;
}

// DavCast: the unwind info of the main loop is written in the last 128 bytes of the full buffer (end of the temp buffer)
constexpr u32 TEMP_COLD_TOP = TEMP_CODE_SIZE - 128;

u32 Sh4CodeBuffer::getFreeSpace()
{
	if (tempBuffer)
		return (tempColdTop != 0 ? tempColdTop : TEMP_CODE_SIZE) - tempLastAddr;
	else
		return (coldTop != 0 ? coldTop : CODE_SIZE) - lastAddr;
}

void *Sh4CodeBuffer::getColdTop()
{
	if (tempBuffer)
		return &TempCodeCache[tempColdTop != 0 ? tempColdTop : TEMP_COLD_TOP];
	else
		return &CodeCache[coldTop != 0 ? coldTop : CODE_SIZE];
}

void *Sh4CodeBuffer::allocCold(u32 size)
{
	if (tempBuffer)
	{
		if (tempColdTop == 0)
			tempColdTop = TEMP_COLD_TOP;
		verify(tempColdTop >= tempLastAddr + size);
		tempColdTop -= size;
		return &TempCodeCache[tempColdTop];
	}
	else
	{
		if (coldTop == 0)
			coldTop = CODE_SIZE;
		verify(coldTop >= lastAddr + size);
		coldTop -= size;
		return &CodeCache[coldTop];
	}
}

void *Sh4CodeBuffer::getBase()
{
	return CodeCache;
}

u32 Sh4CodeBuffer::getSize()
{
	return FULL_SIZE;
}

void Sh4CodeBuffer::reset(bool temporary)
{
	if (temporary)
	{
		tempLastAddr = 0;
		tempColdTop = 0;
	}
	else
	{
		lastAddr = 0;
		coldTop = 0;
	}
}

void Sh4Recompiler::clear_temp_cache(bool full)
{
	//printf("recSh4:Temp Code Cache clear at %08X\n", curr_pc);
	codeBuffer.reset(true);
	bm_ResetTempCache(full);
}

void Sh4Recompiler::ResetCache()
{
	INFO_LOG(DYNAREC, "recSh4:Dynarec Cache clear at %08X free space %d", getContext()->pc, codeBuffer.getFreeSpace());
	perf::onCacheFlush();
	codeBuffer.reset(false);
	bm_ResetCache();
	smc_hotspots.clear();
	clear_temp_cache(true);
}

void Sh4Recompiler::Run()
{
	getContext()->restoreHostRoundingMode();
	mmuLinkTagUpdate();

	u8 *sh4_dyna_rcb = (u8 *)getContext() + sizeof(Sh4Context);
	INFO_LOG(DYNAREC, "cntx // fpcb offset: %td // pc offset: %td // pc %08X", (u8*)p_sh4rcb->fpcb - sh4_dyna_rcb,
			(u8*)&getContext()->pc - sh4_dyna_rcb, getContext()->pc);
	
	sh4Dynarec->mainloop(sh4_dyna_rcb);

	getContext()->CpuRunning = false;
}

void AnalyseBlock(RuntimeBlockInfo* blk);

bool RuntimeBlockInfo::Setup(u32 rpc,fpscr_t rfpu_cfg)
{
	addr = host_code_size = 0;
	guest_cycles = guest_opcodes = host_opcodes = 0;
	sh4_code_size = 0;
	pBranchBlock=pNextBlock=0;
	mmuBranchTag = mmuNextTag = 0;
	mmuBranchTag2 = mmuNextTag2 = 0;
	mmuBranchCmp = mmuNextCmp = 0;
	mmuInLinkedList = false;
	discarded = false;
	mmuSlots = false;
	mmuLinkOffset = 0;
	mmuNoLinkBranch = mmuNoLinkNext = false;
	mmuDirect.clear();
	mmuSlowStart = 0;
	mmuColdSize = 0;
	code=0;
	has_jcond=false;
	BranchBlock = NullAddress;
	NextBlock = NullAddress;
	BlockType = BET_SCL_Intr;
	has_fpu_op = false;
	temp_block = false;
	
	vaddr = rpc;
	if (vaddr & 1)
	{
		// read address error
		Do_Exception(vaddr, Sh4Ex_AddressErrorRead);
		return false;
	}
	else if (mmu_enabled())
	{
		MmuError rv = mmu_instruction_translation(vaddr, addr);
		if (rv != MmuError::NONE)
		{
			DoMMUException(vaddr, rv, MMU_TT_IREAD);
			return false;
		}
	}
	else
	{
		addr = vaddr;
	}
	fpu_cfg=rfpu_cfg;
	
	oplist.clear();

	try {
		if (!dec_DecodeBlock(this, SH4_TIMESLICE / 2))
			return false;
	}
	catch (const SH4ThrownException& ex) {
		Do_Exception(rpc, ex.expEvn);
		return false;
	}
	SetProtectedFlags();

	AnalyseBlock(this);

	return true;
}

//Called to compile code @pc
static DynarecCodeEntryPtr compilePC(u32 blockcheck_failures)
{
	const u32 pc = Sh4cntx.pc;

	if (codeBuffer.getFreeSpace() < 32_KB || pc == 0x8c0000e0 || pc == 0xac010000 || pc == 0xac008300)
	{
#if HOST_CPU == CPU_ARM64
		// DavCast: TEMPORARY diagnostics
		blockmap::onCacheReset(pc, (u32)(codeBuffer.getFreeSpace() / 1024), codeBuffer.getFreeSpace() < 32_KB ? "space" : "pc");
#endif
		Sh4Recompiler::Instance->ResetCache();
	}

	RuntimeBlockInfo* rbi = sh4Dynarec->allocateBlock();

	if (!rbi->Setup(pc, Sh4cntx.fpscr))
	{
		delete rbi;
		return nullptr;
	}
	rbi->blockcheck_failures = blockcheck_failures;
	if (smc_hotspots.find(rbi->addr) != smc_hotspots.end())
	{
		codeBuffer.useTempBuffer(true);
		if (codeBuffer.getFreeSpace() < 32_KB)
			Sh4Recompiler::Instance->clear_temp_cache(false);
		rbi->temp_block = true;
		if (rbi->read_only)
			INFO_LOG(DYNAREC, "WARNING: temp block %x (%x) is protected!", rbi->vaddr, rbi->addr);
	}
	bool do_opts = !rbi->temp_block;
	bool block_check = !rbi->read_only;
	sh4Dynarec->compile(rbi, block_check, do_opts);
	verify(rbi->code != nullptr);

	bm_AddBlock(rbi);
	perf::onBlockCompiled();
	if (rbi->temp_block && mmu_enabled())
		bm_SmcCacheAdd(rbi);

	codeBuffer.useTempBuffer(false);

	return rbi->code;
}

DynarecCodeEntryPtr DYNACALL rdv_FailedToFindBlock_pc()
{
	return rdv_FailedToFindBlock(Sh4cntx.pc);
}

DynarecCodeEntryPtr DYNACALL rdv_FailedToFindBlock(u32 pc)
{
	//DEBUG_LOG(DYNAREC, "rdv_FailedToFindBlock %08x", pc);
	Sh4cntx.pc=pc;
	DynarecCodeEntryPtr code = compilePC(0);
	if (code == NULL)
		code = bm_GetCodeByVAddr(Sh4cntx.pc);
	else
		code = (DynarecCodeEntryPtr)CC_RW2RX(code);
	return code;
}

static void ngen_FailedToFindBlock_internal() {
	rdv_FailedToFindBlock(Sh4cntx.pc);
}

void (*ngen_FailedToFindBlock)() = &ngen_FailedToFindBlock_internal;

// addr must be the physical address of the start of the block


DynarecCodeEntryPtr DYNACALL rdv_BlockCheckFail(u32 addr)
{
	DEBUG_LOG(DYNAREC, "rdv_BlockCheckFail @ %08x", addr);
	perf::onBlockCheckFail();
	callerstats::record(callerstats::CheckFail, (void *)(uintptr_t)addr, addr);	// DavCast: TEMPORARY diagnostics
	u32 blockcheck_failures = 0;
	if (mmu_enabled())
	{
		RuntimeBlockInfoPtr block = bm_GetBlock(addr);
		if (block)
		{
			blockcheck_failures = block->blockcheck_failures + 1;
			if (blockcheck_failures > 5)
			{
				bool inserted = smc_hotspots.insert(addr).second;
				if (inserted)
					DEBUG_LOG(DYNAREC, "rdv_BlockCheckFail SMC hotspot @ %08x fails %d", addr, blockcheck_failures);
			}
			bm_DiscardBlock(block.get());
			// DavCast: reuse an earlier compiled variant of this self-modifying code
			if (block->temp_block && Sh4cntx.pc == block->vaddr)
			{
				DynarecCodeEntryPtr code = bm_SmcCacheInstall(addr, Sh4cntx.pc, Sh4cntx.fpscr);
				if (code != nullptr)
					return code;
			}
		}
	}
	else
	{
		Sh4cntx.pc = addr;
		Sh4Recompiler::Instance->ResetCache();
	}
	return (DynarecCodeEntryPtr)CC_RW2RX(compilePC(blockcheck_failures));
}

//Finds or compiles code @pc
static DynarecCodeEntryPtr findOrCompile()
{
	DynarecCodeEntryPtr rv = bm_GetCodeByVAddr(Sh4cntx.pc);  // Returns exec addr
	if (rv == ngen_FailedToFindBlock)
	{
		DynarecCodeEntryPtr code = compilePC(0);  // Returns rw addr
		if (code == nullptr)
			// DavCast: block setup raised an exception (e.g. MMU miss); pc now points to the handler
			rv = bm_GetCodeByVAddr(Sh4cntx.pc);
		else
			rv = (DynarecCodeEntryPtr)CC_RW2RX(code);
	}
	
	return rv;
}

void* DYNACALL rdv_LinkBlock(u8* code,u32 dpc)
{
	// code is the RX addr to return after, however bm_GetBlock returns RW
	//DEBUG_LOG(DYNAREC, "rdv_LinkBlock %p pc %08x", code, dpc);
	dynCounters[DcLink]++;	// DavCast: TEMPORARY diagnostics
	RuntimeBlockInfoPtr rbi = bm_GetBlock(code);
	bool stale_block = false;
	if (!rbi)
	{
		stale_block = true;
		rbi = bm_GetStaleBlock(code);
	}
	
	verify(rbi != NULL);

	u32 bcls = BET_GET_CLS(rbi->BlockType);

	if (bcls == BET_CLS_Static)
	{
		if (rbi->BlockType == BET_StaticIntr)
			Sh4cntx.pc = rbi->NextBlock;
		else
			Sh4cntx.pc = rbi->BranchBlock;
	}
	else if (bcls == BET_CLS_Dynamic)
	{
		Sh4cntx.pc = dpc;
	}
	else if (bcls == BET_CLS_COND)
	{
		if (dpc)
			Sh4cntx.pc = rbi->BranchBlock;
		else
			Sh4cntx.pc = rbi->NextBlock;
	}

	const u32 targetPc = Sh4cntx.pc;
	DynarecCodeEntryPtr rv = findOrCompile();  // Returns rx ptr

	if (mmu_enabled())
	{
		// DavCast: link static and conditional exits under MMU. The exit code checks the link tag (ASID | TLB
		// epoch) for translated targets, a stale tag goes through rdv_MmuRevalidate.
		// No linking from or to temp (self-modifying) blocks, or if an exception changed the pc.
		if (rbi->mmuSlots && !stale_block && bcls != BET_CLS_Dynamic && rbi->BlockType != BET_StaticIntr
				&& !rbi->temp_block && Sh4cntx.pc == targetPc)
		{
			u32 paddr;
			if (mmu_instruction_translation(targetPc, paddr) == MmuError::NONE)
			{
				RuntimeBlockInfoPtr nxt = bm_GetBlock(paddr);
				if (nxt && nxt->vaddr == targetPc && nxt->temp_block)
				{
					// Target is self-modifying: stop calling the link stub for this exit
					bool changed = false;
					if (rbi->BranchBlock == targetPc && rbi->pBranchBlock == nullptr && !rbi->mmuNoLinkBranch)
						rbi->mmuNoLinkBranch = changed = true;
					if (bcls == BET_CLS_COND && rbi->NextBlock == targetPc && rbi->pNextBlock == nullptr && !rbi->mmuNoLinkNext)
						rbi->mmuNoLinkNext = changed = true;
					if (changed)
					{
						u32 ncs = rbi->relink_offset + rbi->Relink();
						verify(rbi->host_code_size >= ncs);
						rbi->host_code_size = ncs;
					}
				}
				else if (nxt && nxt->vaddr == targetPc && !nxt->temp_block && (void *)rv == CC_RW2RX((void *)nxt->code))
				{
					mmuLinkTagUpdate();
					const u32 tag = mmuLinkTag;
					bool linked = false;
					if (rbi->BranchBlock == targetPc && rbi->pBranchBlock == nullptr)
					{
						rbi->pBranchBlock = nxt.get();
						rbi->mmuBranchTag = rbi->mmuBranchTag2 = tag;
						linked = true;
					}
					if (bcls == BET_CLS_COND && rbi->NextBlock == targetPc && rbi->pNextBlock == nullptr)
					{
						rbi->pNextBlock = nxt.get();
						rbi->mmuNextTag = rbi->mmuNextTag2 = tag;
						linked = true;
					}
					if (linked)
					{
						nxt->AddRef(rbi);
						bm_MmuLinked(rbi);
						u32 ncs = rbi->relink_offset + rbi->Relink();
						verify(rbi->host_code_size >= ncs);
						rbi->host_code_size = ncs;
					}
				}
			}
		}
		return (void *)rv;
	}
	if (!stale_block)
	{
		if (bcls == BET_CLS_Dynamic)
		{
			verify(rbi->relink_data == 0 || rbi->pBranchBlock == NULL);

			if (rbi->pBranchBlock != NULL)
			{
				rbi->pBranchBlock->RemRef(rbi);
				rbi->pBranchBlock = NULL;
				rbi->relink_data = 1;
			}
			else if (rbi->relink_data == 0)
			{
				rbi->pBranchBlock = bm_GetBlock(Sh4cntx.pc).get();
				rbi->pBranchBlock->AddRef(rbi);
			}
		}
		else
		{
			RuntimeBlockInfo* nxt = bm_GetBlock(Sh4cntx.pc).get();

			if (rbi->BranchBlock == Sh4cntx.pc)
				rbi->pBranchBlock = nxt;
			if (rbi->NextBlock == Sh4cntx.pc)
				rbi->pNextBlock = nxt;

			nxt->AddRef(rbi);
		}
		u32 ncs = rbi->relink_offset + rbi->Relink();
		verify(rbi->host_code_size >= ncs);
		rbi->host_code_size = ncs;
	}
	else
	{
		INFO_LOG(DYNAREC, "null RBI: from %08X to %08X -- unlinked stale block -- code %p next %p", rbi->vaddr, Sh4cntx.pc, code, rv);
	}
	
	return (void*)rv;
}

// DavCast: linked MMU exit whose tag doesn't match mmuLinkTag. code: RX addr of the exit's bl. Returns the RX addr
// to branch to: the linked block's MMU link entry if the target still translates to it (the exit's tag is patched
// to the current one), else nullptr: the block is unlinked and goes through no_update (pc set)
void* DYNACALL rdv_MmuRevalidate(u8* code)
{
	// exit memo: the block of a recent exit's bl, valid until the block is discarded (no block map lookup)
	dynCounters[DcReval]++;	// DavCast: TEMPORARY diagnostics
	struct MemoEntry { u8 *code; RuntimeBlockInfoPtr rbi; };
	constexpr u32 MemoSize = 8192;
	static MemoEntry *memo = new MemoEntry[MemoSize];	// never freed: no destructor order issue at exit
	const uintptr_t at4 = (uintptr_t)code >> 2;
	static const u32 memoMask = bm_BlockCacheEnabled() ? MemoSize - 1 : 1023;
	MemoEntry& m = memo[(at4 ^ (bm_BlockCacheEnabled() ? at4 >> 13 : 0)) & memoMask];
	RuntimeBlockInfoPtr rbi;
	bool stale = false;
	if (m.code == code && m.rbi && !m.rbi->discarded)
		rbi = m.rbi;
	else
	{
		dynCounters[DcMemoMiss]++;	// DavCast: TEMPORARY diagnostics
		rbi = bm_GetBlock(code);
		if (!rbi)
		{
			// removed while it was running: only leave it
			stale = true;
			rbi = bm_GetStaleBlock(code);
		}
		else
		{
			m.code = code;
			m.rbi = rbi;
		}
	}
	verify(rbi != nullptr);
	const uintptr_t at = (uintptr_t)code - (uintptr_t)CC_RW2RX((void *)rbi->code);
	const bool branch = rbi->mmuBranchCmp != 0 && at == rbi->mmuBranchCmp + MMU_TAG_BL_OFFSET;
	verify(branch || (rbi->mmuNextCmp != 0 && at == rbi->mmuNextCmp + MMU_TAG_BL_OFFSET));
	RuntimeBlockInfo *target = branch ? rbi->pBranchBlock : rbi->pNextBlock;
	u32& linkTag = branch ? rbi->mmuBranchTag : rbi->mmuNextTag;
	u32& linkTag2 = branch ? rbi->mmuBranchTag2 : rbi->mmuNextTag2;
	const u32 vaddr = branch ? rbi->BranchBlock : rbi->NextBlock;
	const u32 cmpOffset = branch ? rbi->mmuBranchCmp : rbi->mmuNextCmp;
	Sh4cntx.pc = vaddr;
	if (stale || target == nullptr)
	{
		dynCounters[DcRevalFail]++;	// DavCast: TEMPORARY diagnostics
		return nullptr;
	}
	// stale epoch or another ASID: valid if the target still translates to the same block
	mmuLinkTagUpdate();
	const u32 tag = mmuLinkTag;
	u32 paddr;
	if (mmu_instruction_translation(vaddr, paddr) == MmuError::NONE)
	{
		RuntimeBlockInfoPtr nxt = bm_GetBlock(paddr);
		if (nxt.get() == target && nxt->vaddr == vaddr && !nxt->temp_block)
		{
			// two tags: the new one and the previous one (an exit run under two ASIDs keeps both)
			const u32 tag2 = linkTag;
			rbi->MmuPatchTag(cmpOffset, tag, tag2);
			linkTag = tag;
			linkTag2 = tag2;
			return (void *)CC_RW2RX((void *)((u8 *)target->code + target->mmuLinkOffset));
		}
	}
	dynCounters[DcRevalFail]++;	// DavCast: TEMPORARY diagnostics
	bm_MmuUnlinkBlock(rbi);
	return nullptr;
}

void Sh4Recompiler::Reset(bool hard)
{
	super::Reset(hard);
	ResetCache();
	if (hard)
		bm_Reset();
}

void Sh4Recompiler::Init()
{
	INFO_LOG(DYNAREC, "Sh4Recompiler::Init");
	super::Init();
	bm_Init();
	
	if (addrspace::virtmemEnabled())
		verify(&mem_b[0] == ((u8*)getContext()->sq_buffer + sizeof(Sh4Context) + 0x0C000000));

	// Call the platform-specific magic to make the pages RWX
	CodeCache = nullptr;
#ifdef FEAT_NO_RWX_PAGES
	bool rc = virtmem::prepare_jit_block(SH4_TCB, FULL_SIZE, (void**)&CodeCache, &cc_rx_offset);
#else
	bool rc = virtmem::prepare_jit_block(SH4_TCB, FULL_SIZE, (void**)&CodeCache);
#endif
	verify(rc);
	// Ensure the pointer returned is non-null
	verify(CodeCache != nullptr);

	TempCodeCache = CodeCache + CODE_SIZE;
	sh4Dynarec->init(*getContext(), codeBuffer);
	bm_ResetCache();
}

void Sh4Recompiler::Term()
{
	INFO_LOG(DYNAREC, "Sh4Recompiler::Term");
#ifdef FEAT_NO_RWX_PAGES
	if (CodeCache != nullptr)
		virtmem::release_jit_block(CodeCache, (u8 *)CodeCache + cc_rx_offset, FULL_SIZE);
#else
	if (CodeCache != nullptr && CodeCache != SH4_TCB)
		virtmem::release_jit_block(CodeCache, FULL_SIZE);
#endif
	CodeCache = nullptr;
	TempCodeCache = nullptr;
	bm_Term();
	super::Term();
}

Sh4Executor *Get_Sh4Recompiler()
{
	return new Sh4Recompiler();
}

static bool translateAddress(u32 addr, int size, u32 access, u32& outAddr, RuntimeBlockInfo* block)
{
	if (mmu_enabled() && mmu_is_translated(addr, size))
	{
		if (addr & (size - 1))
			// Unaligned
			return false;
		if (block != nullptr
				&& (addr >> 12) != (block->vaddr >> 12)
				&& (addr >> 12) != ((block->vaddr + block->sh4_code_size - 1) >> 12))
			// When full mmu is on, only consider addresses in the same 4k page
			return false;

		u32 paddr;
		MmuError rv = access == MMU_TT_DREAD ?
				mmu_data_translation<MMU_TT_DREAD>(addr, paddr)
				: mmu_data_translation<MMU_TT_DWRITE>(addr, paddr);
		if (rv != MmuError::NONE)
			return false;

		addr = paddr;
	}
	outAddr = addr;

	return true;
}

bool rdv_readMemImmediate(u32 addr, int size, void*& ptr, bool& isRam, u32& physAddr, RuntimeBlockInfo* block)
{
	size = std::min(size, 4);
	if (!translateAddress(addr, size, MMU_TT_DREAD, physAddr, block))
		return false;
	ptr = addrspace::readConst(physAddr, isRam, size);

	return true;
}

bool rdv_writeMemImmediate(u32 addr, int size, void*& ptr, bool& isRam, u32& physAddr, RuntimeBlockInfo* block)
{
	size = std::min(size, 4);
	if (!translateAddress(addr, size, MMU_TT_DWRITE, physAddr, block))
		return false;
	ptr = addrspace::writeConst(physAddr, isRam, size);

	return true;
}

void rdv_SetFailedToFindBlockHandler(void (*handler)())
{
	ngen_FailedToFindBlock = handler;
}
#endif  // FEAT_SHREC != DYNAREC_NONE
