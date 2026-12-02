#pragma once

#include "types.h"
#include "decoder.h"
#include "shil.h"
#include "stdclass.h"

#include <memory>

typedef void (*DynarecCodeEntryPtr)();
struct RuntimeBlockInfo;
typedef std::shared_ptr<RuntimeBlockInfo> RuntimeBlockInfoPtr;

struct RuntimeBlockInfo
{
	bool Setup(u32 pc,fpscr_t fpu_cfg);

	u32 addr;
	u32 vaddr;
	DynarecCodeEntryPtr code;

	u32 host_code_size;	//in bytes
	u32 sh4_code_size; //in bytes

	fpscr_t fpu_cfg;
	u32 guest_cycles;
	u32 guest_opcodes;
	u32 host_opcodes;	// set by host code generator, optional
	bool has_fpu_op;
	bool temp_block;
	u32 blockcheck_failures;

	u32 BranchBlock; //if not 0xFFFFFFFF then jump target
	u32 NextBlock;   //if not 0xFFFFFFFF then next block (by position)

	//0 if not available
	RuntimeBlockInfo* pBranchBlock;
	RuntimeBlockInfo* pNextBlock; 

	u32 relink_offset;
	u32 relink_data;
	// DavCast: link tag (mmuLinkTag: ASID | TLB epoch << 8) the branch/next link was made under, and the host
	// offset from code of the exit's tag movz/movk (0: the exit has no tag compare)
	u32 mmuBranchTag;
	u32 mmuNextTag;
	// DavCast: second tag of each linked exit (the previous one)
	u32 mmuBranchTag2;
	u32 mmuNextTag2;
	u32 mmuBranchCmp;
	u32 mmuNextCmp;
	bool mmuInLinkedList;	// in the list of MMU-linked blocks
	bool discarded = false;	// DavCast: Discard() was called (rdv_MmuRevalidate memo)
	bool mmuSlots;	// exits were emitted with the fixed-size MMU slot (GenMmuExit)
	u32 mmuLinkOffset;	// DavCast: entry for MMU links, after the pc check (links already set pc == vaddr)
	// DavCast: MMU exit never links (target is a temp block); goes straight to no_update
	bool mmuNoLinkBranch;
	bool mmuNoLinkNext;
	// DavCast: direct MMU accesses: host offset of the access, of its slow path, faults that weren't main RAM
	struct MmuDirectSite
	{
		u32 fastOffset;
		u32 slowOffset;
		u32 ioHits;
		bool write;
	};
	std::vector<MmuDirectSite> mmuDirect;
	u32 mmuSlowStart;	// host offset of the first slow path (Relink must stay below it), 0 if none

	BlockEndType BlockType;
	bool has_jcond;
	bool read_only;

	std::vector<shil_opcode> oplist;
	//predecessors references
	std::vector<RuntimeBlockInfoPtr> pre_refs;

	bool containsCode(const void *ptr)
	{
		return (u32)((const u8 *)ptr - (const u8 *)code) < host_code_size;
	}

	virtual ~RuntimeBlockInfo();

	virtual u32 Relink() {
		return 0;
	}
	// DavCast: rewrite the tag movz/movk of a linked MMU exit in place
	virtual void MmuPatchTag(u32 cmpOffset, u32 tag, u32 tag2) {}
	
	void AddRef(const RuntimeBlockInfoPtr& other);
	void RemRef(const RuntimeBlockInfoPtr& other);

	void Discard();
	void SetProtectedFlags();
};

void bm_WriteBlockMap(const std::string& file);

DynarecCodeEntryPtr DYNACALL bm_GetCodeByVAddr(u32 addr);
RuntimeBlockInfoPtr bm_GetBlock(void* dynarec_code);
RuntimeBlockInfoPtr bm_GetStaleBlock(void* dynarec_code);
RuntimeBlockInfoPtr DYNACALL bm_GetBlock(u32 addr);

void bm_AddBlock(RuntimeBlockInfo* blk);
void bm_DiscardBlock(RuntimeBlockInfo* block);
void bm_Reset();
void bm_ResetCache();
void bm_ResetTempCache(bool full);
void bm_Periodical_1s();
// DavCast: MMU block linking. A linked exit to a translated target compares the link tag it was made under with
// mmuLinkTag (ASID | TLB epoch << 8). A TLB change only bumps the epoch (mmuLinkTlbChanged); a link with an old
// epoch is checked again the next time it runs (rdv_MmuRevalidate).
void bm_MmuLinked(const RuntimeBlockInfoPtr& block);
void bm_MmuUnlinkAll();
void bm_MmuUnlinkBlock(const RuntimeBlockInfoPtr& block);
extern u32 mmuLinkTag;
constexpr u32 MMU_TAG_BL_OFFSET = 32;	// bytes from a linked exit's first tag movz to its bl mmuRevalidateStub
void mmuLinkTagUpdate();
void mmuLinkTlbChanged();
// DavCast: dispatch slots (MMU). A dynamic or interrupt exit, or an unlinkable static exit, looks up its own slot
// before going through no_update: { pc, dispatchGen, host code }. A slot is valid while dispatchGen is unchanged:
// it is bumped by every instruction translation memo flush (TLB write, ASID change, TLB flush) and every FPCB write.
// Layout read by the ARM64 exit code: 16 bytes, pc at 0, generation at 4, code at 8. Empty slots hold an odd pc.
struct DynSlot { u32 pc; u32 gen; void *code; };
constexpr u32 DYN_SLOT_COUNT = 4096;
static_assert(offsetof(DynSlot, gen) == 4 && offsetof(DynSlot, code) == 8 && sizeof(DynSlot) == 16, "DynSlot layout");
extern DynSlot dynSlots[DYN_SLOT_COUNT];
extern u32 dispatchGen;
void dispatchGenBump();
// DavCast: TEMPORARY diagnostics, emulation thread counters, read and cleared once per second by perf_counters.cpp
enum DynCounter {
	DcDispatch,		// no_update entries
	DcSlotMiss,		// dispatch slot misses (fill stub entries)
	DcReval,		// rdv_MmuRevalidate calls
	DcRevalFail,	// rdv_MmuRevalidate calls that unlinked the exit
	DcLink,			// rdv_LinkBlock calls
	DcUtlb,			// UTLB_Sync calls with the MMU on
	DcDedup,		// UTLB_Sync calls that repeated a cached entry (no epoch bump, no memo flush)
	DcEpoch,		// link epoch bumps
	DcAsid,			// ASID changes
	DcIfb,			// interpreter fallbacks
	DcCount
};
extern u32 dynCounters[DcCount];
// DavCast: self-modifying code cache of compiled temp block variants (MMU only)
void bm_SmcCacheAdd(RuntimeBlockInfo *blk);
DynarecCodeEntryPtr bm_SmcCacheInstall(u32 paddr, u32 vaddr, fpscr_t fpscr);

void bm_Init();
void bm_Term();

void bm_vmem_pagefill(void** ptr,u32 size_bytes);
static inline bool bm_IsRamPageProtected(u32 addr)
{
	extern bool *unprotected_pages;
	addr &= RAM_MASK;
	return !unprotected_pages[addr / PAGE_SIZE];
}

#if FEAT_SHREC != DYNAREC_NONE

bool bm_RamWriteAccess(void *p);
void bm_RamWriteAccess(u32 addr);
void bm_LockPage(u32 addr, u32 size = PAGE_SIZE);
void bm_UnlockPage(u32 addr, u32 size = PAGE_SIZE);
bool bm_PageHasProtectedBlocks(u32 addr);
u32 bm_getRamOffset(void *p);

#else

inline static bool bm_RamWriteAccess(void *p) {
	return false;
}
inline static void bm_RamWriteAccess(u32 addr) {}
inline static void bm_LockPage(u32 addr, u32 size = PAGE_SIZE) {}
inline static void bm_UnlockPage(u32 addr, u32 size = PAGE_SIZE) {}
inline static u32 bm_getRamOffset(void *p) {
	return 0;
}

#endif
