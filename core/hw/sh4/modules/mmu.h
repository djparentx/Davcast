#pragma once
#include "types.h"
#include "hw/sh4/sh4_mmr.h"
#include "hw/sh4/dyna/ngen.h"
#include "hw/sh4/modules/mmu_stats.h"
#include "hw/sh4/modules/mmuwin.h"
#include "hw/mem/caller_stats.h"	// DavCast: TEMPORARY diagnostics

//Translation Types
//Opcode read
#define MMU_TT_IREAD 0
//Data write
#define MMU_TT_DWRITE 1
//Data write
#define MMU_TT_DREAD 2

enum class MmuError
{
	//Translation was successful
	NONE,
	//TLB miss
	TLB_MISS,
	//TLB Multihit
	TLB_MHIT,
	//Mem is read/write protected (depends on translation type)
	PROTECTED,
	//Mem is write protected , firstwrite
	FIRSTWRITE,
	//data-Opcode read/write misaligned
	BADADDR
};

struct TLB_Entry
{
	CCN_PTEH_type Address;
	CCN_PTEL_type Data;
	CCN_PTEA_type Assistance;
};

extern TLB_Entry UTLB[64];
extern TLB_Entry ITLB[4];
extern bool mmuOn;

constexpr u32 fast_reg_lut[8] =
{
	0, 0, 0, 0	//P0-U0
	, 1		//P1
	, 1		//P2
	, 0		//P3
	, 1		//P4
};

constexpr u32 mmu_mask[4] =
{
	((0xFFFFFFFF) >> 10) << 10,	//1 kb page
	((0xFFFFFFFF) >> 12) << 12,	//4 kb page
	((0xFFFFFFFF) >> 16) << 16,	//64 kb page
	((0xFFFFFFFF) >> 20) << 20	//1 MB page
};

bool UTLB_Sync(u32 entry);
#ifdef FAST_MMU
u32 mmuFullTableSize();		// DavCast: TEMPORARY diagnostics
void mmuUtlbCachedReset();	// DavCast: UTLB contents replaced without UTLB_Sync (savestate load)
#endif
void ITLB_Sync(u32 entry);

bool mmu_match(u32 va, CCN_PTEH_type Address, CCN_PTEL_type Data);
void mmu_set_state();
void mmu_flush_table();
[[noreturn]] void mmu_raise_exception(MmuError mmu_error, u32 address, u32 am);

static inline bool mmu_enabled()
{
	return mmuOn;
}

MmuError mmu_full_lookup(u32 va, const TLB_Entry **entry, u32& rv);
MmuError mmu_instruction_lookup(u32 va, const TLB_Entry **entry, u32& rv);
template<u32 translation_type>
MmuError mmu_full_SQ(u32 va, u32& rv);

#ifdef FAST_MMU
// DavCast: translation without side effects (fastmmu.cpp), false if it would miss
bool mmu_peek_translation(u32 va, u32& rv);

// Instruction-side translation memo: direct-mapped, 4K pages, indexed by vpn & (size - 1).
// Layout is read by the ARM64 no_update stub: { u32 vpn; u32 ppn_base }. Empty entries hold 0xFFFFFFFF.
constexpr u32 MMU_INSTR_MEMO_SIZE = 4096;
struct MmuInstrMemoEntry { u32 vpn; u32 ppn; };
extern MmuInstrMemoEntry mmuInstrMemo[MMU_INSTR_MEMO_SIZE];

// DavCast: store queue translation memo (sqWriteMmuFast): 4K pages translated for a pref, under this ASID,
// direct-mapped by vpn & (MMU_SQ_MEMO_SIZE - 1). Flushed with the instruction memo, which is flushed on every UTLB
// write and TLB flush.
constexpr u32 MMU_SQ_MEMO_SIZE = 8;
struct MmuSqMemo { u32 vpn; u32 asid; u32 base; };
extern MmuSqMemo mmuSqMemo[MMU_SQ_MEMO_SIZE];

void dispatchGenBump();	// blockmanager.cpp: dispatch slots depend on the instruction memo

static inline void mmuInstrMemoFlush()
{
	dispatchGenBump();
	memset(mmuInstrMemo, 0xFF, sizeof(mmuInstrMemo));
	for (MmuSqMemo& m : mmuSqMemo)
		m.vpn = 0xFFFFFFFF;
}

static inline MmuError mmu_instruction_translation(u32 va, u32& rv)
{
	if (fast_reg_lut[va >> 29] != 0)
	{
		rv = va;
		return MmuError::NONE;
	}

	MMU_STAT(itr);
	MmuInstrMemoEntry& memo = mmuInstrMemo[(va >> 12) & (MMU_INSTR_MEMO_SIZE - 1)];
	if (memo.vpn == (va >> 12))
	{
		rv = memo.ppn | (va & 0xfff);
		return MmuError::NONE;
	}

	const TLB_Entry *entry;
	MmuError err = mmu_full_lookup(va, &entry, rv);
	if (err == MmuError::NONE && (entry->Data.SZ1 | entry->Data.SZ0) != 0)
	{
		// only pages >= 4K can be memoized at 4K granularity
		memo.vpn = va >> 12;
		memo.ppn = rv & ~0xfffu;
	}
	return err;
}
#else
MmuError mmu_instruction_translation(u32 va, u32& rv);
#endif

template<u32 translation_type>
MmuError mmu_data_translation(u32 va, u32& rv);
void DoMMUException(u32 addr, MmuError mmu_error, u32 access_type);

inline static bool mmu_is_translated(u32 va, u32 size)
{
#ifndef FAST_MMU
	if (va & (std::min(size, 4u) - 1))
		return true;
#endif

	if (fast_reg_lut[va >> 29] != 0)
		return false;

	if ((va & 0xFC000000) == 0x7C000000)
		// On-chip RAM area isn't translated
		return false;

	return true;
}

template<typename T> T DYNACALL mmu_ReadMem(u32 adr);
u16 DYNACALL mmu_IReadMem16(u32 addr);

template<typename T> void DYNACALL mmu_WriteMem(u32 adr, T data);

void mmu_TranslateSQW(u32 adr, u32* out);
// DavCast: store queue write with the MMU on that doesn't raise the guest exception: returns false on a translation
// error (nothing written), the caller writes back its registers and calls the raising path (do_sqw_mmu_no_ex)
bool DYNACALL sqWriteMmuFast(u32 dest, Sh4Context *ctx);

#ifdef FAST_MMU
// maps 4K virtual page number to physical address
extern u32 mmuAddressLUT[0x100000];

static inline void mmuAddressLUTFlush(bool full)
{
	mmuInstrMemoFlush();
	if (full)
		memset(mmuAddressLUT, 0, sizeof(mmuAddressLUT) / 2);	// flush user memory
	else
	{
		constexpr u32 slotPages = (32 * 1024 * 1024) >> 12;
		memset(mmuAddressLUT, 0, slotPages * sizeof(u32));		// flush slot 0
	}
}
#endif

#if FEAT_SHREC == DYNAREC_JIT
static inline u32 DYNACALL mmuDynarecLookup(u32 vaddr, u32 write, u32 pc)
{
	CALLER_STAT(MmuDynarecLookup, vaddr);	// DavCast: TEMPORARY diagnostics
	u32 paddr;
	MmuError rv;
	// TODO pass access size so that alignment errors are raised
	if (write)
		rv = mmu_data_translation<MMU_TT_DWRITE>(vaddr, paddr);
	else
		rv = mmu_data_translation<MMU_TT_DREAD>(vaddr, paddr);
	if (unlikely(rv != MmuError::NONE))
	{
		Sh4cntx.pc = pc;
		DoMMUException(vaddr, rv, write ? MMU_TT_DWRITE : MMU_TT_DREAD);
		host_context_t ctx;
		sh4Dynarec->handleException(ctx);
		((void (*)())ctx.pc)();
		// not reached
		return 0;
	}
#ifdef FAST_MMU
	if (vaddr >> 31 == 0)
	{
		mmuAddressLUT[vaddr >> 12] = paddr & ~0xfff;
		mmuwin::onLutFill(vaddr, paddr);
	}
#endif

	return paddr;
}
#endif

void MMU_init();
void MMU_reset();
void MMU_term();

void mmu_serialize(Serializer& ser);
void mmu_deserialize(Deserializer& deser);
