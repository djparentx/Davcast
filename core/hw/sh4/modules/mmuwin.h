// DavCast: direct guest memory with the MMU on.
// One 4 GB host window per ASID: guest virtual pages of main RAM are mapped into it on first touch, so generated
// code can access guest memory with one instruction ([window base + vaddr]). P1/P2 RAM mirrors are mapped in every
// window. Mappings follow the UTLB: an entry write unmaps what the old entry covered, a TLB flush empties all windows.
// Step 1: the windows are filled from data LUT fills. Step 2: the arm64 dynarec loads through them (x27 = window base,
// kept in Sh4Context::mmuWinBase), a fault maps the page or sends the load to its slow path. Step 3: stores too. Pages
// with protected code are read-only in the windows (bm_LockPage -> onRamLock), a store to one unprotects it.
#pragma once
#include "types.h"

#if defined(__linux__) && !defined(__ANDROID__) && HOST_CPU == CPU_ARM64 && defined(FAST_MMU) && !defined(LIBRETRO)
#define DAVCAST_MMUWIN 1
#endif

namespace mmuwin
{
#ifdef DAVCAST_MMUWIN
// base of the window of the current ASID, nullptr when inactive
extern u8 *base;

// direct MMU memory available (shared RAM file)
bool enabled();

enum class FaultResult { Mapped, Miss, NotRam };
// a direct access faulted at vaddr in the current window: map the page if it translates to main RAM, or make it
// writable for a store (unprotects its code)
FaultResult mapOnFault(u32 vaddr, bool write);

// MMU state change, savestate load: empty all windows, take the UTLB as it is, select the current ASID's window
void reset();
// PTEH write that changed the ASID
void setAsid(u32 asid);
// data translation done for the LUT (vaddr < 0x80000000)
void onLutFill(u32 vaddr, u32 paddr);
// UTLB entry written (UTLB_Sync, WinCE hack)
void onUtlbWrite(u32 entry);
// MMUCR.TI
void flushAll();
// bm_LockPage: main RAM range now holds protected code, its window pages become read-only
void onRamLock(u32 addr, u32 size);
#else
static inline bool enabled() { return false; }
static inline void reset() {}
static inline void setAsid(u32) {}
static inline void onLutFill(u32, u32) {}
static inline void onUtlbWrite(u32) {}
static inline void flushAll() {}
static inline void onRamLock(u32, u32) {}
#endif
}
